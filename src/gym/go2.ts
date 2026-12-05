// Entorno de entrenamiento del Go2 (hito 17): la política residual sobre la marcha en lazo cerrado. Mismo protocolo
// que servidor.ts (JSON por stdin/stdout, lockstep); la observación y la recompensa se calculan aquí, con el mismo
// código que usa la política en Dársena (MarchaGo2.observacion).
//   → {"op":"reset","semilla":1}                 ← {obs}
//   → {"op":"step","accion":[12 en −1…1]}         ← {obs, recompensa, fin, truncado, info}
// Cada episodio: 10 s a 50 Hz; mandos al azar (cambian a los 5 s), empujones de 30–70 N durante 0,1 s, la masa del
// cuerpo ±10 % y la fricción de los pies ×0,6–1,2 (para que lo aprendido no dependa de un mundo exacto).
import '../modelos/lectorNode';
import { createInterface } from 'node:readline';
import { Rng } from '../core/rng';
import { SimRunner } from '../core/runner';
import type { MarchaGo2 } from '../core/cuadrupedo';
import type { Command } from '../core/vehicles';
import type { EscenarioV2 } from '../escenarios/escenario';

const CONTROL = 0.02;
const PASOS_MAX = 500;
const ESCENARIO: EscenarioV2 = { version: 2, nombre: 'go2 rl', categoria: 'terrestre', mundo: { tipo: 'terrestre' }, modelos: [{ id: 'go2', pos: [0, 0, 0.35] }] };

let r: SimRunner | null = null;
let rng = new Rng(1);
let cmd: Command = { v: [0, 0, 0], w: 0 };
let pasos = 0;
let empujes: { t0: number; f: number[] }[] = [];
let cambioMando = 0;
/** Estado de pie tras el primer reinicio y parámetros originales: los siguientes reinicios no recrean la simulación. */
let foto: { qpos: Float64Array; qvel: Float64Array; t: number; masa: number; friccion: Float64Array } | null = null;

const marcha = () => r!.vehicle as unknown as MarchaGo2;
const en = (a: number, b: number) => a + (b - a) * rng.next();
function mandoAlAzar(): Command {
  if (rng.next() < 0.15) return { v: [0, 0, 0], w: 0 }; // de pie
  return { v: [en(-0.3, 0.6), rng.next() < 0.5 ? en(-0.3, 0.3) : 0, 0], w: rng.next() < 0.5 ? en(-0.8, 0.8) : 0 };
}

/** Estado del cuerpo: altura, gravedad en el cuerpo y velocidades en el marco de rumbo. */
function cuerpo() {
  const s = r!.sim;
  const b = s.bodyPose('base');
  const [w, x, y, z] = b.q;
  const yaw = Math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z));
  const v = s.qvel;
  return {
    altura: b.p[2],
    g: [-(2 * (x * z - w * y)), -(2 * (y * z + w * x)), -(1 - 2 * (x * x + y * y))],
    vx: Math.cos(yaw) * v[0] + Math.sin(yaw) * v[1],
    vy: -Math.sin(yaw) * v[0] + Math.cos(yaw) * v[1],
    wz: v[5],
  };
}

async function atender(m: Record<string, unknown>) {
  if (m.op === 'reset') {
    const semilla = Number(m.semilla ?? 1);
    rng = new Rng(semilla).fork('go2');
    if (!r) {
      // la primera vez: la simulación y el estado de pie (0,5 s), que se reutilizan en los siguientes episodios
      r = await SimRunner.create(ESCENARIO, 1);
      // la acción es la de PPO: sin la política de la ficha (si no, la ya entrenada sobrescribiría cada acción)
      marcha().politica = null;
      r.step(Math.round(0.5 / r.sim.dt));
      const mo0 = r.sim.model as unknown as { body_mass: Float64Array; geom_friction: Float64Array };
      foto = { qpos: Float64Array.from(r.sim.qpos), qvel: Float64Array.from(r.sim.qvel), t: r.sim.time, masa: mo0.body_mass[r.sim.bodies.get('base')!], friccion: Float64Array.from(mo0.geom_friction) };
    }
    const s = r.sim;
    const mo = s.model as unknown as { body_mass: Float64Array; geom_friction: Float64Array; ngeom: number };
    const d = s.data as unknown as { time: number; qacc_warmstart: Float64Array; xfrc_applied: Float64Array };
    // de vuelta al estado de pie, y aleatorización desde los valores originales: masa del cuerpo y fricción
    s.qpos.set(foto!.qpos);
    s.qvel.set(foto!.qvel);
    d.time = foto!.t;
    d.qacc_warmstart.fill(0);
    d.xfrc_applied.fill(0);
    mo.body_mass[s.bodies.get('base')!] = foto!.masa * en(0.9, 1.1);
    const k = en(0.6, 1.2);
    for (let g = 0; g < mo.ngeom; g++) mo.geom_friction[3 * g] = foto!.friccion[3 * g] * k;
    s.forward();
    marcha().reiniciar(s.time);
    cmd = mandoAlAzar();
    cambioMando = en(4, 6);
    empujes = Array.from({ length: rng.next() < 0.7 ? 2 : 0 }, () => {
      const a = en(0, 2 * Math.PI);
      const f = en(30, 70);
      return { t0: en(1.5, 9), f: [f * Math.cos(a), f * Math.sin(a), 0] };
    });
    pasos = 0;
    return { obs: marcha().observacion(s, cmd) };
  }
  if (m.op === 'step') {
    if (!r) throw new Error('step antes de reset');
    const s = r.sim;
    const a = (m.accion as number[]).map((x) => Math.max(-1, Math.min(1, x)));
    const g = marcha();
    let cambio = 0;
    for (let i = 0; i < 12; i++) {
      cambio += (a[i] - g.accionAnterior[i]) ** 2;
      g.residuo[i] = 0.2 * a[i];
      g.accionAnterior[i] = a[i];
    }
    const t = pasos * CONTROL;
    if (t >= cambioMando) {
      cmd = mandoAlAzar();
      cambioMando = Infinity;
    }
    const xf = (s.data as unknown as { xfrc_applied: Float64Array }).xfrc_applied;
    const base = s.bodies.get('base')!;
    const n = Math.round(CONTROL / s.dt);
    let par = 0;
    for (let k = 0; k < n; k++) {
      const tk = t + k * s.dt;
      const e = empujes.find((x) => tk >= x.t0 && tk < x.t0 + 0.1);
      for (let i = 0; i < 3; i++) xf[6 * base + i] = e ? e.f[i] : 0;
      r.setCommand(cmd);
      r.step(1);
      for (let c = 0; c < s.ctrl.length; c++) par += s.ctrl[c] * s.ctrl[c];
    }
    pasos++;
    const c = cuerpo();
    const ev = (c.vx - cmd.v[0]) ** 2 + (c.vy - cmd.v[1]) ** 2;
    const ew = (c.wz - cmd.w) ** 2;
    const caido = c.altura < 0.15 || c.g[2] > -0.5;
    let recompensa =
      Math.exp(-ev / 0.04) + 0.5 * Math.exp(-ew / 0.1) - 1.0 * (c.g[0] ** 2 + c.g[1] ** 2) - 10 * (c.altura - 0.27) ** 2 - 0.01 * cambio - 2e-6 * (par / n) - 0.02 * a.reduce((x, y) => x + y * y, 0) + 0.1;
    if (caido) recompensa -= 5;
    return { obs: g.observacion(s, cmd), recompensa, fin: caido, truncado: !caido && pasos >= PASOS_MAX, info: { ev: Math.sqrt(ev), ew: Math.sqrt(ew), caido } };
  }
  if (m.op === 'cerrar') {
    r?.dispose();
    process.exit(0);
  }
  throw new Error(`orden desconocida: ${String(m.op)}`);
}

const rl = createInterface({ input: process.stdin });
let cola = Promise.resolve();
rl.on('line', (linea) => {
  cola = cola.then(async () => {
    try {
      const t0 = performance.now();
      const res = (await atender(JSON.parse(linea))) as Record<string, unknown>;
      res.ms = performance.now() - t0; // cálculo de esta orden en Node (para separar el coste de la comunicación)
      process.stdout.write(JSON.stringify(res) + '\n');
    } catch (e) {
      process.stdout.write(JSON.stringify({ error: String((e as Error).message ?? e) }) + '\n');
    }
  });
});
