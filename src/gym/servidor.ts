// Servidor de entorno para Gymnasium (hito 8): una simulación sin interfaz que atiende órdenes por stdin y responde
// por stdout, una línea JSON por mensaje. La lanza el lado Python (ejemplos/rl/darsena_gym.py), una por entorno.
//
// Por qué tuberías y no Zenoh: un paso de RL necesita ida y vuelta, y por el puente cuesta ~1 ms (WSL, dos
// routers); por una tubería, decenas de µs. Con millones de pasos de entrenamiento, eso es la diferencia.
// La semántica es la del lockstep: la simulación solo avanza cuando llega la acción.
//
//   → {"op":"reset","semilla":1,"escena":"mesa_rpo","aleatorizar":true}      ← estado
//   → {"op":"step","mascara":12,"rueda":0.01,"periodo":0.1}                  ← estado (tras periodo s simulados)
//   → {"op":"cerrar"}
import '../modelos/lectorNode';
import { createInterface } from 'node:readline';
import { aleatorizar, RANGOS } from '../core/aleatorizacion';
import { Rng } from '../core/rng';
import { SimRunner } from '../core/runner';

let r: SimRunner | null = null;
let mundo: Record<string, number> = {};
let dv = 0;

const rumbo = (q: ArrayLike<number>) => Math.atan2(2 * (q[3] * q[2] + q[0] * q[1]), 1 - 2 * (q[1] * q[1] + q[2] * q[2]));
/** Rumbo de un cuaternión de MuJoCo (w, x, y, z). */
const rumboMj = (q: ArrayLike<number>) => Math.atan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] * q[2] + q[3] * q[3]));

function estado() {
  const s = r!.sim;
  const lab = r!.lab!;
  const c = r!.ultimas.get('/caza/pose_cenital');
  const o = r!.ultimas.get('/objetivo/pose_cenital');
  const med = (m: typeof c) => (m && m.tipo === 'pose' ? [m.p![0], m.p![1], rumbo(m.q!), m.stamp] : null);
  const vc = s.sensor('vel_caza');
  const vo = s.sensors.has('vel_objetivo') ? s.sensor('vel_objetivo') : [0, 0, 0];
  const sonda = s.sensor('pos_sonda');
  const puerto = s.sensor('pos_puerto');
  const pc = s.bodyPose('caza');
  const po = s.bodyPose('objetivo');
  return {
    t: s.time,
    // lo que tendría el robot real: cámara cenital (con ruido y retardo) y giróscopo
    medidas: { caza: med(c), objetivo: med(o), giro: r!.ultimaImu ? r!.ultimaImu.gyro[2] : 0 },
    // la verdad, para la recompensa y para evaluar (no para la política)
    verdad: {
      caza: [pc.p[0], pc.p[1], rumboMj(pc.q), vc[0], vc[1]],
      objetivo: [po.p[0], po.p[1], rumboMj(po.q)],
      sondaPuerto: [puerto[0] - sonda[0], puerto[1] - sonda[1]],
      vRel: Math.hypot(vc[0] - vo[0], vc[1] - vo[1]),
    },
    acoplado: lab.acoplado,
    dv,
  };
}

async function atender(m: Record<string, unknown>) {
  if (m.op === 'reset') {
    r?.dispose();
    const escena = (m.escena as string) ?? 'mesa_rpo';
    const semilla = Number(m.semilla ?? 1);
    r = await SimRunner.create(escena, semilla);
    mundo = m.aleatorizar === false ? {} : aleatorizar(r, new Rng(semilla).fork('mundo'), RANGOS[escena]);
    dv = 0;
    // un instante para que lleguen las primeras medidas de la cámara (su retardo)
    r.step(Math.round(0.1 / r.sim.dt));
    return { ...estado(), mundo }; // los parámetros del mundo, solo al empezar
  }
  if (m.op === 'step') {
    if (!r) throw new Error('step antes de reset');
    const lab = r.lab!;
    lab.ordenar(Number(m.mascara ?? 0), true);
    lab.rueda = Number(m.rueda ?? 0);
    const n = Math.max(1, Math.round(Number(m.periodo ?? 0.1) / r.sim.dt));
    const gear = r.sim.model.actuator_gear as Float64Array;
    for (let k = 0; k < n && !lab.acoplado; k++) {
      r.step(1);
      const mascara = lab.mascaraEfectiva;
      if (mascara)
        for (const [nombre, id] of r.sim.actuators)
          if (nombre.startsWith('valvula_') && (mascara >> Number(nombre.slice(8))) & 1) dv += (gear[6 * id + 2] * r.sim.dt) / lab.masaCaza;
    }
    return estado();
  }
  if (m.op === 'cerrar') {
    r?.dispose();
    process.exit(0);
  }
  throw new Error(`orden desconocida: ${String(m.op)}`);
}

const rl = createInterface({ input: process.stdin });
// en orden: cada línea se atiende entera antes de la siguiente
let cola = Promise.resolve();
rl.on('line', (linea) => {
  cola = cola.then(async () => {
    try {
      const t0 = performance.now();
      const res = (await atender(JSON.parse(linea))) as Record<string, unknown>;
      res.ms = performance.now() - t0; // tiempo de cálculo de esta orden (para medir el lado de Node)
      process.stdout.write(JSON.stringify(res) + '\n');
    } catch (e) {
      process.stdout.write(JSON.stringify({ error: String((e as Error).message ?? e) }) + '\n');
    }
  });
});
// al cerrarse la entrada no se fuerza la salida: el proceso acaba solo cuando termina la cola
