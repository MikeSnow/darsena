// Escenarios declarativos (hito 10): una prueba completa descrita en JSON (escena, semilla, aleatorización,
// fallos, controlador, duración y criterio de éxito) que se ejecuta sin interfaz y sin ROS. Viven en escenarios/
// y los ejecuta `npm run escenario` y también `npm test` (y por tanto la comprobación diaria de Atalaya).
//
// {
//   "nombre": "acople en la mesa con la válvula 5 atascada",
//   "escena": "mesa_rpo", "semilla": 3, "aleatorizar": false,
//   "controlador": "acople",                    // guiado de src/control/acople.ts (o "ninguno")
//   "mandos": [{ "t": 0, "valvulas": 12 }],     // órdenes fijas en el tiempo (si no hay controlador)
//   "fallos": ["en 4 valvula 5 abierta"],
//   "duracion": 60,
//   "exito": { "acoplado": true, "tMax": 40 }    // o { "posicion": { "cuerpo": "robot", "cerca": [x, y], "radio": 0.2 } }
// }
import { aleatorizar, RANGOS } from '../core/aleatorizacion';
import { Rng } from '../core/rng';
import { SimRunner } from '../core/runner';
import { GuiadoAcople, HZ_GUIADO } from './acople';
import { aV2, type EscenarioV2 } from '../escenarios/escenario';

export interface Escenario {
  nombre: string;
  escena: string;
  semilla?: number;
  aleatorizar?: boolean;
  controlador?: 'acople' | 'ninguno';
  /** Órdenes en el tiempo: válvulas (máscara), rueda (N·m) o velocidad (v, w) de un vehículo. */
  mandos?: { t: number; valvulas?: number; rueda?: number; v?: [number, number, number]; w?: number }[];
  fallos?: string[];
  duracion: number;
  exito: Exito;
}

export type Exito =
  | { acoplado: true; tMax?: number }
  | { posicion: { cuerpo: string; cerca: [number, number] | [number, number, number]; radio: number } }
  | { huella: string }
  /** Que el modelo se quede quieto (ni se cae ni «explota»): velocidades < 0,05 al final y nada no finito. */
  | { quieto: true };

export interface ResultadoEscenario {
  nombre: string;
  ok: boolean;
  motivo: string;
  t: number;
  huella: string;
}

/** Ejecuta un escenario v1 (hito 10) o v2 (hito 14) sin interfaz y sin ROS y evalúa su criterio de éxito. */
export async function correrEscenario(entrada: Escenario | EscenarioV2): Promise<ResultadoEscenario> {
  const e = aV2(entrada);
  const semilla = e.semilla ?? 1;
  const r = await SimRunner.create(e, semilla);
  if (e.aleatorizar) {
    const base = r.construida.base;
    if (!base || !RANGOS[base]) throw new Error(`${e.nombre}: solo se aleatorizan las escenas con rangos (${Object.keys(RANGOS).join(', ')})`);
    aleatorizar(r, new Rng(semilla).fork('mundo'), RANGOS[base]);
  }
  for (const f of e.fallos ?? []) {
    const error = r.inyectarFallo(f);
    if (error) throw new Error(`${e.nombre}: ${error}`);
  }
  const s = r.sim;
  // un guiado por caza (dos en orbita_dos)
  const guiados = e.controlador === 'acople' ? r.labs.map((l) => new GuiadoAcople(l.prefijo)) : [];
  const cada = Math.max(1, Math.round(1 / HZ_GUIADO / s.dt));
  const mandos = [...(e.mandos ?? [])].sort((a, b) => a.t - b.t);
  const duracion = e.duracion ?? 5;
  const pasos = Math.round(duracion / s.dt);
  let tAcople = -1;
  for (let k = 0; k < pasos; k++) {
    while (mandos.length && mandos[0].t <= s.time + 1e-9) {
      const m = mandos.shift()!;
      if (m.valvulas !== undefined) r.lab?.ordenar(m.valvulas, false);
      if (m.rueda !== undefined && r.lab) r.lab.rueda = m.rueda;
      if (m.v || m.w !== undefined) r.setCommand({ v: m.v ?? [0, 0, 0], w: m.w ?? 0 });
    }
    if (k % cada === 0) for (const g of guiados) g.paso(r);
    r.step(1);
    // acoplado: todos los cazas de la escena
    if (r.labs.length && r.labs.every((l) => l.acoplado) && tAcople < 0) {
      tAcople = s.time;
      if (e.exito && 'acoplado' in e.exito) break;
    }
  }
  const huella = s.hash();
  const t = s.time;
  let ok = false;
  let motivo = '';
  const x = e.exito;
  if (!x) {
    // sin criterio: que corra sin errores y sin valores no finitos
    ok = Array.from(s.qpos).every(Number.isFinite) && Array.from(s.qvel).every(Number.isFinite);
    motivo = ok ? `corre ${t.toFixed(1)} s sin valores no finitos` : 'valores no finitos en el estado';
  } else if ('acoplado' in x) {
    ok = tAcople >= 0 && (x.tMax === undefined || tAcople <= x.tMax);
    motivo = tAcople >= 0 ? `acopla en ${tAcople.toFixed(1)} s${x.tMax !== undefined ? ` (máx. ${x.tMax} s)` : ''}` : `sin acoplar en ${duracion} s`;
  } else if ('posicion' in x) {
    const p = s.bodyPose(x.posicion.cuerpo).p;
    const d = Math.hypot(...x.posicion.cerca.map((c, i) => p[i] - c));
    ok = d <= x.posicion.radio;
    motivo = `${x.posicion.cuerpo} a ${d.toFixed(3)} m de ${JSON.stringify(x.posicion.cerca)} (radio ${x.posicion.radio})`;
  } else if ('quieto' in x) {
    const v = Array.from(s.qvel);
    const max = Math.max(0, ...v.map(Math.abs));
    ok = v.every(Number.isFinite) && max < 0.05;
    motivo = `velocidad máxima al final ${max.toExponential(2)}`;
  } else {
    ok = huella === x.huella;
    motivo = `huella ${huella}${ok ? '' : ` (se esperaba ${x.huella})`}`;
  }
  r.dispose();
  return { nombre: e.nombre, ok, motivo, t, huella };
}
