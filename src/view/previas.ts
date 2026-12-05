// Vistas previas de las medidas para el panel de sensores de la página: lo último de cada sensor, reducido para
// mandarlo unas veces por segundo (un barrido de lidar, una nube muestreada, los valores de una IMU…).
import type { SimRunner } from '../core/runner';
import { topicDe, type FichaSensor } from '../sensores/catalogo';
import vlp16 from '../../sensores/vlp16.json';

export type VistaPrevia =
  /** Lidar 2D: distancias por ángulo (NaN o ∞: sin eco). */
  | { topic: string; tipo: 'scan'; stamp: number; ranges: Float32Array; angleMin: number; angleInc: number }
  /** Lidar 3D: puntos muestreados (x, y, z en el marco del sensor) y cuántos tenía la nube. */
  | { topic: string; tipo: 'nube'; stamp: number; xyz: Float32Array; total: number }
  | { topic: string; tipo: 'imu'; stamp: number; gyro: number[]; accel: number[] }
  /** Cualquier otra medida: sus campos numéricos, con nombre. */
  | { topic: string; tipo: 'valores'; stamp: number; valores: [string, string][] };

const MAX_PUNTOS = 2500;
const VLP16 = vlp16 as unknown as FichaSensor;

const fmt = (x: number) => (Math.abs(x) >= 1000 || (Math.abs(x) < 1e-3 && x !== 0) ? x.toExponential(2) : x.toFixed(3));

function nube(topic: string, stamp: number, xyz: Float32Array): VistaPrevia {
  const n = xyz.length / 3;
  let validos = 0;
  for (let i = 0; i < n; i++) if (Number.isFinite(xyz[3 * i])) validos++;
  const paso = Math.max(1, Math.ceil(validos / MAX_PUNTOS));
  const out: number[] = [];
  let k = 0;
  for (let i = 0; i < n; i++) {
    if (!Number.isFinite(xyz[3 * i])) continue;
    if (k++ % paso === 0) out.push(xyz[3 * i], xyz[3 * i + 1], xyz[3 * i + 2]);
  }
  return { topic, tipo: 'nube', stamp, xyz: Float32Array.from(out), total: validos };
}

/** De una medida cualquiera, sus números con nombre (vectores como x y z). */
function valores(v: unknown, prefijo = ''): [string, string][] {
  if (typeof v === 'number') return [[prefijo || 'valor', fmt(v)]];
  if (typeof v === 'boolean') return [[prefijo || 'valor', v ? 'sí' : 'no']];
  if (Array.isArray(v) || ArrayBuffer.isView(v)) {
    const a = Array.from(v as ArrayLike<number>);
    if (a.length <= 4 && a.every((x) => typeof x === 'number')) return [[prefijo || 'valor', a.map(fmt).join('  ')]];
    return [[prefijo || 'valor', `${a.length} valores`]];
  }
  if (v && typeof v === 'object')
    return Object.entries(v as Record<string, unknown>)
      .filter(([k]) => !['topic', 'tipo', 'stamp', 'cuerpo'].includes(k))
      .flatMap(([k, x]) => valores(x, prefijo ? `${prefijo}.${k}` : k))
      .slice(0, 8);
  return [];
}

/** Las vistas previas de lo último que han medido los sensores de la escena (con el nombre de topic reasignado). */
export function vistasPrevias(r: SimRunner, nombre: (t: string) => string = (t) => t): VistaPrevia[] {
  const out: VistaPrevia[] = [];
  if (r.lastScan) out.push({ topic: nombre('/scan'), tipo: 'scan', stamp: r.sim.time, ranges: Float32Array.from(r.lastScan), angleMin: -Math.PI, angleInc: (2 * Math.PI) / r.lastScan.length });
  if (r.ultimaNube) out.push(nube(nombre(topicDe(VLP16, 'nube')!.nombre), r.ultimaNube.stamp, r.ultimaNube.xyz));
  for (const [t, m] of r.ultimasImu) out.push({ topic: nombre(t), tipo: 'imu', stamp: m.stamp, gyro: Array.from(m.gyro), accel: Array.from(m.accel) });
  for (const [t, m] of r.montados?.ultimas ?? []) {
    const v = m.valor as Record<string, unknown>;
    if (v && typeof v === 'object' && 'ranges' in v) {
      const s = v as unknown as { ranges: ArrayLike<number>; angleMin: number; angleInc: number };
      out.push({ topic: nombre(t), tipo: 'scan', stamp: m.stamp, ranges: Float32Array.from(s.ranges), angleMin: s.angleMin, angleInc: s.angleInc });
    } else if (v && typeof v === 'object' && 'xyz' in v) out.push(nube(nombre(t), m.stamp, (v as unknown as { xyz: Float32Array }).xyz));
    else if (v && typeof v === 'object' && 'gyro' in v && 'accel' in v) out.push({ topic: nombre(t), tipo: 'imu', stamp: m.stamp, gyro: Array.from(v.gyro as ArrayLike<number>), accel: Array.from(v.accel as ArrayLike<number>) });
    else out.push({ topic: nombre(t), tipo: 'valores', stamp: m.stamp, valores: valores(v) });
  }
  for (const [t, m] of r.ultimas) out.push({ topic: nombre(t), tipo: 'valores', stamp: m.stamp, valores: valores(m) });
  return out;
}
