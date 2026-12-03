// Capas de depuración de la página (hito 17), lo que en Gazebo está en el menú «View» y aquí se calcula en el
// Worker: marcos de los cuerpos (los de TF), centros de masa (de cada cuerpo y del conjunto), inercias como la caja
// de densidad uniforme equivalente (la misma que dibuja MuJoCo) y contactos con su fuerza normal.
import type { Sim } from './sim';

export interface CapasDepuracion {
  marcos: boolean;
  cdm: boolean;
  inercias: boolean;
  contactos: boolean;
}

export interface DatosDepuracion {
  /** Marcos de los cuerpos: nombre, posición y matriz de rotación (por filas). */
  marcos: { nombre: string; p: number[]; R: number[] }[];
  /** Centros de masa de los cuerpos con masa, y el del conjunto (sin el mundo). */
  cdm: { nombre: string; p: number[]; masa: number }[];
  total: { p: number[]; masa: number } | null;
  /** Caja de inercia equivalente: centro, rotación de los ejes principales y semilados [m]. */
  inercias: { nombre: string; p: number[]; R: number[]; semilados: number[] }[];
  /** Contactos: punto, normal (del primer geom al segundo) y fuerza normal [N]. */
  contactos: { p: number[]; n: number[]; fuerza: number }[];
}

/**
 * Semilados de la caja de densidad uniforme con la misma masa y momentos principales que el cuerpo:
 * I₁ = m(b² + c²)/3 ⇒ a = √(3(I₂ + I₃ − I₁)/(2m)), y así con los otros dos.
 */
export function cajaInercia(masa: number, I: number[]): number[] {
  const [a, b, c] = I;
  const s = (x: number) => Math.sqrt(Math.max(0, (3 * x) / (2 * masa)));
  return [s(b + c - a), s(a + c - b), s(a + b - c)];
}

export function datosDepuracion(sim: Sim, capas: CapasDepuracion): DatosDepuracion {
  const m = sim.model as unknown as { nbody: number; body_mass: Float64Array; body_inertia: Float64Array };
  const d = sim.data as unknown as { xpos: Float64Array; xmat: Float64Array; xipos: Float64Array; ximat: Float64Array; subtree_com: Float64Array };
  const nombres: string[] = new Array(m.nbody).fill('');
  for (const [n, i] of sim.bodies) nombres[i] = n;
  const out: DatosDepuracion = { marcos: [], cdm: [], total: null, inercias: [], contactos: [] };
  const v3 = (a: Float64Array, i: number) => [a[3 * i], a[3 * i + 1], a[3 * i + 2]];
  const m9 = (a: Float64Array, i: number) => Array.from(a.subarray(9 * i, 9 * i + 9));
  for (let b = 1; b < m.nbody; b++) {
    const nombre = nombres[b] || `cuerpo_${b}`;
    if (capas.marcos) out.marcos.push({ nombre, p: v3(d.xpos, b), R: m9(d.xmat, b) });
    const masa = m.body_mass[b];
    if (masa <= 1e-6) continue;
    if (capas.cdm) out.cdm.push({ nombre, p: v3(d.xipos, b), masa });
    if (capas.inercias) out.inercias.push({ nombre, p: v3(d.xipos, b), R: m9(d.ximat, b), semilados: cajaInercia(masa, v3(m.body_inertia, b)) });
  }
  if (capas.cdm) {
    let masa = 0;
    for (let b = 1; b < m.nbody; b++) masa += m.body_mass[b];
    if (masa > 0) out.total = { p: v3(d.subtree_com, 0), masa };
  }
  if (capas.contactos) for (const c of sim.contactos(true)) out.contactos.push({ p: c.pos, n: c.normal, fuerza: c.fuerza });
  return out;
}
