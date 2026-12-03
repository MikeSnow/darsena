// Gemelo digital (hito 11): ensayos de identificación y su formato. Un ensayo es lo que graba el robot real de
// 04-robot-rpo en la mesa (o Dársena haciendo de robot): las órdenes que se mandaron y las poses que midió la cámara
// cenital, con su instante. De ahí se ajustan los parámetros de la simulación (ajuste.ts).
//
// Protocolo de excitación (el mismo en la mesa real): pulsos cortos de cada par de válvulas (+x, −x, +y, −y del caza),
// cada uno seguido de una deriva libre, con el rumbo sujeto por la rueda; un par de cada sentido seguidos, así el
// caza vuelve casi a donde estaba y no toca los bordes.
import { aleatorizar, RANGOS } from '../core/aleatorizacion';
import { Rng } from '../core/rng';
import { valvulasPara } from '../core/rpo';
import { SimRunner } from '../core/runner';

export interface Ensayo {
  /** Quién lo grabó: «darsena:<semilla>» (mundo aleatorizado que hace de robot) o «robot» (la mesa real). */
  fuente: string;
  /** Órdenes: instante [s], máscara de válvulas y par de la rueda [N·m]. */
  ordenes: { t: number; mascara: number; rueda: number }[];
  /** Poses medidas del caza (cámara cenital): instante de captura [s], x, y [m] y rumbo [rad]. */
  poses: { t: number; x: number; y: number; th: number }[];
  /** Solo si la fuente es Dársena: los parámetros verdaderos del mundo, para comprobar el ajuste. */
  verdad?: Record<string, number>;
}

/** Pares de válvulas del caza (empuje en el marco del caza, sin par neto). */
export const PARES = { '+x': [1, 0, 0], '-x': [-1, 0, 0], '+y': [0, 1, 0], '-y': [0, -1, 0] } as const;
export type Par = keyof typeof PARES;

/** Secuencia de excitación: (par, instante de inicio, duración del pulso). */
export function excitacion(pulso = 0.3, deriva = 1.5, ciclos = 3): { par: Par; t0: number; dur: number }[] {
  const out: { par: Par; t0: number; dur: number }[] = [];
  let t = 1; // un segundo quieto al principio: referencia de la cámara
  for (let c = 0; c < ciclos; c++)
    for (const par of ['+x', '-x', '+y', '-y'] as Par[]) {
      out.push({ par, t0: t, dur: pulso });
      t += pulso + deriva;
    }
  return out;
}

const rumbo = (q: ArrayLike<number>) => Math.atan2(2 * (q[3] * q[2] + q[0] * q[1]), 1 - 2 * (q[1] * q[1] + q[2] * q[2]));

/**
 * Graba un ensayo con Dársena haciendo de robot real: mundo aleatorizado con la semilla (que el ajuste no conoce),
 * la excitación de arriba y el rumbo sujeto con la rueda (PD sobre el giróscopo y la cámara, como haría el robot).
 */
export async function ensayoSimulado(semilla: number, tipo: 'identificacion' | 'validacion' = 'identificacion'): Promise<Ensayo> {
  const r = await SimRunner.create('mesa_rpo', semilla);
  // el mismo mundo (la misma semilla) en los dos ensayos; solo cambia dónde empieza el caza: la validación, en una
  // esquina y mirando a +x, para que la deriva de 10 s no lo lleve contra el objetivo ni los bordes
  const inicio = tipo === 'validacion' ? { x: [-0.22, -0.22], y: [-0.22, -0.22], rumbo: [0, 0] } : { x: [-0.05, 0.05], y: [-0.05, 0.05], rumbo: [-0.2, 0.2] };
  const verdad = aleatorizar(r, new Rng(semilla).fork('mundo'), { ...RANGOS.mesa_rpo, ...inicio, objetivo: { dx: [0, 0], dy: [0, 0], rumbo: [0, 0] } } as typeof RANGOS.mesa_rpo);
  const s = r.sim;
  const lab = r.lab!;
  // validación: un pulso corto de +x y 10 s de deriva libre, con la rueda parada (lo que pide el criterio del hito)
  const validacion = tipo === 'validacion';
  const pulsos = validacion ? [{ par: '+x' as Par, t0: 1, dur: 0.1 }] : excitacion();
  const fin = validacion ? 11.1 : pulsos[pulsos.length - 1].t0 + 2;
  const ordenes: Ensayo['ordenes'] = [];
  const poses: Ensayo['poses'] = [];
  let rumbo0: number | null = null;
  let ultima = -1;
  const pasosControl = Math.round(0.05 / s.dt); // 20 Hz, como acoplar.py
  for (let k = 0; s.time < fin; k++) {
    if (k % pasosControl === 0) {
      const t = s.time;
      const p = pulsos.find((x) => t >= x.t0 && t < x.t0 + x.dur);
      const f = p ? PARES[p.par] : [0, 0, 0];
      const mascara = valvulasPara(f[0], f[1], 0, 0.5);
      // rumbo: PD con la última pose de la cámara y el giróscopo
      const c = r.ultimas.get('/caza/pose_cenital');
      if (c && c.tipo === 'pose' && rumbo0 === null) rumbo0 = rumbo(c.q!);
      const e = c && c.tipo === 'pose' && rumbo0 !== null ? Math.atan2(Math.sin(rumbo(c.q!) - rumbo0), Math.cos(rumbo(c.q!) - rumbo0)) : 0;
      const rueda = validacion ? 0 : Math.max(-0.02, Math.min(0.02, 0.03 * e + 0.02 * (r.ultimaImu?.gyro[2] ?? 0)));
      lab.ordenar(mascara, false);
      lab.rueda = rueda;
      ordenes.push({ t: +t.toFixed(4), mascara, rueda: +rueda.toFixed(6) });
    }
    r.step(1);
    const c = r.ultimas.get('/caza/pose_cenital');
    if (c && c.tipo === 'pose' && c.stamp !== ultima) {
      ultima = c.stamp;
      poses.push({ t: +c.stamp.toFixed(4), x: c.p![0], y: c.p![1], th: rumbo(c.q!) });
    }
  }
  r.dispose();
  return { fuente: `darsena:${semilla}`, ordenes, poses, verdad };
}
