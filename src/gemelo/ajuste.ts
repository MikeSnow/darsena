// Gemelo digital (hito 11): ajuste de parámetros a partir de un ensayo y reproducción de sus órdenes.
//
// Lo que se puede identificar solo con la cámara cenital es la aceleración de cada par de válvulas (empuje / masa:
// sin medir fuerza, masa y empuje no se separan) y el arrastre del aire (por masa). Con 2 mm de ruido derivar
// dos veces no sirve; se usa el salto de velocidad en cada pulso: una recta a la posición en la deriva libre de
// antes y otra en la de después; su diferencia, en el marco del caza, dividida por la duración del pulso.
import { EMPUJE } from '../core/rpo';
import { SimRunner } from '../core/runner';
import type { Ensayo, Par } from './ensayo';

/** Máscara de cada par (bits de válvula, como valvulasPara). */
const MASCARAS: Record<Par, number> = { '+x': 0b1100, '-x': 0b0011, '+y': 0b11000000, '-y': 0b00110000 };
const EJE: Record<Par, [number, number]> = { '+x': [1, 0], '-x': [-1, 0], '+y': [0, 1], '-y': [0, -1] };

export interface Parametros {
  /** Aceleración que da cada par de válvulas [m/s²] (media de sus pulsos) y su dispersión. */
  pares: Record<Par, { a: number; sigma: number; n: number }>;
  /** Arrastre del aire por masa [1/s], o null si el ensayo no permite identificarlo. */
  arrastre: { d: number; sigma: number } | null;
}

/** Recta por mínimos cuadrados: posición = p0 + v·(t − tc). Devuelve la velocidad. */
function velocidad(ps: { t: number; v: number }[]): number {
  const tm = ps.reduce((a, p) => a + p.t, 0) / ps.length;
  const vm = ps.reduce((a, p) => a + p.v, 0) / ps.length;
  return ps.reduce((a, p) => a + (p.t - tm) * (p.v - vm), 0) / ps.reduce((a, p) => a + (p.t - tm) ** 2, 0);
}

/** Pulsos del ensayo: tramos seguidos con la máscara de un par. */
export function pulsos(e: Ensayo): { par: Par; t0: number; t1: number }[] {
  const out: { par: Par; t0: number; t1: number }[] = [];
  let actual: { par: Par; t0: number } | null = null;
  for (const o of e.ordenes) {
    const par = (Object.keys(MASCARAS) as Par[]).find((p) => MASCARAS[p] === o.mascara) ?? null;
    if (actual && par !== actual.par) {
      out.push({ ...actual, t1: o.t });
      actual = null;
    }
    if (par && !actual) actual = { par, t0: o.t };
  }
  return out;
}

export function ajustar(e: Ensayo): Parametros {
  const ps = pulsos(e);
  const por: Record<Par, number[]> = { '+x': [], '-x': [], '+y': [], '-y': [] };
  const decaimientos: number[] = [];
  for (const [k, p] of ps.entries()) {
    const antes = e.poses.filter((q) => q.t > p.t0 - 0.9 && q.t < p.t0 - 0.02);
    const despues = e.poses.filter((q) => q.t > p.t1 + 0.1 && q.t < p.t1 + 1.0);
    if (antes.length < 8 || despues.length < 8) continue;
    const va = [velocidad(antes.map((q) => ({ t: q.t, v: q.x }))), velocidad(antes.map((q) => ({ t: q.t, v: q.y })))];
    const vd = [velocidad(despues.map((q) => ({ t: q.t, v: q.x }))), velocidad(despues.map((q) => ({ t: q.t, v: q.y })))];
    const durante = e.poses.filter((q) => q.t >= p.t0 && q.t <= p.t1);
    const th = durante.length ? Math.atan2(durante.reduce((a, q) => a + Math.sin(q.th), 0), durante.reduce((a, q) => a + Math.cos(q.th), 0)) : 0;
    // salto de velocidad, en el marco del caza, sobre el eje del par
    const dv = [vd[0] - va[0], vd[1] - va[1]];
    const db = [Math.cos(th) * dv[0] + Math.sin(th) * dv[1], -Math.sin(th) * dv[0] + Math.cos(th) * dv[1]];
    const [ex, ey] = EJE[p.par];
    por[p.par].push((db[0] * ex + db[1] * ey) / (p.t1 - p.t0));
    // arrastre: la deriva de después, en dos mitades; v(t) = v0·e^(−d·t)
    const sig = ps[k + 1]?.t0 ?? Infinity;
    const deriva = e.poses.filter((q) => q.t > p.t1 + 0.1 && q.t < Math.min(sig, p.t1 + 1.6) - 0.02);
    if (deriva.length > 20) {
      const m = deriva.length >> 1;
      const v1 = Math.hypot(velocidad(deriva.slice(0, m).map((q) => ({ t: q.t, v: q.x }))), velocidad(deriva.slice(0, m).map((q) => ({ t: q.t, v: q.y }))));
      const v2 = Math.hypot(velocidad(deriva.slice(m).map((q) => ({ t: q.t, v: q.x }))), velocidad(deriva.slice(m).map((q) => ({ t: q.t, v: q.y }))));
      const dt = deriva[deriva.length - 1].t / 2 + deriva[m].t / 2 - (deriva[m - 1].t / 2 + deriva[0].t / 2);
      if (v1 > 0.02 && v2 > 0) decaimientos.push(Math.log(v1 / v2) / dt);
    }
  }
  // mediana (un pulso con transitorios no estropea la estimación) y dispersión
  const est = (xs: number[]) => {
    const n = xs.length;
    const o = [...xs].sort((a, b) => a - b);
    const m = n ? (n % 2 ? o[n >> 1] : (o[n / 2 - 1] + o[n / 2]) / 2) : NaN;
    const s = n > 1 ? Math.sqrt(xs.reduce((a, b) => a + (b - m) ** 2, 0) / (n - 1)) : NaN;
    return { a: m, sigma: s, n };
  };
  const pares = Object.fromEntries((Object.keys(por) as Par[]).map((p) => [p, est(por[p])])) as Parametros['pares'];
  const d = est(decaimientos);
  // con derivas de pocos segundos y un arrastre pequeño, la estimación no vale si su error es del orden del valor
  const arrastre = d.n >= 3 && d.sigma / Math.sqrt(d.n) < Math.abs(d.a) / 2 ? { d: d.a, sigma: d.sigma / Math.sqrt(d.n) } : null;
  return { pares, arrastre };
}

/** Aplica unos parámetros ajustados a una escena de la mesa recién creada (antes de simular). */
export function aplicar(r: SimRunner, p: Parametros) {
  const s = r.sim;
  const gear = s.model.actuator_gear as Float64Array;
  const masa = r.lab!.masaCaza;
  const aNominal = (2 * EMPUJE) / masa; // un par: dos válvulas
  const bits: Record<Par, number[]> = { '+x': [2, 3], '-x': [0, 1], '+y': [6, 7], '-y': [4, 5] };
  for (const par of Object.keys(bits) as Par[]) {
    if (!(p.pares[par].n > 0)) continue;
    for (const b of bits[par]) gear[6 * s.actuators.get(`valvula_${b}`)! + 2] = EMPUJE * (p.pares[par].a / aNominal);
  }
  if (p.arrastre) {
    const dof = s.model.dof_damping as Float64Array;
    for (const j of ['caza_x', 'caza_y']) dof[s.joints.get(j)!.dof] = p.arrastre.d * masa;
  }
}

/**
 * Reproduce las órdenes de un ensayo en la mesa (nominal, o con unos parámetros), desde la primera pose medida, y
 * devuelve el error de posición frente a lo medido a lo largo del tiempo.
 */
export async function reproducir(e: Ensayo, p: Parametros | null, semilla = 1): Promise<{ t: number; error: number }[]> {
  const r = await SimRunner.create('mesa_rpo', semilla);
  const s = r.sim;
  if (p) aplicar(r, p);
  // misma pose inicial que la medida
  const p0 = e.poses[0];
  const base = s.bodyPose('caza').p;
  const q = s.qpos;
  const jx = s.joints.get('caza_x')!.qpos;
  const jy = s.joints.get('caza_y')!.qpos;
  q[jx] = p0.x - (base[0] - q[jx]);
  q[jy] = p0.y - (base[1] - q[jy]);
  q[s.joints.get('caza_th')!.qpos] = p0.th;
  s.forward();
  const ordenes = [...e.ordenes];
  const out: { t: number; error: number }[] = [];
  let i = 0;
  const t0 = 0; // el ensayo y la reproducción empiezan a la vez (las órdenes llevan el tiempo del ensayo)
  while (s.time + t0 < e.poses[e.poses.length - 1].t) {
    const t = s.time + t0;
    while (ordenes.length && ordenes[0].t <= t + 1e-9) {
      const o = ordenes.shift()!;
      r.lab!.ordenar(o.mascara, false);
      r.lab!.rueda = o.rueda;
    }
    r.step(1);
    while (i < e.poses.length && e.poses[i].t <= s.time + t0 + 1e-9) {
      const v = s.bodyPose('caza').p;
      out.push({ t: e.poses[i].t, error: Math.hypot(v[0] - e.poses[i].x, v[1] - e.poses[i].y) });
      i++;
    }
  }
  r.dispose();
  return out;
}
