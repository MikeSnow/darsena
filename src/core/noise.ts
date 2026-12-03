// Modelos de error de sensores, con los mismos parámetros que una hoja de datos o un análisis de varianza de Allan.
import { Rng } from './rng';

/**
 * Ruido de un eje inercial: blanco + sesgo que deriva (paseo aleatorio) + sesgo inicial fijo.
 *   medida = verdad + b0 + b(t) + n,   n ~ N(0, (σ_n/√Δt)²),   b(t+Δt) = b(t) + σ_b·√Δt·N(0,1)
 * σ_n es la densidad del ruido blanco (p. ej. rad/s/√Hz = ARW) y σ_b la del paseo del sesgo (rad/s²/√Hz = RRW).
 */
export interface AxisNoise {
  /** Densidad del ruido blanco [unidad/√Hz]. */
  white: number;
  /** Densidad del paseo aleatorio del sesgo [unidad·√Hz/s… = unidad/s/√Hz]. */
  biasWalk: number;
  /** Desviación del sesgo inicial (de encendido a encendido) [unidad]. */
  biasInit: number;
  /**
   * Inestabilidad del sesgo: suma de procesos de Gauss-Markov de primer orden (desviación estacionaria y tiempo de
   * correlación [s]) que aproxima el ruido de parpadeo (1/f), el que da el «suelo» de la curva de Allan.
   * `sesgoParaInestabilidad` los calcula a partir del mínimo de Allan de la hoja de datos.
   */
  gm?: { sigma: number; tau: number }[];
}

type Gm = { sigma: number; tau: number }[];

/**
 * Varianza de Allan teórica de un eje con ruido blanco N [u/√Hz], paseo del sesgo K [u/s/√Hz] y procesos de
 * Gauss-Markov (σ, τc), a un tiempo de agrupación T [s]:
 *   blanco N²/T · paseo K²T/3 · cada GM (2σ²τc/T)·[1 − τc/(2T)·(3 − 4e^(−T/τc) + e^(−2T/τc))]
 */
export function varianzaAllan(T: number, N: number, K: number, gm: Gm = []): number {
  let v = (N * N) / T + (K * K * T) / 3;
  for (const g of gm) {
    const x = T / g.tau;
    v += ((2 * g.sigma * g.sigma * g.tau) / T) * (1 - (3 - 4 * Math.exp(-x) + Math.exp(-2 * x)) / (2 * x));
  }
  return v;
}

/** Mínimo de la desviación de Allan teórica (y dónde está), barriendo T de 10 ms a 10⁶ s. */
export function minimoAllan(N: number, K: number, gm: Gm = []): { T: number; adev: number } {
  let mejor = { T: 0, adev: Infinity };
  for (let k = 0; k <= 800; k++) {
    const T = 10 ** (-2 + k / 100);
    const a = Math.sqrt(varianzaAllan(T, N, K, gm));
    if (a < mejor.adev) mejor = { T, adev: a };
  }
  return mejor;
}

/**
 * Sesgo de un eje con la inestabilidad B de la hoja de datos (el mínimo de la curva de Allan, como la dan las
 * hojas de MEMS), dado su ruido blanco N. El suelo de parpadeo se aproxima con 5 Gauss-Markov de igual varianza y
 * tiempos de correlación repartidos en dos décadas alrededor de Tc = 2·(N/B)² (donde el blanco ya ha bajado de
 * B); después sube un paseo aleatorio K que llega a B a 30·Tc, como en las curvas reales. La varianza de los
 * Gauss-Markov se ajusta (bisección) para que el mínimo de la curva teórica sea exactamente B.
 */
export function sesgoParaInestabilidad(N: number, B: number): { gm: Gm; K: number } {
  const Tc = Math.max(1, 2 * (N / B) ** 2);
  const taus = [0, 1, 2, 3, 4].map((i) => (Tc * 10 ** ((i - 2) / 2)) / 1.89);
  const K = B * Math.sqrt(3 / (30 * Tc));
  const gm = (s: number) => taus.map((tau) => ({ sigma: s, tau }));
  let lo = 0;
  let hi = B * 10;
  for (let i = 0; i < 60; i++) {
    const m = (lo + hi) / 2;
    if (minimoAllan(N, K, gm(m)).adev < B) lo = m;
    else hi = m;
  }
  return { gm: gm((lo + hi) / 2), K };
}

export class InertialNoise {
  readonly bias: Float64Array;
  /** Partes de Gauss-Markov del sesgo (inestabilidad): [proceso][eje]. */
  private readonly gm: Float64Array[];
  constructor(
    private readonly p: AxisNoise,
    private readonly rng: Rng,
    dims = 3,
  ) {
    this.bias = new Float64Array(dims).map(() => p.biasInit * rng.gauss());
    this.gm = (p.gm ?? []).map((g) => new Float64Array(dims).map(() => g.sigma * rng.gauss()));
  }
  /** Corrompe en sitio un vector verdadero muestreado cada dt segundos. */
  apply(v: Float64Array | number[], dt: number): void {
    const sw = this.p.white / Math.sqrt(dt);
    const sb = this.p.biasWalk * Math.sqrt(dt);
    // Gauss-Markov exacto en tiempo discreto: x ← a·x + σ·√(1−a²)·w (estacionario con desviación σ)
    const gm = this.p.gm ?? [];
    for (let i = 0; i < this.bias.length; i++) {
      this.bias[i] += sb * this.rng.gauss();
      let x = this.bias[i];
      for (let k = 0; k < gm.length; k++) {
        const a = Math.exp(-dt / gm[k].tau);
        this.gm[k][i] = a * this.gm[k][i] + gm[k].sigma * Math.sqrt(1 - a * a) * this.rng.gauss();
        x += this.gm[k][i];
      }
      v[i] += x + sw * this.rng.gauss();
    }
  }
}

/** Ruido blanco simple con desviación fija por muestra. */
export const gaussian = (rng: Rng, sigma: number) => sigma * rng.gauss();

/** Cuantización (p. ej. un ADC de 16 bits o un lidar con resolución de 1 mm). */
export const quantize = (x: number, step: number) => (step > 0 ? Math.round(x / step) * step : x);

/** Retardo puro: entrega la muestra de hace `delay` segundos (cola por tiempo de simulación). */
export class Delay<T> {
  private q: { t: number; v: T }[] = [];
  constructor(private readonly delay: number) {}
  push(t: number, v: T) {
    this.q.push({ t, v });
  }
  /** Última muestra con t ≤ ahora − retardo (o null si aún no hay). */
  pop(now: number): { t: number; v: T } | null {
    let out: { t: number; v: T } | null = null;
    while (this.q.length && this.q[0].t <= now - this.delay + 1e-12) out = this.q.shift()!;
    return out;
  }
}
