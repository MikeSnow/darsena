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
}

export class InertialNoise {
  readonly bias: Float64Array;
  constructor(
    private readonly p: AxisNoise,
    private readonly rng: Rng,
    dims = 3,
  ) {
    this.bias = new Float64Array(dims).map(() => p.biasInit * rng.gauss());
  }
  /** Corrompe en sitio un vector verdadero muestreado cada dt segundos. */
  apply(v: Float64Array | number[], dt: number): void {
    const sw = this.p.white / Math.sqrt(dt);
    const sb = this.p.biasWalk * Math.sqrt(dt);
    for (let i = 0; i < this.bias.length; i++) {
      this.bias[i] += sb * this.rng.gauss();
      v[i] += this.bias[i] + sw * this.rng.gauss();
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
