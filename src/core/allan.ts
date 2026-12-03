// Varianza de Allan con solape (IEEE Std 952), para caracterizar el ruido de una IMU como en su hoja de datos.
//   σ²(T) = 1/(2T²(N−2m)) · Σ (θ[k+2m] − 2θ[k+m] + θ[k])²,   θ = integral de la medida, T = m·Δt

/** Desviación de Allan de una serie muestreada cada dt, en los tiempos de agrupación `tiempos` [s]. */
export function desviacionAllan(x: ArrayLike<number>, dt: number, tiempos: number[]): { T: number; adev: number }[] {
  const n = x.length;
  const theta = new Float64Array(n + 1);
  for (let i = 0; i < n; i++) theta[i + 1] = theta[i] + x[i] * dt;
  const out: { T: number; adev: number }[] = [];
  for (const T of tiempos) {
    const m = Math.round(T / dt);
    if (m < 1 || 2 * m >= n) continue;
    let s = 0;
    for (let k = 0; k + 2 * m <= n; k++) {
      const d = theta[k + 2 * m] - 2 * theta[k + m] + theta[k];
      s += d * d;
    }
    const Tm = m * dt;
    out.push({ T: Tm, adev: Math.sqrt(s / (2 * Tm * Tm * (n + 1 - 2 * m))) });
  }
  return out;
}

/** Tiempos de agrupación espaciados logarítmicamente (k por década) entre t0 y t1. */
export const tiemposLog = (t0: number, t1: number, k = 10) =>
  Array.from({ length: Math.floor(k * Math.log10(t1 / t0)) + 1 }, (_, i) => t0 * 10 ** (i / k));
