// Política entrenada (hito 17): un perceptrón multicapa con los pesos exportados de Stable-Baselines3 (la media de
// la acción de una MlpPolicy de PPO: capas ocultas con tanh y una capa lineal de salida). Sin dependencias: unas
// pocas multiplicaciones por paso de control.
export interface PesosPolitica {
  /** Capas en orden: W[salida][entrada] y b[salida]; tanh en todas menos la última. */
  capas: { W: number[][]; b: number[] }[];
  /** Normalización de la observación (si se entrenó con VecNormalize): media y desviación por componente. */
  media?: number[];
  desviacion?: number[];
  /** Límite de las observaciones normalizadas (VecNormalize.clip_obs). */
  recorte?: number;
}

export class Politica {
  constructor(readonly p: PesosPolitica) {}

  /** Acción (sin recortar) para una observación. */
  accion(obs: ArrayLike<number>): number[] {
    let x = Array.from(obs);
    if (this.p.media && this.p.desviacion) {
      const c = this.p.recorte ?? 10;
      x = x.map((v, i) => Math.max(-c, Math.min(c, (v - this.p.media![i]) / this.p.desviacion![i])));
    }
    this.p.capas.forEach((capa, k) => {
      const y = capa.b.slice();
      for (let o = 0; o < y.length; o++) {
        const w = capa.W[o];
        let s = y[o];
        for (let i = 0; i < x.length; i++) s += w[i] * x[i];
        y[o] = k < this.p.capas.length - 1 ? Math.tanh(s) : s;
      }
      x = y;
    });
    return x;
  }
}
