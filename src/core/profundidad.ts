// Modelo de error de una cámara de profundidad (hito 9), tipo luz estructurada / estéreo activo (RealSense D435):
//   z_medida = z + N(0, σ(z)),  σ(z) = a + b·z²   (el error crece con el cuadrado de la distancia)
//   sin medida (NaN, como pide REP 118) fuera de [zMin, zMax] y en una fracción de píxeles al azar
//   cuantización de 1 mm (la salida de 16 bits de las cámaras reales)
// El render da la profundidad exacta; esto la corrompe con el Rng de cada fotograma (reproducible con la semilla).
import type { Rng } from './rng';

export interface ModeloProfundidad {
  /** σ = a + b·z² [m]. */
  a: number;
  b: number;
  zMin: number;
  zMax: number;
  /** Probabilidad de que un píxel válido no tenga medida. */
  huecos: number;
  /** Paso de cuantización [m]. */
  resolucion: number;
}

/** Del orden de una D435 a 640×480: ~2 mm a 0,5 m, ~1 cm a 2 m, ~4 cm a 4 m. */
export const D435: ModeloProfundidad = { a: 0.001, b: 0.0025, zMin: 0.15, zMax: 6, huecos: 0.01, resolucion: 0.001 };

export const sigmaProfundidad = (m: ModeloProfundidad, z: number) => m.a + m.b * z * z;

/** Corrompe en sitio un mapa de profundidad exacta [m] (0 o no finito = sin superficie). */
export function ruidoProfundidad(z: Float32Array, rng: Rng, m: ModeloProfundidad = D435) {
  for (let i = 0; i < z.length; i++) {
    const v = z[i];
    if (!(v >= m.zMin && v <= m.zMax) || rng.next() < m.huecos) {
      z[i] = NaN;
      continue;
    }
    const n = v + sigmaProfundidad(m, v) * rng.gauss();
    z[i] = Math.round(n / m.resolucion) * m.resolucion;
  }
}

/**
 * Lo mismo, más rápido (para 640×480 a 30 Hz): normales y uniformes de unas tablas precalculadas con la semilla, y
 * cada fotograma empieza en un punto al azar de ellas. Sigue siendo reproducible; dos fotogramas solo comparten
 * secuencia de ruido si caen en el mismo punto (1 entre 2²⁰).
 */
export class RuidoProfundidad {
  private readonly normales: Float32Array;
  private readonly uniformes: Float32Array;
  private readonly mascara: number;
  constructor(
    rng: Rng,
    readonly m: ModeloProfundidad = D435,
    bits = 20,
  ) {
    const n = 1 << bits;
    this.mascara = n - 1;
    this.normales = new Float32Array(n);
    this.uniformes = new Float32Array(n);
    for (let i = 0; i < n; i++) {
      this.normales[i] = rng.gauss();
      this.uniformes[i] = rng.next();
    }
  }
  /** Corrompe en sitio el mapa del fotograma; `rng` solo elige dónde empezar en las tablas. */
  aplicar(z: Float32Array, rng: Rng) {
    const { a, b, zMin, zMax, huecos, resolucion } = this.m;
    const k = this.mascara;
    let j = Math.floor(rng.next() * (k + 1));
    let h = Math.floor(rng.next() * (k + 1));
    const inv = 1 / resolucion;
    for (let i = 0; i < z.length; i++) {
      const v = z[i];
      const u = this.uniformes[(h = (h + 1) & k)];
      if (!(v >= zMin && v <= zMax) || u < huecos) {
        z[i] = NaN;
        continue;
      }
      z[i] = Math.round((v + (a + b * v * v) * this.normales[(j = (j + 1) & k)]) * inv) * resolucion;
    }
  }
}
