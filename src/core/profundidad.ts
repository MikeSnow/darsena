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

/**
 * Estéreo activo (hito 17), lo que añade una D435 al ruido: dónde no hay medida.
 *   - sombras de la línea base: la profundidad es la del imager izquierdo; un píxel que el derecho (b a su derecha) no
 *     ve, porque algo más cerca lo tapa, no se puede emparejar. Se comprueba con el render del derecho: el punto se
 *     ve allí en u − fx·b/z; si el derecho tiene delante algo más cercano, sombra;
 *   - textura: el emparejamiento necesita contraste. El de la propia superficie (gradiente de la luminancia del color)
 *     más el del patrón del proyector IR, que cae con 1/z²: umbral·(alcance/z)² (en el alcance, justo el umbral).
 *     Con textura t por debajo del umbral, el píxel se pierde con probabilidad 1 − t/umbral.
 * Este es el modelo de referencia (con sus tests); la RGB-D del navegador lo hace igual en un shader (view/rgbd.ts).
 */
export interface Estereo {
  lineaBase: number;
  proyector: boolean;
  alcanceProyector: number;
  umbralTextura: number;
}

/**
 * Pone a 0 (sin medida) en `z` lo que no se empareja. `zDer`: profundidad del imager derecho (mismo tamaño y
 * focales); `lum`: luminancia 0–1 del color por píxel; filas de arriba abajo. Devuelve cuántos píxeles se pierden.
 */
export function mascaraEstereo(z: Float32Array, zDer: Float32Array, lum: Float32Array, ancho: number, alto: number, fx: number, e: Estereo, rng: Rng): number {
  let perdidos = 0;
  const salida = Float32Array.from(z);
  for (let v = 0; v < alto; v++)
    for (let u = 0; u < ancho; u++) {
      const i = v * ancho + u;
      const zi = z[i];
      if (!(zi > 0)) continue;
      // sombra: el punto, en el imager derecho
      const ur = Math.round(u - (fx * e.lineaBase) / zi);
      const zr = ur >= 0 && ur < ancho ? zDer[v * ancho + ur] : 0;
      let fuera = ur < 0 || (zr > 0 && zr < zi * 0.99 - 0.005);
      if (!fuera) {
        // textura: gradiente central de la luminancia, más la del proyector
        const l = (du: number, dv: number) => lum[Math.min(alto - 1, Math.max(0, v + dv)) * ancho + Math.min(ancho - 1, Math.max(0, u + du))];
        const t = Math.abs(l(1, 0) - l(-1, 0)) + Math.abs(l(0, 1) - l(0, -1)) + (e.proyector ? e.umbralTextura * (e.alcanceProyector / zi) ** 2 : 0);
        if (t < e.umbralTextura && rng.next() > t / e.umbralTextura) fuera = true;
      }
      if (fuera) {
        salida[i] = 0;
        perdidos++;
      }
    }
  z.set(salida);
  return perdidos;
}
