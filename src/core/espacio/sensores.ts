// Sensores espaciales (hito 7), con su modelo de error. No dependen de MuJoCo: reciben la verdad y devuelven la
// medida, cada uno a su frecuencia y con su Rng (reproducibles con la semilla).
//
// Valores por defecto de equipos de cubesat comerciales (hojas de datos públicas, órdenes de magnitud):
//   star tracker  5″ en los ejes cruzados y 40″ en el de visión, 5 Hz, ciego con el Sol a menos de 30° del eje
//   sensor solar  0,5° (1σ), 10 Hz, campo de ±60°; no ve nada en sombra
//   magnetómetro  100 nT de ruido y 300 nT de sesgo (1σ), 10 Hz
//   GNSS          5 m y 5 cm/s (1σ) por eje, 1 Hz, 0,2 s de latencia
import type { Rng } from '../rng';
import { Delay } from '../noise';
import { cross, dot, qmul, qnorm, Q, unit, V3 } from './vec';

const SEG_ARCO = Math.PI / 180 / 3600;

/** Muestreo a frecuencia fija en tiempo de simulación (cuenta muestras: sumar 1/f acumula error). */
class Reloj {
  private n = 0;
  constructor(readonly rate: number) {}
  toca(t: number) {
    if (t * this.rate + 1e-9 < this.n) return false;
    this.n++;
    return true;
  }
}

/** Giro pequeño δθ (vector de rotación) como cuaternión. */
function qPequeno(d: ArrayLike<number>): Q {
  const ang = Math.hypot(d[0], d[1], d[2]);
  if (ang < 1e-15) return [1, 0, 0, 0];
  const s = Math.sin(ang / 2) / ang;
  return [Math.cos(ang / 2), d[0] * s, d[1] * s, d[2] * s];
}

// ---------------------------------------------------------------- star tracker
export interface StarTrackerSpec {
  rate: number;
  /** Error 1σ alrededor de los ejes x e y del sensor (cruzados) y del z (eje de visión) [rad]. */
  sigmaCruzado: number;
  sigmaVision: number;
  /** Ángulo mínimo entre el eje de visión y el Sol [rad]; por debajo, el sensor está deslumbrado. */
  exclusionSol: number;
}
export const STAR_TRACKER: StarTrackerSpec = { rate: 5, sigmaCruzado: 5 * SEG_ARCO, sigmaVision: 40 * SEG_ARCO, exclusionSol: (30 * Math.PI) / 180 };

export class StarTracker {
  private readonly reloj: Reloj;
  constructor(
    readonly spec: StarTrackerSpec,
    private readonly rng: Rng,
  ) {
    this.reloj = new Reloj(spec.rate);
  }
  /**
   * q: actitud verdadera (cuerpo → inercial). El sensor mira por +z del cuerpo. solCuerpo: dirección del Sol en
   * el cuerpo (unitaria). Devuelve la actitud medida, null si está deslumbrado, o undefined si no le toca.
   */
  medir(t: number, q: ArrayLike<number>, solCuerpo: ArrayLike<number>): Q | null | undefined {
    if (!this.reloj.toca(t)) return undefined;
    const s = this.spec;
    const ruido = [s.sigmaCruzado * this.rng.gauss(), s.sigmaCruzado * this.rng.gauss(), s.sigmaVision * this.rng.gauss()];
    if (Math.acos(Math.max(-1, Math.min(1, solCuerpo[2]))) < s.exclusionSol) return null;
    // error expresado en el marco del sensor (= cuerpo): q_medida = q ⊗ δq
    return qnorm(qmul(q, qPequeno(ruido)));
  }
}

// ---------------------------------------------------------------- sensor solar
export interface SensorSolarSpec {
  rate: number;
  /** Error angular 1σ por eje [rad]. */
  sigma: number;
  /** Semiángulo del campo de visión alrededor de +z del cuerpo [rad]. */
  campo: number;
  /** Fracción del disco solar visible por debajo de la cual no mide (sombra). */
  umbral: number;
}
export const SENSOR_SOLAR: SensorSolarSpec = { rate: 10, sigma: (0.5 * Math.PI) / 180, campo: (60 * Math.PI) / 180, umbral: 0.5 };

export class SensorSolar {
  private readonly reloj: Reloj;
  constructor(
    readonly spec: SensorSolarSpec,
    private readonly rng: Rng,
  ) {
    this.reloj = new Reloj(spec.rate);
  }
  /** Dirección medida del Sol en el cuerpo (unitaria), null si no lo ve, undefined si no le toca. */
  medir(t: number, solCuerpo: ArrayLike<number>, iluminacion: number): V3 | null | undefined {
    if (!this.reloj.toca(t)) return undefined;
    const s = this.spec;
    const e = [s.sigma * this.rng.gauss(), s.sigma * this.rng.gauss()];
    if (iluminacion < s.umbral || Math.acos(Math.max(-1, Math.min(1, solCuerpo[2]))) > s.campo) return null;
    // dos ángulos pequeños alrededor de dos ejes perpendiculares a la dirección del Sol
    const u1 = unit(cross(solCuerpo, Math.abs(solCuerpo[0]) < 0.9 ? [1, 0, 0] : [0, 1, 0]));
    const u2 = cross(solCuerpo, u1);
    const d = qPequeno([0, 1, 2].map((k) => e[0] * u1[k] + e[1] * u2[k]));
    const v = qmul(qmul(d, [0, solCuerpo[0], solCuerpo[1], solCuerpo[2]]), [d[0], -d[1], -d[2], -d[3]]);
    const n = Math.hypot(v[1], v[2], v[3]);
    return [v[1] / n, v[2] / n, v[3] / n];
  }
}

// ---------------------------------------------------------------- magnetómetro
export interface MagnetometroSpec {
  rate: number;
  /** Ruido blanco 1σ por muestra y sesgo de encendido 1σ por eje [T]. */
  sigma: number;
  sesgo: number;
}
export const MAGNETOMETRO: MagnetometroSpec = { rate: 10, sigma: 100e-9, sesgo: 300e-9 };

export class Magnetometro {
  private readonly reloj: Reloj;
  readonly sesgo: V3;
  constructor(
    readonly spec: MagnetometroSpec,
    private readonly rng: Rng,
  ) {
    this.reloj = new Reloj(spec.rate);
    this.sesgo = [spec.sesgo * rng.gauss(), spec.sesgo * rng.gauss(), spec.sesgo * rng.gauss()];
  }
  medir(t: number, bCuerpo: ArrayLike<number>): V3 | undefined {
    if (!this.reloj.toca(t)) return undefined;
    const s = this.spec;
    return [0, 1, 2].map((k) => bCuerpo[k] + this.sesgo[k] + s.sigma * this.rng.gauss()) as V3;
  }
}

// ---------------------------------------------------------------- GNSS en órbita
export interface GnssSpec {
  rate: number;
  sigmaPos: number;
  sigmaVel: number;
  latencia: number;
}
export const GNSS_ORBITAL: GnssSpec = { rate: 1, sigmaPos: 5, sigmaVel: 0.05, latencia: 0.2 };

export class GnssOrbital {
  private readonly reloj: Reloj;
  private readonly cola: Delay<{ r: V3; v: V3 }>;
  constructor(
    readonly spec: GnssSpec,
    private readonly rng: Rng,
  ) {
    this.reloj = new Reloj(spec.rate);
    this.cola = new Delay(spec.latencia);
  }
  /** Mete la medida del instante t (si le toca) y devuelve la que ya ha pasado su latencia (con su sello). */
  medir(t: number, r: ArrayLike<number>, v: ArrayLike<number>): { stamp: number; r: V3; v: V3 } | null {
    if (this.reloj.toca(t)) {
      const s = this.spec;
      const rr = [0, 1, 2].map((k) => r[k] + s.sigmaPos * this.rng.gauss()) as V3;
      const vv = [0, 1, 2].map((k) => v[k] + s.sigmaVel * this.rng.gauss()) as V3;
      this.cola.push(t, { r: rr, v: vv });
    }
    const out = this.cola.pop(t);
    return out ? { stamp: out.t, ...out.v } : null;
  }
}

/** Ángulo entre dos direcciones unitarias [rad]. */
export const anguloEntre = (a: ArrayLike<number>, b: ArrayLike<number>) => Math.acos(Math.max(-1, Math.min(1, dot(a, b))));
