// Barómetro y magnetómetro terrestres (hito 17), los de la ZED 2 (su driver no los publica por defecto: publish_baro y
// publish_mag a false; la ficha dice si se publican). Modelos de error:
//   barómetro:    p = p_ISA(altitud del sensor) + deriva (paseo aleatorio, Pa/√s) + N(0, σ_p);
//                 p_ISA(h) = 101325·(1 − 2,25577e−5·h)^5,25588 [Pa]
//   magnetómetro: B = Rᵀ·B_tierra + hierro duro (fijo, sorteado una vez) + N(0, σ_B) en el marco del sensor;
//                 B_tierra en el mundo (ENU: x este, y norte, z arriba) con su intensidad, inclinación y declinación.
import type { Sim } from './sim';
import type { Rng } from './rng';

export const presionIsa = (h: number) => 101325 * Math.pow(1 - 2.25577e-5 * h, 5.25588);

export interface BarometroSpec {
  site: string;
  hz: number;
  /** Ruido blanco [Pa] y deriva [Pa/√s]. */
  sigma: number;
  deriva: number;
  /** Altitud del origen del mundo [m]. */
  altitudOrigen: number;
}

export class Barometro {
  private siguiente = 0;
  private sesgo = 0;
  private t = 0;
  constructor(
    readonly s: BarometroSpec,
    private readonly rng: Rng,
  ) {}
  poll(sim: Sim): { stamp: number; presion: number } | null {
    if (sim.time + 1e-12 < this.siguiente) return null;
    this.siguiente += 1 / this.s.hz;
    const dt = sim.time - this.t;
    this.t = sim.time;
    this.sesgo += this.s.deriva * Math.sqrt(Math.max(dt, 0)) * this.rng.gauss();
    const h = this.s.altitudOrigen + sim.sitePos(this.s.site)[2];
    return { stamp: sim.time, presion: presionIsa(h) + this.sesgo + this.s.sigma * this.rng.gauss() };
  }
}

export interface MagnetometroTerrestreSpec {
  site: string;
  hz: number;
  /** Campo terrestre: intensidad [T], inclinación (hacia abajo) y declinación (al este) [rad]. */
  intensidad: number;
  inclinacion: number;
  declinacion: number;
  /** Ruido blanco [T] y hierro duro (σ del offset fijo por eje) [T]. */
  sigma: number;
  hierroDuro: number;
}

/** Campo terrestre en el mundo ENU [T]. */
export function campoTierra(s: Pick<MagnetometroTerrestreSpec, 'intensidad' | 'inclinacion' | 'declinacion'>): number[] {
  const h = s.intensidad * Math.cos(s.inclinacion);
  return [h * Math.sin(s.declinacion), h * Math.cos(s.declinacion), -s.intensidad * Math.sin(s.inclinacion)];
}

export class MagnetometroTerrestre {
  private siguiente = 0;
  readonly offset: number[];
  constructor(
    readonly s: MagnetometroTerrestreSpec,
    private readonly rng: Rng,
  ) {
    this.offset = [0, 1, 2].map(() => s.hierroDuro * rng.gauss());
  }
  poll(sim: Sim): { stamp: number; campo: number[] } | null {
    if (sim.time + 1e-12 < this.siguiente) return null;
    this.siguiente += 1 / this.s.hz;
    const R = sim.siteMat(this.s.site);
    const B = campoTierra(this.s);
    // Rᵀ·B: del mundo al sensor
    const b = [0, 1, 2].map((i) => R[i] * B[0] + R[3 + i] * B[1] + R[6 + i] * B[2] + this.offset[i] + this.s.sigma * this.rng.gauss());
    return { stamp: sim.time, campo: b };
  }
}

/**
 * Termómetro interno (hito 17: los de la ZED 2, IMU y cada cámara): T = T_ambiente + ΔT·(1 − e^(−t/τ)) + N(0, σ),
 * el calentamiento de un aparato recién encendido hasta su régimen.
 */
export interface TermometroSpec {
  hz: number;
  ambiente: number;
  subida: number;
  tau: number;
  sigma: number;
}

export class Termometro {
  private siguiente = 0;
  constructor(
    readonly s: TermometroSpec,
    private readonly rng: Rng,
  ) {}
  poll(sim: Sim): { stamp: number; temperatura: number } | null {
    if (sim.time + 1e-12 < this.siguiente) return null;
    this.siguiente += 1 / this.s.hz;
    const T = this.s.ambiente + this.s.subida * (1 - Math.exp(-sim.time / this.s.tau));
    return { stamp: sim.time, temperatura: T + this.s.sigma * this.rng.gauss() };
  }
}
