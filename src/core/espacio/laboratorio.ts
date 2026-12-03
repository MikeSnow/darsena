// Escena orbital «de verdad» (hito 7): el caza de 04-robot-rpo en el LVLH de un objetivo que sigue una órbita
// propagada con J2, arrastre y radiación, en vez de la aproximación de Clohessy-Wiltshire.
//
// MuJoCo integra el caza en el marco LVLH (su «mundo»). Aquí se calcula, en cada paso:
//   - la fuerza que lo mueve como en la realidad: m·a_rel exacta (relativo.ts), con arrastre y radiación propios;
//   - los pares de gradiente de gravedad y de los magnetopares (m × B);
//   - el consumo de propelente de las válvulas (la masa y la inercia bajan; sin propelente no empujan);
//   - la luz del Sol (dirección y sombra) para la cámara, y las medidas de los sensores espaciales.
// Simplificación: la actitud se integra en el marco LVLH, que gira a ~n = 1,1·10⁻³ rad/s; se desprecian los pares
// ficticios de ese giro (del orden de I·n², 10⁻⁹ N·m en el caza). Los giróscopos sí miden el giro inercial.
import type { Sim } from '../sim';
import type { Rng } from '../rng';
import { COMPLETO, Elementos, elementosAEstado, G0, iluminacion, ModeloFuerzas, MU, posicionSol, RE, Satelite } from './orbita';
import { campoMagnetico } from './entorno';
import { OrbitaObjetivo } from './relativo';
import { GNSS_ORBITAL, GnssOrbital, Magnetometro, SensorSolar, StarTracker } from './sensores';
import { magnetometroDesdeParametros, sensorSolarDesdeParametros, starTrackerDesdeParametros, type FichaSensor } from '../../sensores/catalogo';
import nst from '../../../sensores/nst.json';
import nfss411 from '../../../sensores/nfss411.json';
import rm3100 from '../../../sensores/rm3100.json';

/** Sensores de actitud del caza: modelos comerciales del catálogo (hito 15). */
export const SENSORES_CAZA = {
  starTracker: starTrackerDesdeParametros((nst as unknown as FichaSensor).parametros),
  sensorSolar: sensorSolarDesdeParametros((nfss411 as unknown as FichaSensor).parametros),
  magnetometro: magnetometroDesdeParametros((rm3100 as unknown as FichaSensor).parametros),
};
import { cross, esc, matq, mtv, mv, norma, qconj, qmul, qrot, Q, sum, traspuesta, unit, V3 } from './vec';

/** Impulso específico del CO₂ como gas frío [s]. */
export const ISP_CO2 = 45;
/** Velocidad máxima de la rueda de reacción [rad/s] (≈ 5700 rpm): saturada, ya no da par en ese sentido. */
export const RUEDA_VEL_MAX = 600;
/** Dipolo máximo de cada magnetopar [A·m²] (los de un cubesat de 1U–3U). */
export const MAGNETOPAR_MAX = 0.2;

export interface OpcionesEspacio {
  /** Órbita del objetivo (por defecto, la de la Estación Espacial a 400 km). */
  elementos: Elementos;
  fuerzas: ModeloFuerzas;
  objetivo: Satelite;
  /** Área, Cd y Cr del caza (su masa sale de MuJoCo). */
  caza: Omit<Satelite, 'masa'>;
  /** Propelente a bordo al empezar [kg] (está incluido en la masa del caza). */
  propelente: number;
}
export const ESPACIO_POR_DEFECTO: OpcionesEspacio = {
  elementos: { a: RE + 400e3, e: 0.0005, i: (51.6 * Math.PI) / 180, raan: 0.3, argp: 0.5, nu: 0.2 },
  fuerzas: COMPLETO,
  objetivo: { masa: 100, area: 1, cd: 2.2, cr: 1.3 },
  caza: { area: 0.0045, cd: 2.2, cr: 1.3 },
  propelente: 0.2, // dos cartuchos de CO₂ de 88 g y algo más (el caza de 04-robot-rpo lleva cartuchos)
};

/** Lo que publica la escena orbital además de lo del laboratorio RPO. */
export type SalidaEspacio =
  | { topic: string; tipo: 'cuaternion'; stamp: number; q: Q }
  | { topic: string; tipo: 'vector'; stamp: number; v: V3 }
  | { topic: string; tipo: 'magnetico'; stamp: number; v: V3 }
  | { topic: string; tipo: 'gnss'; stamp: number; r: V3; vel: V3 }
  | { topic: string; tipo: 'escalar'; stamp: number; valor: number };

export class EspacioOrbital {
  readonly orbita: OrbitaObjetivo;
  readonly o: OpcionesEspacio;
  propelente: number;
  /** Δv gastado por las válvulas (Σ F·dt / m) [m/s]. */
  dv = 0;
  /** Dipolo ordenado a los magnetopares, en el cuerpo [A·m²]. */
  magnetopar: V3 = [0, 0, 0];
  private readonly st: StarTracker;
  private readonly ss: SensorSolar;
  private readonly mg: Magnetometro;
  private readonly gn: GnssOrbital;
  private siguientePropelente = 0;
  private readonly cazaId: number;

  constructor(
    private readonly sim: Sim,
    rng: Rng,
    opciones: Partial<OpcionesEspacio> = {},
  ) {
    this.o = { ...ESPACIO_POR_DEFECTO, ...opciones };
    this.orbita = new OrbitaObjetivo(elementosAEstado(this.o.elementos), sim.dt, this.o.fuerzas, this.o.objetivo);
    this.propelente = this.o.propelente;
    this.st = new StarTracker(SENSORES_CAZA.starTracker, rng.fork('star_tracker'));
    this.ss = new SensorSolar(SENSORES_CAZA.sensorSolar, rng.fork('sol'));
    this.mg = new Magnetometro(SENSORES_CAZA.magnetometro, rng.fork('magnetometro'));
    this.gn = new GnssOrbital(GNSS_ORBITAL, rng.fork('gnss'));
    this.cazaId = sim.bodies.get('caza')!;
  }

  private satCaza(masa: number): Satelite {
    return { masa, ...this.o.caza };
  }

  /** Aceleración relativa exacta del caza (LVLH) con posición p y velocidad v relativas. */
  aceleracion(p: ArrayLike<number>, v: ArrayLike<number>, masa: number): V3 {
    return this.orbita.aceleracionRelativa(p, v, this.satCaza(masa));
  }

  /**
   * Consume el propelente de las válvulas abiertas durante dt. Devuelve la máscara que de verdad empuja (0 si
   * no queda) y actualiza la masa y la inercia del caza en MuJoCo.
   */
  consumir(mascara: number, dt: number, empuje: number, masaTotal: number): { mascara: number; dm: number } {
    let n = 0;
    for (let m = mascara; m; m >>= 1) n += m & 1;
    if (!n) return { mascara, dm: 0 };
    if (this.propelente <= 0) return { mascara: 0, dm: 0 };
    const dm = Math.min(this.propelente, (n * empuje * dt) / (ISP_CO2 * G0));
    this.propelente -= dm;
    this.dv += (n * empuje * dt) / masaTotal;
    const bm = this.sim.model.body_mass as Float64Array;
    const bi = this.sim.model.body_inertia as Float64Array;
    const k = (bm[this.cazaId] - dm) / bm[this.cazaId];
    bm[this.cazaId] -= dm;
    for (let i = 0; i < 3; i++) bi[3 * this.cazaId + i] *= k;
    return { mascara, dm };
  }

  /** Actitud del caza: cuerpo → LVLH (la de MuJoCo) y cuerpo → inercial. */
  actitud(): { qL: Q; qI: Q } {
    const qL = this.sim.bodyPose('caza').q as Q;
    const qLvlhEci = matq(traspuesta(this.orbita.actual.R)); // LVLH → ECI
    return { qL, qI: qmul(qLvlhEci, qL) };
  }

  /** Un vector en ECI expresado en el cuerpo del caza. */
  private aCuerpo(vEci: ArrayLike<number>, qL: Q): V3 {
    return qrot(qconj(qL), mv(this.orbita.actual.R, vEci));
  }

  /** Dirección del Sol en el LVLH (unitaria) y fracción iluminada: la luz de la cámara. */
  luz(): { sol: V3; iluminacion: number } {
    const m = this.orbita.actual;
    const rs = posicionSol(m.t);
    return { sol: unit(mv(m.R, rs)), iluminacion: iluminacion(m.obj.r, rs, this.o.fuerzas.sombra) };
  }

  /** Giro del marco LVLH visto en el cuerpo: lo que hay que sumar al giróscopo de MuJoCo para el giro inercial. */
  giroMarco(): V3 {
    const { qL } = this.actitud();
    return qrot(qconj(qL), this.orbita.actual.w);
  }

  /**
   * Pares externos sobre el caza, en el marco del mundo (LVLH), para xfrc_applied: gradiente de gravedad y
   * magnetopares (m × B, con el dipolo saturado a ±MAGNETOPAR_MAX).
   */
  pares(): V3 {
    const { qL } = this.actitud();
    const m = this.orbita.actual;
    const pCaza = this.sim.bodyPose('caza').p;
    const rEci = sum(m.obj.r, mtv(m.R, pCaza));
    // gradiente de gravedad: τ = 3μ/r⁵ · (r_b × I·r_b), con la inercia principal del caza (ejes del cuerpo)
    const rb = this.aCuerpo(rEci, qL);
    const bi = this.sim.model.body_inertia as Float64Array;
    const I = [bi[3 * this.cazaId], bi[3 * this.cazaId + 1], bi[3 * this.cazaId + 2]];
    const rn = norma(rb);
    const tg = esc(cross(rb, [I[0] * rb[0], I[1] * rb[1], I[2] * rb[2]]), (3 * MU) / rn ** 5);
    const dip = this.magnetopar.map((x) => Math.max(-MAGNETOPAR_MAX, Math.min(MAGNETOPAR_MAX, x))) as V3;
    const tm = cross(dip, this.aCuerpo(campoMagnetico(rEci, m.t), qL));
    return qrot(qL, sum(tg, tm));
  }

  /** Tras cada paso de física: avanza el objetivo. */
  avanzar() {
    this.orbita.avanzar();
  }

  /** Medidas de los sensores espaciales en este instante (las que tocan). `perdido(nombre)`: fallos. */
  medir(perdido: (sensor: string) => boolean): SalidaEspacio[] {
    const out: SalidaEspacio[] = [];
    const m = this.orbita.actual;
    const t = m.t;
    const { qL, qI } = this.actitud();
    const pCaza = this.sim.bodyPose('caza').p;
    const vCaza = this.sim.sensor('vel_caza');
    const rEci = sum(m.obj.r, mtv(m.R, pCaza));
    const vEci = sum(m.obj.v, mtv(m.R, sum(vCaza, cross(m.w, pCaza))));
    const rs = posicionSol(t);
    const solB = unit(this.aCuerpo(rs, qL));
    const st = this.st.medir(t, qI, solB);
    if (st && !perdido('star_tracker')) out.push({ topic: '/caza/star_tracker', tipo: 'cuaternion', stamp: t, q: st });
    const ss = this.ss.medir(t, solB, iluminacion(rEci, rs, this.o.fuerzas.sombra));
    if (ss && !perdido('sol')) out.push({ topic: '/caza/sol', tipo: 'vector', stamp: t, v: ss });
    const mg = this.mg.medir(t, this.aCuerpo(campoMagnetico(rEci, t), qL));
    if (mg && !perdido('magnetometro')) out.push({ topic: '/caza/magnetometro', tipo: 'magnetico', stamp: t, v: mg });
    const gn = this.gn.medir(t, rEci, vEci);
    if (gn && !perdido('gnss')) out.push({ topic: '/caza/gnss', tipo: 'gnss', stamp: gn.stamp, r: gn.r, vel: gn.v });
    if (t + 1e-9 >= this.siguientePropelente) {
      this.siguientePropelente += 1;
      out.push({ topic: '/caza/propelente', tipo: 'escalar', stamp: t, valor: this.propelente });
    }
    return out;
  }
}
