// Laboratorio del CubeSat (hito 13): órbita circular, campo magnético (dipolo de IGRF) y Sol, magnetopares (par
// m × B) y ruedas de reacción, con sensores del catálogo (IMU ICM-42688, magnetómetro RM3100, sensor solar
// NFSS-411). El mundo de MuJoCo es el marco inercial (ECI) sin gravedad: el satélite flota en el origen y la
// órbita solo da el campo y el Sol que ve en cada instante. Pares ambientales (gradiente de gravedad, arrastre,
// radiación) no incluidos.
import type { Sim } from '../sim';
import type { Rng } from '../rng';
import { Imu } from '../sensors';
import { campoMagnetico } from './entorno';
import { elementosAEstado, iluminacion, posicionSol, propagarKepler, RE, type Elementos } from './orbita';
import { Magnetometro, SensorSolar } from './sensores';
import { cross, mtv, mv, norma, unit, type V3 } from './vec';
import { imuDesdeParametros, magnetometroDesdeParametros, sensorSolarDesdeParametros, type FichaSensor } from '../../sensores/catalogo';
import icm42688 from '../../../sensores/icm42688.json';
import rm3100 from '../../../sensores/rm3100.json';
import nfss411 from '../../../sensores/nfss411.json';

/** Dipolo máximo de cada magnetopar [A·m²] (los de CubeSat comerciales, 0,2). */
export const DIPOLO_MAX = 0.2;
/** Órbita por defecto: heliosíncrona de 500 km. */
export const ORBITA_CUBESAT: Elementos = { a: RE + 500e3, e: 0, i: (97.4 * Math.PI) / 180, raan: 0.6, argp: 0, nu: 0 };

export type MedidaCubesat =
  | { tipo: 'imu'; stamp: number; gyro: Float64Array; accel: Float64Array }
  | { tipo: 'mag'; stamp: number; b: V3 }
  | { tipo: 'sol'; stamp: number; s: V3 | null }
  /** Sol grueso: de las corrientes de las células de las seis caras (ley del coseno); todo el cielo, ~5°. */
  | { tipo: 'sol_grueso'; stamp: number; s: V3 | null };

const quatAMat = (q: ArrayLike<number>) => {
  const [w, x, y, z] = [q[0], q[1], q[2], q[3]];
  return [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y), 2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x), 2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)];
};

export class LabCubesat {
  /** Dipolo ordenado a los magnetopares, en el cuerpo [A·m²] (se satura a ±0,2 por eje). */
  magnetopar: V3 = [0, 0, 0];
  /** Par ordenado a las ruedas [N·m] (sobre las ruedas; el cuerpo recibe el contrario). */
  ruedas: V3 = [0, 0, 0];
  private readonly id: number;
  private readonly imu: Imu;
  private readonly mg: Magnetometro;
  private readonly ss: SensorSolar;
  private bEci: V3 = [0, 0, 0];
  private rSol: V3 = [1, 0, 0];
  private r: V3 = [0, 0, 0];
  private siguienteCampo = 0;
  private siguienteGrueso = 0;
  private readonly rngGrueso: Rng;

  constructor(
    private readonly sim: Sim,
    rng: Rng,
    private readonly elementos: Elementos = ORBITA_CUBESAT,
    /** Instante de la órbita (desde la época de Dársena) en t = 0 de la simulación [s]. */
    private readonly t0 = 0,
  ) {
    this.id = sim.bodies.get('cubesat')!;
    this.imu = new Imu({ gyro: 'cubesat_giro', accel: 'cubesat_acel', ...imuDesdeParametros((icm42688 as unknown as FichaSensor).parametros), rate: 50 }, rng.fork('imu'));
    this.mg = new Magnetometro(magnetometroDesdeParametros((rm3100 as unknown as FichaSensor).parametros), rng.fork('mag'));
    this.ss = new SensorSolar(sensorSolarDesdeParametros((nfss411 as unknown as FichaSensor).parametros), rng.fork('sol'));
    this.rngGrueso = rng.fork('sol_grueso');
    this.actualizarEntorno();
  }

  /** Posición en la órbita, campo magnético y Sol (cada 0,1 s: cambian despacio). */
  private actualizarEntorno() {
    const t = this.t0 + this.sim.time;
    this.r = elementosAEstado(propagarKepler(this.elementos, t)).r;
    this.bEci = campoMagnetico(this.r, t);
    this.rSol = posicionSol(t);
  }

  /** Actitud del cuerpo (cuerpo → inercial) como matriz 3×3 por filas. */
  get R(): number[] {
    return quatAMat(this.sim.bodyPose('cubesat').q);
  }
  /** Velocidad angular verdadera en el cuerpo [rad/s] (la del giróscopo sin error). */
  get omega(): V3 {
    const g = this.sim.sensor('cubesat_giro');
    return [g[0], g[1], g[2]];
  }
  /** Campo y dirección del Sol verdaderos, en el cuerpo. */
  get campoCuerpo(): V3 {
    return mtv(this.R, this.bEci);
  }
  get solCuerpo(): V3 {
    return mtv(this.R, unit([this.rSol[0] - this.r[0], this.rSol[1] - this.r[1], this.rSol[2] - this.r[2]]));
  }
  get iluminacion(): number {
    return iluminacion(this.r, this.rSol);
  }
  /**
   * Referencias a bordo en ECI: dirección del Sol (efemérides) y campo magnético (IGRF en la posición de la
   * órbita, que daría el GPS). El software de vuelo las compara con lo medido para saber su actitud (TRIAD).
   */
  get referencias(): { sol: V3; campo: V3 } {
    return { sol: unit([this.rSol[0] - this.r[0], this.rSol[1] - this.r[1], this.rSol[2] - this.r[2]]), campo: this.bEci };
  }
  get periodo(): number {
    return 2 * Math.PI * Math.sqrt(this.elementos.a ** 3 / 3.986004418e14);
  }

  /** Antes de cada paso: par de los magnetopares (m × B) sobre el cuerpo y par de las ruedas. */
  aplicar() {
    if (this.sim.time + 1e-9 >= this.siguienteCampo) {
      this.siguienteCampo = this.sim.time + 0.1;
      this.actualizarEntorno();
    }
    const m = this.magnetopar.map((x) => Math.max(-DIPOLO_MAX, Math.min(DIPOLO_MAX, x))) as V3;
    const tau = mv(this.R, cross(m, this.campoCuerpo));
    const x = this.sim.data.xfrc_applied as Float64Array;
    x.set([0, 0, 0, tau[0], tau[1], tau[2]], 6 * this.id);
    this.sim.setCtrl('rueda_x', this.ruedas[0]);
    this.sim.setCtrl('rueda_y', this.ruedas[1]);
    this.sim.setCtrl('rueda_z', this.ruedas[2]);
  }

  /** Después de cada paso: las medidas que tocan. */
  medir(): MedidaCubesat[] {
    const t = this.sim.time;
    const out: MedidaCubesat[] = [];
    const im = this.imu.poll(this.sim);
    if (im) out.push({ tipo: 'imu', stamp: im.stamp, gyro: im.value.gyro, accel: im.value.accel });
    const b = this.mg.medir(t, this.campoCuerpo);
    if (b) out.push({ tipo: 'mag', stamp: t, b });
    const s = this.ss.medir(t, this.solCuerpo, this.iluminacion);
    if (s !== undefined) out.push({ tipo: 'sol', stamp: t, s });
    // sol grueso a 10 Hz: corriente de cada cara ∝ max(0, cos), con un 2 % de ruido del fondo de escala
    if (t + 1e-9 >= this.siguienteGrueso) {
      this.siguienteGrueso = t + 0.1;
      const sc = this.solCuerpo;
      const luz = this.iluminacion;
      const i = [0, 1, 2].map((k) => luz * (Math.max(0, sc[k]) - Math.max(0, -sc[k])) + 0.02 * (this.rngGrueso.gauss() - this.rngGrueso.gauss()));
      out.push({ tipo: 'sol_grueso', stamp: t, s: luz > 0.2 ? unit(i) : null });
    }
    return out;
  }
}

export const normaGrados = (w: ArrayLike<number>) => (norma(w) * 180) / Math.PI;
