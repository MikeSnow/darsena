// Estimador de estado del Crazyflie (hito 17, pendiente del 13), como el del firmware con el posicionamiento
// Lighthouse: el autopiloto ya no lee el estado verdadero de MuJoCo, sino lo que estima a bordo con
//   - la IMU (500 Hz, con el ruido de una MEMS como su BMI088): el giróscopo, menos su sesgo estimado, integra la actitud; el acelerómetro, llevado al
//     mundo y sin la gravedad, propaga la velocidad y la posición;
//   - el Lighthouse (100 Hz): posición con σ = 5 mm y guiñada con σ = 1°, que corrigen posición y velocidad (un
//     Kalman por eje sobre [p, v]) y la guiñada.
// La inclinación de un multirrotor no sale del acelerómetro solo (mide el empuje, que va por el eje z del cuerpo
// aunque esté inclinado): se corrige comparando la fuerza específica medida con la que tocaría con la aceleración
// estimada (la derivada de la velocidad ya corregida por el Lighthouse) más la gravedad, y la integral de ese error
// estima el sesgo del giróscopo (como un filtro de Mahony con la aceleración conocida).
// Determinista: el ruido sale de Rng.
import type { Sim } from './sim';
import { Imu, MEMS_IMU } from './sensors';
import type { Rng } from './rng';

const G = 9.81;

export interface EstadoEstimado {
  p: number[];
  v: number[];
  /** Cuaternión w, x, y, z (cuerpo → mundo). */
  q: number[];
  /** Velocidad angular en el cuerpo [rad/s] (giróscopo menos sesgo estimado). */
  w: number[];
}

const rot = (q: number[], v: number[]) => {
  const [w, x, y, z] = q;
  return [
    (1 - 2 * (y * y + z * z)) * v[0] + 2 * (x * y - w * z) * v[1] + 2 * (x * z + w * y) * v[2],
    2 * (x * y + w * z) * v[0] + (1 - 2 * (x * x + z * z)) * v[1] + 2 * (y * z - w * x) * v[2],
    2 * (x * z - w * y) * v[0] + 2 * (y * z + w * x) * v[1] + (1 - 2 * (x * x + y * y)) * v[2],
  ];
};
const rotT = (q: number[], v: number[]) => rot([q[0], -q[1], -q[2], -q[3]], v);
const mulQ = (a: number[], b: number[]) => [
  a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
  a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
  a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
  a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0],
];
const norm = (q: number[]) => {
  const n = Math.hypot(...q);
  return q.map((x) => x / n);
};
const guinada = (q: number[]) => Math.atan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] * q[2] + q[3] * q[3]));
const envolver = (a: number) => Math.atan2(Math.sin(a), Math.cos(a));

export class EstimadorCrazyflie {
  /** Ruido del posicionamiento externo: posición [m] y guiñada [rad], y su tasa [Hz]. */
  sigmaPos = 0.005;
  sigmaYaw = (1 * Math.PI) / 180;
  hzPos = 100;
  /** Ruido de proceso: aceleración no modelada [m/s²] (errores de inclinación, vibraciones). */
  sigmaAcel = 0.6;
  /** Ganancias de la corrección de inclinación (proporcional [1/s] e integral del sesgo [1/s²]) y de la guiñada. */
  kInclinacion = 1.5;
  kSesgo = 0.3;
  kYaw = 0.15;
  /** Ganancia del sesgo del giróscopo en z con el error de guiñada del Lighthouse [1/s por corrección]. */
  kSesgoYaw = 0.01;

  readonly imu: Imu;
  private readonly rng: Rng;
  private q = [1, 0, 0, 0];
  private p = [0, 0, 0];
  private v = [0, 0, 0];
  private sesgo = [0, 0, 0];
  private wCorr = [0, 0, 0];
  private P: number[][] = [0, 1, 2].map(() => [1e-4, 0, 0, 1e-2]);
  private aEst = [0, 0, 0];
  private vAnterior = [0, 0, 0];
  private tAnterior: number | null = null;
  private siguientePos = 0;
  private w = [0, 0, 0];
  private iniciado = false;

  constructor(
    private readonly sim: Sim,
    private readonly cuerpo: string,
    rng: Rng,
  ) {
    // la IMU del ejemplar: sus sensores llevan el mismo prefijo que el cuerpo («b_cf2» → «b_body_gyro»)
    const p = cuerpo.slice(0, -'cf2'.length);
    this.imu = new Imu({ gyro: `${p}body_gyro`, accel: `${p}body_linacc`, rate: 500, ...MEMS_IMU }, rng.fork('imu'));
    this.rng = rng.fork('lighthouse');
  }

  get estado(): EstadoEstimado {
    return { p: [...this.p], v: [...this.v], q: [...this.q], w: [...this.w] };
  }
  /** Sesgo del giróscopo estimado [rad/s]. */
  get sesgoGiro() {
    return [...this.sesgo];
  }

  /** Tras cada paso de física: muestra de la IMU (predicción) y, cuando toca, del Lighthouse (corrección). */
  paso() {
    const s = this.sim;
    if (!this.iniciado) {
      // arranque: el Lighthouse da la primera pose (en el suelo, quieto)
      const b = s.bodyPose(this.cuerpo);
      this.p = [...b.p];
      this.q = norm([...b.q]);
      this.iniciado = true;
    }
    const m = this.imu.poll(s);
    if (m) this.predecir(m.stamp, m.value.gyro, m.value.accel);
    if (s.time + 1e-9 >= this.siguientePos) {
      this.siguientePos += 1 / this.hzPos;
      const b = s.bodyPose(this.cuerpo);
      this.corregir(
        b.p.map((x) => x + this.sigmaPos * this.rng.gauss()),
        guinada(b.q) + this.sigmaYaw * this.rng.gauss(),
      );
    }
  }

  private predecir(t: number, giro: ArrayLike<number>, acel: ArrayLike<number>) {
    const dt = this.tAnterior === null ? 0 : t - this.tAnterior;
    this.tAnterior = t;
    if (dt <= 0) return;
    // aceleración estimada: derivada de la velocidad ya corregida, filtrada (τ = 0,1 s)
    const a = Math.min(1, dt / 0.1);
    for (let i = 0; i < 3; i++) {
      this.aEst[i] += a * ((this.v[i] - this.vAnterior[i]) / dt - this.aEst[i]);
      this.vAnterior[i] = this.v[i];
    }
    // inclinación: la fuerza específica medida frente a la esperada (aceleración estimada + g), en el cuerpo
    const f = [acel[0], acel[1], acel[2]];
    const nf = Math.hypot(...f);
    if (nf > 2) {
      const esperada = rotT(this.q, [this.aEst[0], this.aEst[1], this.aEst[2] + G]);
      const ne = Math.hypot(...esperada);
      const fm = f.map((x) => x / nf);
      const fe = esperada.map((x) => x / ne);
      const e = [fm[1] * fe[2] - fm[2] * fe[1], fm[2] * fe[0] - fm[0] * fe[2], fm[0] * fe[1] - fm[1] * fe[0]];
      for (let i = 0; i < 2; i++) {
        // solo alabeo y cabeceo (la guiñada la corrige el Lighthouse)
        this.wCorr[i] = this.kInclinacion * e[i];
        this.sesgo[i] -= this.kSesgo * e[i] * dt;
      }
    }
    // actitud
    this.w = [0, 1, 2].map((i) => giro[i] - this.sesgo[i]);
    const om = [0, 1, 2].map((i) => this.w[i] + this.wCorr[i]);
    const ang = Math.hypot(...om) * dt;
    if (ang > 0) {
      const k = Math.sin(ang / 2) / (Math.hypot(...om) || 1);
      this.q = norm(mulQ(this.q, [Math.cos(ang / 2), om[0] * k, om[1] * k, om[2] * k]));
    }
    // posición y velocidad
    const aw = rot(this.q, f);
    aw[2] -= G;
    const qa = this.sigmaAcel ** 2;
    for (let i = 0; i < 3; i++) {
      this.p[i] += this.v[i] * dt + 0.5 * aw[i] * dt * dt;
      this.v[i] += aw[i] * dt;
      // P = F P Fᵀ + Q (F = [[1, dt], [0, 1]], Q de aceleración blanca)
      const [pp, pv, vp, vv] = this.P[i];
      const npp = pp + dt * (pv + vp) + dt * dt * vv + (qa * dt ** 4) / 4;
      const npv = pv + dt * vv + (qa * dt ** 3) / 2;
      const nvv = vv + qa * dt * dt;
      this.P[i] = [npp, npv, npv, nvv];
    }
  }

  private corregir(pos: number[], yaw: number) {
    const r = this.sigmaPos ** 2;
    for (let i = 0; i < 3; i++) {
      const [pp, pv, , vv] = this.P[i];
      const S = pp + r;
      const k0 = pp / S;
      const k1 = pv / S;
      const inn = pos[i] - this.p[i];
      this.p[i] += k0 * inn;
      this.v[i] += k1 * inn;
      this.P[i] = [(1 - k0) * pp, (1 - k0) * pv, (1 - k0) * pv, vv - k1 * pv];
    }
    // guiñada: un giro pequeño alrededor de z del mundo hacia la medida, y su integral estima el sesgo en z
    const ey = envolver(yaw - guinada(this.q));
    const e = this.kYaw * ey;
    this.q = norm(mulQ([Math.cos(e / 2), 0, 0, Math.sin(e / 2)], this.q));
    this.sesgo[2] -= this.kSesgoYaw * ey;
  }
}
