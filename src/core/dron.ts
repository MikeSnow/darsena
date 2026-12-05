// Autopiloto del Crazyflie (hito 13), como el de su firmware: el ordenador de a bordo (o ROS, con crazyswarm2)
// le da una consigna de posición y guiñada, y él cierra los lazos:
//   posición (PID): a = Kp·(p* − p) + Kd·(v* − v) + Ki·∫e + g;  empuje = m·(a · ẑ_cuerpo)
//   actitud (control geométrico en SO(3), Lee 2010): e_R = ½·vee(R*ᵀR − RᵀR*), τ = −K_R·e_R − K_ω·ω
// El estado sale del estimador de a bordo (estimador.ts: IMU y Lighthouse, como el firmware); sin él, de MuJoCo.
import type { Sim } from './sim';
import type { EstimadorCrazyflie } from './estimador';

const G = 9.81;
const MASA = 0.027;
const INERCIA = [2.3951e-5, 2.3951e-5, 3.2347e-5];
/** Momento por unidad de mando de los actuadores de Menagerie (gear de −1e-5). */
const MOMENTO = -1e-5;
const EMPUJE_MAX = 0.35;

const matQ = (q: ArrayLike<number>) => {
  const [w, x, y, z] = [q[0], q[1], q[2], q[3]];
  return [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y), 2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x), 2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)];
};

export class AutopilotoCrazyflie {
  /** Consigna: posición [m] y guiñada [rad] en el mundo. */
  objetivo: { p: number[]; yaw: number; v?: number[]; a?: number[] } = { p: [0, 0, 0.1], yaw: 0 };
  private integral = [0, 0, 0];
  private readonly qadr: number;
  private readonly dadr: number;
  // ganancias: llega a 5 cm de un punto a 1 m en ~0,9 s y se queda a 1–4 cm
  kp = [7, 7, 9];
  kd = [4.5, 4.5, 5.5];
  ki = [4, 4, 4];
  kR = [1.2e-2, 1.2e-2, 4e-3];
  kw = [1.2e-3, 1.2e-3, 8e-4];

  constructor(
    private readonly sim: Sim,
    /** Prefijo del ejemplar (varios drones en la escena: «b_cf2», «b_body_thrust»…). */
    readonly prefijo = '',
  ) {
    const m = sim.model as unknown as { body_jntadr: Int32Array; jnt_qposadr: Int32Array; jnt_dofadr: Int32Array };
    const b = sim.bodies.get(`${prefijo}cf2`)!;
    const j = m.body_jntadr[b];
    this.qadr = m.jnt_qposadr[j];
    this.dadr = m.jnt_dofadr[j];
    const p = sim.qpos.subarray(this.qadr, this.qadr + 3);
    this.objetivo = { p: [p[0], p[1], p[2]], yaw: 0 };
  }

  /** Estimador de a bordo (hito 17); null: el autopiloto usa el estado verdadero. */
  estimador: EstimadorCrazyflie | null = null;

  /** Estado verdadero (MuJoCo). */
  get verdad() {
    return {
      p: Array.from(this.sim.qpos.subarray(this.qadr, this.qadr + 3)),
      v: Array.from(this.sim.qvel.subarray(this.dadr, this.dadr + 3)),
      w: Array.from(this.sim.qvel.subarray(this.dadr + 3, this.dadr + 6)),
      q: Array.from(this.sim.qpos.subarray(this.qadr + 3, this.qadr + 7)),
    };
  }
  /** Estado con el que vuela: el estimado, o el verdadero si no hay estimador. */
  get posicion(): number[] {
    return this.estimador ? this.estimador.estado.p : this.verdad.p;
  }
  get velocidad(): number[] {
    return this.estimador ? this.estimador.estado.v : this.verdad.v;
  }
  /** Velocidad angular en el cuerpo [rad/s]. */
  get omega(): number[] {
    return this.estimador ? this.estimador.estado.w : this.verdad.w;
  }
  get cuaternion(): number[] {
    return this.estimador ? this.estimador.estado.q : this.verdad.q;
  }

  /** Antes de cada paso. */
  aplicar() {
    const s = this.sim;
    const dt = s.dt;
    const p = this.posicion;
    const v = this.velocidad;
    const R = matQ(this.cuaternion);
    // ω en el cuerpo (estimada: el giróscopo menos su sesgo)
    const w = this.omega;
    // lazo de posición: aceleración deseada
    const e = [0, 1, 2].map((i) => this.objetivo.p[i] - p[i]);
    // integral con antisaturación: solo cerca de la consigna (en un desplazamiento largo se acumularía y pasaría
    // de largo) y limitada (±0,15 m·s → ±0,6 m/s²: lo justo para el error de empuje en vuelo estacionario)
    for (let i = 0; i < 3; i++) if (Math.abs(e[i]) < 0.25) this.integral[i] = Math.max(-0.15, Math.min(0.15, this.integral[i] + e[i] * dt));
    // con trayectoria (velocidad y aceleración de referencia, como el seguidor de trayectorias del firmware): sigue un
    // punto que se mueve sin quedarse atrás; sin ella, v* = 0
    const vr = this.objetivo.v ?? [0, 0, 0];
    const ar = this.objetivo.a ?? [0, 0, 0];
    const a = [0, 1, 2].map((i) => ar[i] + this.kp[i] * e[i] + this.kd[i] * (vr[i] - v[i]) + this.ki[i] * this.integral[i]);
    a[2] += G;
    // inclinación máxima de 30°
    const h = Math.hypot(a[0], a[1]);
    const hmax = Math.tan(Math.PI / 6) * Math.max(a[2], 0.1);
    if (h > hmax) [a[0], a[1]] = [(a[0] * hmax) / h, (a[1] * hmax) / h];
    const zb = [R[2], R[5], R[8]];
    const empuje = Math.max(0, Math.min(EMPUJE_MAX, MASA * (a[0] * zb[0] + a[1] * zb[1] + a[2] * zb[2])));
    // actitud deseada: z hacia la aceleración, x según la guiñada
    const n = Math.hypot(...a);
    const zd = a.map((x) => x / n);
    const xc = [Math.cos(this.objetivo.yaw), Math.sin(this.objetivo.yaw), 0];
    const yd0 = [zd[1] * xc[2] - zd[2] * xc[1], zd[2] * xc[0] - zd[0] * xc[2], zd[0] * xc[1] - zd[1] * xc[0]];
    const ny = Math.hypot(...yd0);
    const yd = yd0.map((x) => x / ny);
    const xd = [yd[1] * zd[2] - yd[2] * zd[1], yd[2] * zd[0] - yd[0] * zd[2], yd[0] * zd[1] - yd[1] * zd[0]];
    const Rd = [xd[0], yd[0], zd[0], xd[1], yd[1], zd[1], xd[2], yd[2], zd[2]];
    // e_R = ½ vee(Rdᵀ R − Rᵀ Rd)
    const M = (A: number[], B: number[]) => [0, 1, 2].flatMap((r) => [0, 1, 2].map((c) => A[r] * B[c] + A[3 + r] * B[3 + c] + A[6 + r] * B[6 + c]));
    const E1 = M(Rd, R);
    const E2 = M(R, Rd);
    const D = E1.map((x, i) => x - E2[i]);
    const eR = [0.5 * D[7], 0.5 * D[2], 0.5 * D[3]];
    const tau = [0, 1, 2].map((i) => -this.kR[i] * eR[i] - this.kw[i] * w[i] + 0 * INERCIA[i]);
    const pre = this.prefijo;
    s.setCtrl(`${pre}body_thrust`, empuje);
    s.setCtrl(`${pre}x_moment`, Math.max(-300, Math.min(300, tau[0] / MOMENTO)));
    s.setCtrl(`${pre}y_moment`, Math.max(-300, Math.min(300, tau[1] / MOMENTO)));
    s.setCtrl(`${pre}z_moment`, Math.max(-300, Math.min(300, tau[2] / MOMENTO)));
  }
}
