// Vehículos: cómo se convierte un mando de velocidad (el /cmd_vel de ROS: v, ω o, en el dron, vx, vy, vz, ψ̇)
// en mandos de actuadores, y qué odometría ve cada uno. Todo usa el tiempo de simulación: es determinista.
import { Sim } from './sim';
import { Rng } from './rng';
import { ACKERMANN, QUAD } from './scenes';
import { MarchaGo2 } from './cuadrupedo';

export interface Command {
  /** Velocidad lineal en el marco del vehículo (x adelante, y izquierda, z arriba) [m/s]. */
  v: [number, number, number];
  /** Velocidad de giro alrededor de z [rad/s]. */
  w: number;
}
export const STOP: Command = { v: [0, 0, 0], w: 0 };

export interface Odom {
  x: number;
  y: number;
  z: number;
  /** Orientación (cuaternión x, y, z, w). */
  q: [number, number, number, number];
  v: [number, number, number];
  w: [number, number, number];
}

export interface Vehicle {
  readonly kind: string;
  /** Aplica el mando (se llama antes de cada paso de física). */
  apply(sim: Sim, cmd: Command): void;
  /** Odometría a `rate` Hz (null si este paso no toca). */
  odometry(sim: Sim): Odom | null;
  /** Estado de la odometría integrada (para traspasarlo en una recarga en caliente, hito 14). */
  estadoOdometria?(): { x: number; y: number; th: number };
  fijarOdometria?(e: { x: number; y: number; th: number }): void;
}

const yawQuat = (th: number): [number, number, number, number] => [0, 0, Math.sin(th / 2), Math.cos(th / 2)];
const clamp = (x: number, a: number) => Math.max(-a, Math.min(a, x));

/** Odometría de ruedas integrada (punto medio), con error de escala y deslizamiento aleatorio. */
abstract class WheelOdom {
  protected x = 0;
  protected y = 0;
  protected th = 0;
  private next = 0;
  constructor(
    protected readonly rng: Rng,
    private readonly rate = 50,
    protected readonly slip = 0.02,
  ) {}
  protected abstract rates(sim: Sim): { v: number; w: number };
  estadoOdometria() {
    return { x: this.x, y: this.y, th: this.th };
  }
  fijarOdometria(e: { x: number; y: number; th: number }) {
    [this.x, this.y, this.th] = [e.x, e.y, e.th];
  }
  odometry(sim: Sim): Odom | null {
    if (sim.time + 1e-12 < this.next) return null;
    this.next += 1 / this.rate;
    const dt = 1 / this.rate;
    const { v, w } = this.rates(sim);
    this.x += v * Math.cos(this.th + (w * dt) / 2) * dt;
    this.y += v * Math.sin(this.th + (w * dt) / 2) * dt;
    this.th += w * dt;
    return { x: this.x, y: this.y, z: 0, q: yawQuat(this.th), v: [v, 0, 0], w: [0, 0, w] };
  }
}

// ---------------------------------------------------------------- diferencial
export class DiffDrive extends WheelOdom implements Vehicle {
  readonly kind = 'diferencial';
  static readonly R = 0.05;
  static readonly TRACK = 0.28;
  apply(sim: Sim, c: Command) {
    sim.setCtrl('motor_izq', (c.v[0] - (c.w * DiffDrive.TRACK) / 2) / DiffDrive.R);
    sim.setCtrl('motor_der', (c.v[0] + (c.w * DiffDrive.TRACK) / 2) / DiffDrive.R);
  }
  protected rates(sim: Sim) {
    const n = () => 1 + this.slip * this.rng.gauss();
    const vl = sim.sensor('vel_izq')[0] * DiffDrive.R * 1.01 * n();
    const vr = sim.sensor('vel_der')[0] * DiffDrive.R * 0.99 * n();
    return { v: (vl + vr) / 2, w: (vr - vl) / DiffDrive.TRACK };
  }
}

// ---------------------------------------------------------------- Ackermann
/** Ángulos de las dos ruedas delanteras para un radio de giro R (geometría de Ackermann; R > 0 = izquierda). */
export function ackermannAngles(R: number) {
  const { wheelbase: L, track: T } = ACKERMANN;
  if (!Number.isFinite(R)) return { left: 0, right: 0 };
  return { left: Math.atan(L / (R - T / 2)), right: Math.atan(L / (R + T / 2)) };
}

export class Ackermann extends WheelOdom implements Vehicle {
  readonly kind = 'ackermann';
  apply(sim: Sim, c: Command) {
    const { wheelbase: L, track: T, radius: r, maxSteer } = ACKERMANN;
    const v = c.v[0];
    // ángulo de la "bicicleta" equivalente; a velocidad casi nula se usa una velocidad mínima para no saturar
    const delta = clamp(Math.atan2(L * c.w, Math.max(Math.abs(v), 0.1)) * Math.sign(v || 1), maxSteer);
    const R = Math.abs(delta) < 1e-4 ? Infinity : L / Math.tan(delta);
    const a = ackermannAngles(R);
    sim.setCtrl('direccion_i', a.left);
    sim.setCtrl('direccion_d', a.right);
    // diferencial trasero: cada rueda a la velocidad de su arco
    const k = Number.isFinite(R) ? 1 / R : 0;
    sim.setCtrl('motor_ti', (v * (1 - (k * T) / 2)) / r);
    sim.setCtrl('motor_td', (v * (1 + (k * T) / 2)) / r);
  }
  protected rates(sim: Sim) {
    const { wheelbase: L, radius: r } = ACKERMANN;
    const v = ((sim.sensor('vel_ti')[0] + sim.sensor('vel_td')[0]) / 2) * r * (1 + this.slip * this.rng.gauss());
    // ángulo equivalente de bicicleta a partir de las dos manguetas
    const cot = (1 / Math.tan(sim.sensor('ang_di')[0] || 1e-9) + 1 / Math.tan(sim.sensor('ang_dd')[0] || 1e-9)) / 2;
    const delta = Math.atan(1 / cot);
    return { v, w: (v * Math.tan(delta)) / L };
  }
}

// ---------------------------------------------------------------- cuadricóptero
/**
 * Controlador en cascada de un cuadricóptero (como el modo «offboard de velocidad» de PX4):
 * velocidad → aceleración deseada → empuje y actitud → par → reparto a los 4 motores.
 * Usa el estado verdadero de MuJoCo (como si el autopiloto tuviera un estimador perfecto); la odometría que
 * se publica en ROS sí lleva ruido.
 */
export class Quadrotor implements Vehicle {
  readonly kind = 'dron';
  private yawDes = 0;
  private integ = [0, 0, 0];
  private next = 0;
  private mix: number[][];
  private readonly mass: number;
  gains = { kv: 2.5, ki: 1.2, kvz: 4, kiz: 2, kp: 9, kyaw: 4 };

  constructor(
    sim: Sim,
    private readonly rng: Rng,
    private readonly rate = 50,
  ) {
    // masa total (todos los cuerpos salvo el mundo)
    const bm = sim.model.body_mass as Float64Array;
    this.mass = Array.from(bm).reduce((a, b) => a + b, 0);
    // matriz de mezcla: [T, τx, τy, τz] = A · [F1..F4]  →  F = A⁻¹ · [T, τx, τy, τz]
    const d = QUAD.arm / Math.SQRT2;
    const pos: [number, number, number][] = [
      [d, -d, 1],
      [-d, d, 1],
      [d, d, -1],
      [-d, -d, -1],
    ];
    const A = [pos.map(() => 1), pos.map((p) => p[1]), pos.map((p) => -p[0]), pos.map((p) => p[2] * QUAD.km)];
    this.mix = invert4(A);
  }

  get totalMass() {
    return this.mass;
  }

  apply(sim: Sim, c: Command) {
    const g = 9.81;
    const q = sim.sensor('actitud'); // w, x, y, z
    const [w, x, y, z] = q;
    const yaw = Math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z));
    const roll = Math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y));
    const pitch = Math.asin(Math.max(-1, Math.min(1, 2 * (w * y - z * x))));
    const vBody = sim.sensor('velocidad'); // velocidad lineal en el marco del cuerpo
    const omega = sim.sensor('giro');
    // velocidad en el marco "de rumbo" (yaw solo): aproximación de ángulos pequeños para roll/pitch
    const vh = [vBody[0] * Math.cos(pitch) + vBody[2] * Math.sin(pitch), vBody[1] * Math.cos(roll) - vBody[2] * Math.sin(roll)];
    const vz = -Math.sin(pitch) * vBody[0] + Math.cos(pitch) * (Math.sin(roll) * vBody[1] + Math.cos(roll) * vBody[2]);
    // lazo de velocidad → aceleraciones deseadas (marco de rumbo)
    const k = this.gains;
    // PI de velocidad: el integral compensa la resistencia del aire y los errores de empuje
    const e = [c.v[0] - vh[0], c.v[1] - vh[1], c.v[2] - vz];
    for (let i = 0; i < 3; i++) this.integ[i] = clamp(this.integ[i] + e[i] * sim.dt, 2);
    const ax = k.kv * e[0] + k.ki * this.integ[0];
    const ay = k.kv * e[1] + k.ki * this.integ[1];
    const az = k.kvz * e[2] + k.kiz * this.integ[2];
    const thrust = Math.max(0, (this.mass * (g + az)) / Math.max(0.5, Math.cos(roll) * Math.cos(pitch)));
    const pitchDes = clamp(Math.atan2(ax, g + az), 0.5);
    const rollDes = clamp(Math.atan2(-ay, g + az), 0.5);
    this.yawDes += c.w * sim.dt;
    let eyaw = this.yawDes - yaw;
    eyaw = Math.atan2(Math.sin(eyaw), Math.cos(eyaw));
    // lazo de actitud (PD) → pares (inercias pequeñas: ganancias en N·m/rad)
    const I = 0.008;
    const tx = I * (k.kp * k.kp * (rollDes - roll) - 2 * k.kp * 0.8 * omega[0]) ;
    const ty = I * (k.kp * k.kp * (pitchDes - pitch) - 2 * k.kp * 0.8 * omega[1]);
    const Iz = 0.006;
    const tz = Iz * (k.kyaw * k.kyaw * eyaw + 2 * 0.9 * k.kyaw * (c.w - omega[2])); // PD crítico en guiñada
    const u = [thrust, tx, ty, tz];
    const max = QUAD.maxThrust;
    ['m1', 'm2', 'm3', 'm4'].forEach((m, i) => {
      const f = this.mix[i][0] * u[0] + this.mix[i][1] * u[1] + this.mix[i][2] * u[2] + this.mix[i][3] * u[3];
      sim.setCtrl(m, Math.max(0, Math.min(max, f)));
    });
  }

  odometry(sim: Sim): Odom | null {
    if (sim.time + 1e-12 < this.next) return null;
    this.next += 1 / this.rate;
    // odometría tipo VIO: la verdad con un ruido pequeño
    const p = sim.bodyPose('robot');
    const n = (s: number) => s * this.rng.gauss();
    const [w, x, y, z] = p.q;
    const vb = sim.sensor('velocidad');
    const om = sim.sensor('giro');
    return { x: p.p[0] + n(0.01), y: p.p[1] + n(0.01), z: p.p[2] + n(0.01), q: [x, y, z, w], v: [vb[0] + n(0.02), vb[1] + n(0.02), vb[2] + n(0.02)], w: [om[0], om[1], om[2]] };
  }
}

/** Inversa de una matriz 4×4 (Gauss-Jordan). */
function invert4(A: number[][]): number[][] {
  const n = 4;
  const M = A.map((r, i) => [...r, ...Array.from({ length: n }, (_, j) => (i === j ? 1 : 0))]);
  for (let c = 0; c < n; c++) {
    let p = c;
    for (let r = c + 1; r < n; r++) if (Math.abs(M[r][c]) > Math.abs(M[p][c])) p = r;
    [M[c], M[p]] = [M[p], M[c]];
    const d = M[c][c];
    for (let j = 0; j < 2 * n; j++) M[c][j] /= d;
    for (let r = 0; r < n; r++) if (r !== c) {
      const f = M[r][c];
      for (let j = 0; j < 2 * n; j++) M[r][j] -= f * M[c][j];
    }
  }
  return M.map((r) => r.slice(n));
}

/**
 * Diferencial de un modelo de la biblioteca (Ficha.movil.diferencial, p. ej. el TurtleBot3): ruedas con actuadores
 * de velocidad y odometría de sus encoders, como el driver real (turtlebot3_node: /cmd_vel → ruedas, /odom).
 */
export class DiffDriveFicha extends WheelOdom implements Vehicle {
  readonly kind = 'diferencial';
  constructor(
    rng: Rng,
    private readonly d: { izquierda: string; derecha: string; radio: number; via: number },
  ) {
    super(rng, 30, 0.01);
  }
  apply(sim: Sim, c: Command) {
    sim.setCtrl(this.d.izquierda, (c.v[0] - (c.w * this.d.via) / 2) / this.d.radio);
    sim.setCtrl(this.d.derecha, (c.v[0] + (c.w * this.d.via) / 2) / this.d.radio);
  }
  protected rates(sim: Sim) {
    const n = () => 1 + this.slip * this.rng.gauss();
    const vl = sim.joint(this.d.izquierda).v * this.d.radio * n();
    const vr = sim.joint(this.d.derecha).v * this.d.radio * n();
    return { v: (vl + vr) / 2, w: (vr - vl) / this.d.via };
  }
}

export function vehicleFor(sim: Sim, rng: Rng, diferencial?: { izquierda: string; derecha: string; radio: number; via: number }): Vehicle | null {
  if (diferencial) return new DiffDriveFicha(rng, diferencial);
  if (sim.actuators.has('motor_izq')) return new DiffDrive(rng);
  if (sim.actuators.has('direccion_i')) return new Ackermann(rng);
  if (sim.actuators.has('m1')) return new Quadrotor(sim, rng);
  if (sim.actuators.has('FL_hip') && sim.actuators.has('RR_calf')) return new MarchaGo2(sim);
  return null;
}
