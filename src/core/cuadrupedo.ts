// Marcha del Unitree Go2 (hito 13), como su «sport mode»: se le manda una velocidad (/cmd_vel: vx, vy, ωz) y
// camina al trote; sin mando, se queda de pie. Debajo, lo que hace el robot real en bajo nivel (LowCmd de
// unitree_sdk2): un PD por articulación, τ = kp·(q* − q) + kd·(q̇* − q̇), sobre los motores de par del MJCF.
// Las consignas salen de la trayectoria de cada pie (apoyo hacia atrás en línea recta, vuelo con elevación
// senoidal; diagonales en contrafase) y de la cinemática inversa de la pata (muslo y pantorrilla de 0,213 m).
import type { Sim } from './sim';
import type { Command, Odom, Vehicle } from './vehicles';

const PATAS = ['FL', 'FR', 'RL', 'RR'] as const;
const L1 = 0.213;
const L2 = 0.213;
/** Altura de la cadera sobre el suelo de pie [m], periodo del paso [s] y elevación del pie [m]. */
const ALTURA = 0.27;
const PERIODO = 0.4;
const ELEVACION = 0.07;
/** Paso máximo [m] (velocidad máxima ≈ paso / (periodo/2) = 0,6 m/s). */
const PASO_MAX = 0.12;

/** Ángulos de muslo y pantorrilla para el pie en (x adelante, z abajo negativo) respecto a la cadera. */
export function ikPata(x: number, z: number): [number, number] {
  const r2 = Math.min((L1 + L2) ** 2 * 0.999, x * x + z * z);
  const c2 = (r2 - L1 * L1 - L2 * L2) / (2 * L1 * L2);
  const q2 = -Math.acos(Math.max(-1, Math.min(1, c2)));
  const q1 = Math.atan2(-x, -z) - Math.atan2(L2 * Math.sin(q2), L1 + L2 * Math.cos(q2));
  return [q1, q2];
}

export class MarchaGo2 implements Vehicle {
  readonly kind = 'cuadrupedo';
  /** Ganancias del PD articular: más rígidas que las de estar de pie (60) para que la marcha en lazo abierto avance. */
  kp = 150;
  kd = 5;
  private fase = 0;
  private ultimo = 0;
  private siguienteOdom = 0;
  private readonly base: number;

  constructor(sim: Sim) {
    const m = sim.model as unknown as { body_jntadr: Int32Array; jnt_qposadr: Int32Array; jnt_dofadr: Int32Array };
    this.base = m.jnt_qposadr[m.body_jntadr[sim.bodies.get('base')!]];
  }

  apply(sim: Sim, cmd: Command) {
    const dt = sim.time - this.ultimo;
    this.ultimo = sim.time;
    const andando = Math.abs(cmd.v[0]) > 0.02 || Math.abs(cmd.v[1]) > 0.02 || Math.abs(cmd.w) > 0.05;
    if (andando) this.fase = (this.fase + dt / PERIODO) % 1;
    for (const [i, pata] of PATAS.entries()) {
      // trote: FL y RR en fase, FR y RL en contrafase
      const f = (this.fase + (pata === 'FL' || pata === 'RR' ? 0 : 0.5)) % 1;
      // paso de esta pata: avance más el giro (las izquierdas, más largo al girar a la izquierda)
      const izquierda = pata === 'FL' || pata === 'RL';
      const delante = pata[0] === 'F';
      const lx = Math.max(-PASO_MAX, Math.min(PASO_MAX, ((cmd.v[0] + (izquierda ? -1 : 1) * cmd.w * 0.15) * PERIODO) / 2));
      const ly = Math.max(-PASO_MAX, Math.min(PASO_MAX, ((cmd.v[1] + (delante ? 1 : -1) * cmd.w * 0.19) * PERIODO) / 2));
      let x = 0;
      let y = 0;
      let z = -ALTURA;
      if (andando) {
        if (f < 0.5) {
          // apoyo: el pie va de delante a detrás (el cuerpo avanza)
          const s = f / 0.5;
          x = lx * (0.5 - s);
          y = ly * (0.5 - s);
        } else {
          const s = (f - 0.5) / 0.5;
          x = lx * (s - 0.5);
          y = ly * (s - 0.5);
          z += ELEVACION * Math.sin(Math.PI * s);
        }
      }
      const [q1, q2] = ikPata(x, z);
      const qh = Math.atan2(y, -z) * (izquierda ? 1 : 1);
      const objetivo = [qh, q1, q2];
      ['hip', 'thigh', 'calf'].forEach((parte, k) => {
        const j = sim.joint(`${pata}_${parte}_joint`);
        sim.setCtrl(`${pata}_${parte}`, this.kp * (objetivo[k] - j.q) - this.kd * j.v);
      });
      void i;
    }
  }

  odometry(sim: Sim): Odom | null {
    if (sim.time + 1e-12 < this.siguienteOdom) return null;
    this.siguienteOdom = sim.time + 0.02;
    const q = sim.qpos.subarray(this.base, this.base + 7);
    const v = sim.qvel.subarray(this.base, this.base + 6);
    return { x: q[0], y: q[1], z: q[2], q: [q[4], q[5], q[6], q[3]], v: [v[0], v[1], v[2]], w: [v[3], v[4], v[5]] };
  }
}
