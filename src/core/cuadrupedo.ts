// Marcha del Unitree Go2 (hito 13), como su «sport mode»: se le manda una velocidad (/cmd_vel: vx, vy, ωz) y
// camina al trote; sin mando, se queda de pie. Debajo, lo que hace el robot real en bajo nivel (LowCmd de
// unitree_sdk2): un PD por articulación, τ = kp·(q* − q) + kd·(q̇* − q̇), sobre los motores de par del MJCF.
// Las consignas salen de la trayectoria de cada pie (apoyo hacia atrás en línea recta, vuelo con elevación
// senoidal; diagonales en contrafase) y de la cinemática inversa de la pata (muslo y pantorrilla de 0,213 m).
// Lazo cerrado (hito 17): la marcha en lazo abierto se quedaba a la mitad de lo pedido (los pies resbalan y el
// cuerpo cabecea), así que la velocidad que se pide al patrón de pasos se corrige con la medida del cuerpo
// (vx, vy en su marco de rumbo y ωz, filtradas con un periodo de paso) con un PI, como el estimador y el control de
// velocidad del «sport mode» real.
// Política entrenada (hito 17): una red (PPO) añade a las consignas de las 12 articulaciones una corrección de hasta
// ±0,2 rad a 50 Hz, a partir de lo que mediría el robot (gravedad en el cuerpo, velocidades, articulaciones, fase de
// la marcha, mando y su última acción). Se entrenó con la física de Dársena (src/gym/go2.ts, ejemplos/rl/go2/).
import type { Sim } from './sim';
import type { Politica } from './politica';
import type { Command, Odom, Vehicle } from './vehicles';

const PATAS = ['FL', 'FR', 'RL', 'RR'] as const;
const L1 = 0.213;
/** Desplazamiento lateral del muslo respecto al eje de la cadera [m] (+ a la izquierda). */
const D_CADERA = 0.0955;
const L2 = 0.213;
/** Altura de la cadera sobre el suelo de pie [m], periodo del paso [s] y elevación del pie [m]. */
const ALTURA = 0.27;
const PERIODO = 0.4;
const ELEVACION = 0.07;
/** Paso máximo [m] (velocidad del patrón ≈ paso / (periodo/2) = 0,8 m/s; con el resbalamiento, unos 0,5 m/s reales). */
const PASO_MAX = 0.16;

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
  private readonly dofBase: number;
  /** Ganancias del PI de velocidad (sobre vx, vy, ωz) y constante de tiempo del filtro de la medida [s]. */
  kpVel = [0.6, 0.8, 0.6];
  kiVel = [1.5, 2.5, 1.5];
  tauVel = PERIODO;
  /** Fracción del alabeo del cuerpo que se compensa en la cadera (1: pies referidos al suelo). */
  compensar = 1;
  private medida = [0, 0, 0];
  private integral = [0, 0, 0];
  /** Corrección de las consignas (FL, FR, RL, RR × cadera, muslo, pantorrilla) [rad]: la de la política o la de fuera. */
  readonly residuo = new Float64Array(12);
  /** Política entrenada (corrige las consignas cada 20 ms); null: solo la marcha en lazo cerrado. */
  politica: Politica | null = null;
  /** Acción anterior de la política (en −1…1; también va en la observación). */
  readonly accionAnterior = new Float64Array(12);
  private siguientePolitica = 0;
  /** Consignas de la última llamada (para la observación: las posiciones se dan respecto a ellas). */
  private readonly consigna = new Float64Array(12);

  constructor(sim: Sim) {
    const m = sim.model as unknown as { body_jntadr: Int32Array; jnt_qposadr: Int32Array; jnt_dofadr: Int32Array };
    this.base = m.jnt_qposadr[m.body_jntadr[sim.bodies.get('base')!]];
    this.dofBase = m.jnt_dofadr[m.body_jntadr[sim.bodies.get('base')!]];
  }

  /**
   * Observación de la política (50 valores): gravedad en el cuerpo (3), velocidad angular (3) y lineal (3) en el
   * cuerpo, posición de las articulaciones respecto a la consigna de la marcha (12), sus velocidades ×0,05 (12),
   * seno y coseno de la fase (2), mando (3) y la acción anterior (12).
   */
  observacion(sim: Sim, cmd: Command): number[] {
    const q = sim.qpos.subarray(this.base + 3, this.base + 7);
    const [w, x, y, z] = [q[0], q[1], q[2], q[3]];
    // Rᵀ·(0, 0, −1): la gravedad vista desde el cuerpo
    const g = [-(2 * (x * z - w * y)), -(2 * (y * z + w * x)), -(1 - 2 * (x * x + y * y))];
    const v = sim.qvel.subarray(this.dofBase, this.dofBase + 6);
    // lineal del mundo al cuerpo: Rᵀ·v
    const R = [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y), 2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x), 2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)];
    const vb = [0, 1, 2].map((i) => R[i] * v[0] + R[3 + i] * v[1] + R[6 + i] * v[2]);
    const art: number[] = [];
    const vel: number[] = [];
    PATAS.forEach((pata, i) =>
      ['hip', 'thigh', 'calf'].forEach((parte, k) => {
        const j = sim.joint(`${pata}_${parte}_joint`);
        art.push(j.q - this.consigna[3 * i + k]);
        vel.push(0.05 * j.v);
      }),
    );
    return [...g, v[3], v[4], v[5], ...vb, ...art, ...vel, Math.sin(2 * Math.PI * this.fase), Math.cos(2 * Math.PI * this.fase), cmd.v[0], cmd.v[1], cmd.w, ...this.accionAnterior];
  }

  /** Vuelve al estado de recién creada (para reutilizar la simulación entre episodios de entrenamiento). */
  reiniciar(t: number) {
    this.fase = 0;
    this.ultimo = t;
    this.siguienteOdom = t;
    this.siguientePolitica = t;
    this.medida.fill(0);
    this.integral.fill(0);
    this.residuo.fill(0);
    this.accionAnterior.fill(0);
  }

  apply(sim: Sim, cmd: Command) {
    const dt = sim.time - this.ultimo;
    this.ultimo = sim.time;
    // política: una acción cada 20 ms (entre medias se mantiene)
    if (this.politica && sim.time + 1e-9 >= this.siguientePolitica) {
      this.siguientePolitica = sim.time + 0.02;
      const a = this.politica.accion(this.observacion(sim, cmd)).map((x) => Math.max(-1, Math.min(1, x)));
      for (let k = 0; k < 12; k++) {
        this.accionAnterior[k] = a[k];
        this.residuo[k] = 0.2 * a[k];
      }
    }
    const andando = Math.abs(cmd.v[0]) > 0.02 || Math.abs(cmd.v[1]) > 0.02 || Math.abs(cmd.w) > 0.05;
    if (andando) this.fase = (this.fase + dt / PERIODO) % 1;
    // velocidad del cuerpo en su marco de rumbo (la del eje libre: lineal en el mundo, angular en el cuerpo)
    const q = sim.qpos.subarray(this.base + 3, this.base + 7);
    const yaw = Math.atan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] * q[2] + q[3] * q[3]));
    const v = sim.qvel.subarray(this.dofBase, this.dofBase + 6);
    const real = [Math.cos(yaw) * v[0] + Math.sin(yaw) * v[1], -Math.sin(yaw) * v[0] + Math.cos(yaw) * v[1], v[5]];
    // alabeo del cuerpo: los pies se colocan respecto al suelo, no al cuerpo (compensar también el cabeceo empeora
    // el avance: el patrón de pasos ya cuenta con él)
    const alabeo = Math.atan2(2 * (q[0] * q[1] + q[2] * q[3]), 1 - 2 * (q[1] * q[1] + q[2] * q[2]));
    const a = dt > 0 ? Math.min(1, dt / this.tauVel) : 0;
    for (let k = 0; k < 3; k++) this.medida[k] += a * (real[k] - this.medida[k]);
    const pedido = [cmd.v[0], cmd.v[1], cmd.w];
    const efectivo = [0, 0, 0];
    for (let k = 0; k < 3; k++) {
      if (!andando) {
        this.integral[k] = 0;
        continue;
      }
      const e = pedido[k] - this.medida[k];
      this.integral[k] = Math.max(-0.6, Math.min(0.6, this.integral[k] + this.kiVel[k] * e * dt));
      efectivo[k] = pedido[k] + this.kpVel[k] * e + this.integral[k];
    }
    for (const [i, pata] of PATAS.entries()) {
      // trote: FL y RR en fase, FR y RL en contrafase
      const f = (this.fase + (pata === 'FL' || pata === 'RR' ? 0 : 0.5)) % 1;
      // paso de esta pata: avance más el giro (las izquierdas, más largo al girar a la izquierda)
      const izquierda = pata === 'FL' || pata === 'RL';
      const delante = pata[0] === 'F';
      const lx = Math.max(-PASO_MAX, Math.min(PASO_MAX, ((efectivo[0] + (izquierda ? -1 : 1) * efectivo[2] * 0.15) * PERIODO) / 2));
      const ly = Math.max(-PASO_MAX, Math.min(PASO_MAX, ((efectivo[1] + (delante ? 1 : -1) * efectivo[2] * 0.19) * PERIODO) / 2));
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
      // cadera: el pie en (y, z) respecto al eje de la cadera, con el muslo desplazado d hacia fuera; la pata queda
      // en su plano a Lp de la cadera. Sin el desplazamiento, al dar un paso lateral un pie sube y el otro baja y el
      // cuerpo rueda (con q = 0,2, casi 2 cm)
      const d = izquierda ? D_CADERA : -D_CADERA;
      const yp = d + y;
      const lp = Math.sqrt(Math.max(1e-6, yp * yp + z * z - d * d));
      const qh = Math.atan2(z, yp) - Math.atan2(-lp, d);
      const [q1, q2] = ikPata(x, -lp);
      const objetivo = [qh - this.compensar * alabeo, q1, q2];
      ['hip', 'thigh', 'calf'].forEach((parte, k) => {
        const j = sim.joint(`${pata}_${parte}_joint`);
        this.consigna[3 * i + k] = objetivo[k];
        sim.setCtrl(`${pata}_${parte}`, this.kp * (objetivo[k] + this.residuo[3 * i + k] - j.q) - this.kd * j.v);
      });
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
