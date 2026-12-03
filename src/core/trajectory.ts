// Seguidor de trayectorias articulares (lo que haría un joint_trajectory_controller): recibe puntos con tiempo,
// interpola en tiempo de simulación (Hermite cúbico si hay velocidades, lineal si no) y da la consigna de cada servo.
import type { TrajectoryPoint } from '../ros/msgs';

export class TrajectoryFollower {
  private traj: { names: string[]; points: TrajectoryPoint[]; t0: number; start: number[] } | null = null;

  /** Empieza una trayectoria nueva en el instante t0 (simulado), partiendo de las posiciones actuales. */
  start(names: string[], points: TrajectoryPoint[], t0: number, current: (name: string) => number) {
    if (!points.length) return;
    this.traj = { names, points, t0, start: names.map(current) };
  }

  /** Abandona la trayectoria en curso (p. ej. porque llegan mandos articulares directos). */
  stop() {
    this.traj = null;
  }

  get active() {
    return !!this.traj;
  }

  /** Consignas en el instante t (o null si no hay trayectoria). Al terminar mantiene el último punto. */
  sample(t: number): Map<string, number> | null {
    const tr = this.traj;
    if (!tr) return null;
    const s = t - tr.t0;
    const pts = tr.points;
    const out = new Map<string, number>();
    // tramo actual: del punto i−1 (o el estado inicial, en s = 0) al punto i
    let i = pts.findIndex((p) => p.t >= s);
    if (i < 0) {
      tr.names.forEach((n, k) => out.set(n, pts[pts.length - 1].positions[k]));
      return out;
    }
    const a = i === 0 ? { t: 0, q: tr.start, v: tr.names.map(() => 0) } : { t: pts[i - 1].t, q: pts[i - 1].positions, v: pts[i - 1].velocities };
    const b = { t: pts[i].t, q: pts[i].positions, v: pts[i].velocities };
    const h = Math.max(1e-9, b.t - a.t);
    const u = Math.min(1, Math.max(0, (s - a.t) / h));
    tr.names.forEach((n, k) => {
      const q0 = a.q[k];
      const q1 = b.q[k];
      const hasV = a.v.length === tr.names.length && b.v.length === tr.names.length;
      if (!hasV) {
        out.set(n, q0 + (q1 - q0) * u);
        return;
      }
      // Hermite cúbico con las velocidades de los extremos
      const [h00, h10, h01, h11] = [2 * u ** 3 - 3 * u ** 2 + 1, u ** 3 - 2 * u ** 2 + u, -2 * u ** 3 + 3 * u ** 2, u ** 3 - u ** 2];
      out.set(n, h00 * q0 + h10 * h * a.v[k] + h01 * q1 + h11 * h * b.v[k]);
    });
    return out;
  }
}
