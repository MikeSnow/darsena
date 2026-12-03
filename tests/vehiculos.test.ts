// Vehículos frente a su modelo: radio de giro de Ackermann y seguimiento de velocidad del cuadricóptero.
import { describe, expect, it } from 'vitest';
import { Sim } from '../src/core/sim';
import { Rng } from '../src/core/rng';
import { ACKERMANN, ackermannArena, diffDriveRoom, quadArena } from '../src/core/scenes';
import { Ackermann, ackermannAngles, DiffDrive, Quadrotor } from '../src/core/vehicles';
import { SimRunner } from '../src/core/runner';
import { encodeNavSatFix, toTime } from '../src/ros/msgs';

/** Radio del círculo que mejor ajusta unos puntos (Kåsa: mínimos cuadrados lineales). */
function circleRadius(pts: [number, number][]) {
  // x² + y² + D x + E y + F = 0
  let [sxx, sxy, syy, sx, sy, n, sxz, syz, sz] = [0, 0, 0, 0, 0, 0, 0, 0, 0];
  for (const [x, y] of pts) {
    const z = x * x + y * y;
    sxx += x * x; sxy += x * y; syy += y * y; sx += x; sy += y; n++; sxz += x * z; syz += y * z; sz += z;
  }
  const A = [[sxx, sxy, sx], [sxy, syy, sy], [sx, sy, n]];
  const b = [-sxz, -syz, -sz];
  const det = (M: number[][]) => M[0][0] * (M[1][1] * M[2][2] - M[1][2] * M[2][1]) - M[0][1] * (M[1][0] * M[2][2] - M[1][2] * M[2][0]) + M[0][2] * (M[1][0] * M[2][1] - M[1][1] * M[2][0]);
  const d = det(A);
  const col = (i: number) => A.map((r, k) => r.map((v, j) => (j === i ? b[k] : v)));
  const [D, E, F] = [det(col(0)) / d, det(col(1)) / d, det(col(2)) / d];
  return Math.sqrt((D * D + E * E) / 4 - F);
}

describe('Ackermann', () => {
  it('geometría: la rueda interior gira más y cot δe − cot δi = vía/batalla', () => {
    const a = ackermannAngles(1.2);
    expect(a.left).toBeGreaterThan(a.right);
    expect(1 / Math.tan(a.right) - 1 / Math.tan(a.left)).toBeCloseTo(ACKERMANN.track / ACKERMANN.wheelbase, 6);
  });

  it('describe el círculo de radio R = L / tan δ (±10 %)', async () => {
    const sim = await Sim.fromXml(ackermannArena());
    const car = new Ackermann(new Rng(1));
    const v = 0.6;
    const R = 0.9; // a la derecha, lejos de los obstáculos de la nave
    const w = -v / R;
    const pts: [number, number][] = [];
    for (let k = 0; k < 9000; k++) {
      car.apply(sim, { v: [v, 0, 0], w });
      sim.step();
      if (k > 2500 && k % 50 === 0) {
        const p = sim.bodyPose('robot').p;
        pts.push([p[0], p[1]]);
      }
    }
    // el punto de referencia es el eje trasero: su círculo tiene radio R
    const r = circleRadius(pts);
    expect(Math.abs(r - R) / R).toBeLessThan(0.1);
    sim.dispose();
  });
});

describe('cuadricóptero', () => {
  const fly = async (plan: (t: number) => { v: [number, number, number]; w: number }, T: number, probe: (sim: Sim, t: number) => void) => {
    const sim = await Sim.fromXml(quadArena());
    const q = new Quadrotor(sim, new Rng(1));
    while (sim.time < T) {
      q.apply(sim, plan(sim.time));
      sim.step();
      probe(sim, sim.time);
    }
    return { sim, q };
  };

  it('despega, se queda a la altura pedida y apenas deriva', async () => {
    const zs: number[] = [];
    const xy: number[] = [];
    const { sim } = await fly(
      (t) => ({ v: [0, 0, t < 2 ? 0.5 : 0], w: 0 }),
      7,
      (s, t) => {
        if (t > 4) {
          const p = s.bodyPose('robot').p;
          zs.push(p[2]);
          xy.push(Math.hypot(p[0], p[1]));
        }
      },
    );
    const span = Math.max(...zs) - Math.min(...zs);
    expect(Math.min(...zs)).toBeGreaterThan(0.8); // ~0,1 + 2 s × 0,5 m/s
    expect(span).toBeLessThan(0.05);
    expect(Math.max(...xy)).toBeLessThan(0.1);
    sim.dispose();
  });

  it('sigue la velocidad horizontal pedida y el giro de guiñada', async () => {
    const vx: number[] = [];
    let yaw0 = 0;
    let yaw1 = 0;
    const { sim } = await fly(
      (t) => (t < 2 ? { v: [0, 0, 0.6], w: 0 } : t < 7 ? { v: [1, 0, 0], w: 0 } : { v: [0, 0, 0], w: 0.5 }),
      10,
      (s, t) => {
        if (t > 4.5 && t < 7) vx.push(s.sensor('velocidad')[0]);
        const [w, , , z] = s.sensor('actitud');
        const yaw = 2 * Math.atan2(z, w);
        if (Math.abs(t - 8) < 1e-9 + s.dt / 2) yaw0 = yaw;
        if (Math.abs(t - 9.5) < 1e-9 + s.dt / 2) yaw1 = yaw;
      },
    );
    const mean = vx.reduce((a, b) => a + b, 0) / vx.length;
    expect(Math.abs(mean - 1)).toBeLessThan(0.1);
    expect(Math.abs((yaw1 - yaw0) / 1.5 - 0.5)).toBeLessThan(0.1);
    sim.dispose();
  });
});

describe('runner y GPS', () => {
  it('cada escena de vehículo crea su controlador y publica GPS en NavSatFix', async () => {
    for (const [scene, kind] of [['diferencial', 'diferencial'], ['ackermann', 'ackermann'], ['dron', 'dron']]) {
      const r = await SimRunner.create(scene, 1);
      expect(r.vehicle?.kind).toBe(kind);
      const sent: string[] = [];
      r.ros = { publish: async (topic) => (sent.push(topic), true) };
      r.step(1000);
      expect(new Set(sent)).toEqual(new Set(['/imu', '/scan', '/gps/fix', '/odom', '/tf', '/clock']));
      r.dispose();
    }
    const b = encodeNavSatFix({ stamp: toTime(1), frame: 'gps', lat: 45, lon: 0, alt: 100, varH: 1, varV: 2 });
    // cabecera 4 + stamp 8 + 'gps'(4+4) = 20 · status i8 + pad + u16 = 24 · 3 f64 desde 24 (alinear a 28? no: 24-4=20 → 24)
    expect(b.length).toBe(4 + 8 + 8 + 4 + 4 + 24 + 72 + 1);
  });

  it('el diferencial sigue funcionando a través del vehículo', async () => {
    const sim = await Sim.fromXml(diffDriveRoom());
    const d = new DiffDrive(new Rng(1));
    sim.step(250);
    for (let k = 0; k < 1000; k++) {
      d.apply(sim, { v: [0.3, 0, 0], w: 0 });
      sim.step();
    }
    expect(sim.bodyPose('robot').p[0]).toBeGreaterThan(0.4);
    sim.dispose();
  });
});
