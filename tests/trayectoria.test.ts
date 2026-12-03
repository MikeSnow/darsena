// Seguimiento de trayectorias articulares (lo que recibe Dársena de MoveIt) y /joint_states.
import { describe, expect, it } from 'vitest';
import { SimRunner } from '../src/core/runner';
import { TrajectoryFollower } from '../src/core/trajectory';
import { decodeJointTrajectory, encodeJointTrajectory } from '../src/ros/msgs';
import { BRAZO_JOINTS, brazoIkVertical } from '../src/core/robots/brazo';

describe('trayectorias', () => {
  it('JointTrajectory ida y vuelta en CDR', () => {
    const m = { names: ['a', 'b'], points: [{ positions: [1, 2], velocities: [0, 0], accelerations: [], effort: [], t: 1.5 }] };
    const d = decodeJointTrajectory(encodeJointTrajectory(m));
    expect(d.names).toEqual(['a', 'b']);
    expect(d.points[0].positions).toEqual([1, 2]);
    expect(d.points[0].t).toBeCloseTo(1.5, 9);
  });

  it('interpola: empieza en el estado actual y acaba en el último punto con velocidad cero', () => {
    const f = new TrajectoryFollower();
    f.start(['q'], [{ positions: [1], velocities: [0], accelerations: [], effort: [], t: 2 }], 10, () => 0);
    expect(f.sample(10)!.get('q')).toBeCloseTo(0, 9);
    expect(f.sample(11)!.get('q')).toBeCloseTo(0.5, 9); // Hermite con v = 0 en los extremos: simétrico
    expect(f.sample(13)!.get('q')).toBeCloseTo(1, 9);
  });

  it('el brazo sigue una trayectoria de 2 s y publica /joint_states a 100 Hz', async () => {
    const r = await SimRunner.create('brazo', 1);
    const sent: string[] = [];
    r.ros = { publish: async (topic) => (sent.push(topic), true) };
    const q = brazoIkVertical(0.35, -0.1, 0.2)!;
    r.followTrajectory(BRAZO_JOINTS, [{ positions: q, velocities: q.map(() => 0), accelerations: [], effort: [], t: 2 }]);
    r.step(Math.round(3 / r.sim.dt));
    BRAZO_JOINTS.forEach((j, i) => expect(Math.abs(r.sim.joint(j).q - q[i])).toBeLessThan(0.01));
    expect(sent.filter((t) => t === '/joint_states').length).toBeGreaterThanOrEqual(299);
    expect(r.jointNames).toContain('dedo_der'); // la articulación mimic también se publica
    r.dispose();
  });
});
