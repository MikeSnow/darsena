// Física frente a soluciones analíticas y repetibilidad bit a bit.
import { describe, expect, it } from 'vitest';
import { Sim } from '../src/core/sim';
import { pendulum, quadrupedBench, diffDriveRoom } from '../src/core/scenes';

describe('física', () => {
  it('el péndulo oscila con T = 2π√(L/g) (ángulo pequeño)', async () => {
    const L = 1;
    const sim = await Sim.fromXml(pendulum(L));
    sim.qpos[0] = 0.02;
    sim.step(0);
    // tiempos de los cruces por cero (de + a −)
    const cruces: number[] = [];
    let prev = sim.sensor('angulo')[0];
    while (sim.time < 12) {
      sim.step();
      const a = sim.sensor('angulo')[0];
      if (prev > 0 && a <= 0) cruces.push(sim.time - (sim.dt * a) / (a - prev));
      prev = a;
    }
    const T = (cruces[cruces.length - 1] - cruces[0]) / (cruces.length - 1);
    const g = 9.81;
    expect(Math.abs(T - 2 * Math.PI * Math.sqrt(L / g)) / T).toBeLessThan(2e-4);
    sim.dispose();
  });

  it('caída libre: z = z₀ − g t²/2 hasta tocar el suelo', async () => {
    const sim = await Sim.fromXml(`<mujoco><option timestep="0.001" integrator="RK4"/><worldbody>
      <body name="b" pos="0 0 10"><freejoint/><geom type="sphere" size="0.1" mass="1"/></body></worldbody></mujoco>`);
    sim.step(1000);
    const z = sim.bodyPose('b').p[2];
    expect(Math.abs(z - (10 - 9.81 / 2))).toBeLessThan(1e-6);
    sim.dispose();
  });

  it('determinismo: misma entrada → mismo estado bit a bit, también tras guardar y restaurar', async () => {
    const run = async () => {
      const sim = await Sim.fromXml(quadrupedBench());
      for (let k = 0; k < 2000; k++) {
        for (let i = 0; i < sim.nu; i++) sim.ctrl[i] = Math.sin(3 * k * sim.dt + i);
        sim.step();
      }
      const h = sim.hash();
      return { sim, h };
    };
    const a = await run();
    const b = await run();
    expect(a.h).toBe(b.h);
    // guardar en mitad, seguir, restaurar y repetir: misma huella final
    const snap = a.sim.snapshot();
    const go = () => {
      for (let k = 0; k < 500; k++) a.sim.step();
      return a.sim.hash();
    };
    const h1 = go();
    a.sim.restore(snap);
    const h2 = go();
    expect(h2).toBe(h1);
    a.sim.dispose();
    b.sim.dispose();
  });

  it('el robot diferencial avanza recto con las dos ruedas iguales', async () => {
    const sim = await Sim.fromXml(diffDriveRoom());
    sim.step(250); // que se asiente
    const p0 = sim.bodyPose('robot').p;
    sim.setCtrl('motor_izq', 6);
    sim.setCtrl('motor_der', 6);
    sim.step(1000); // 2 s
    const p1 = sim.bodyPose('robot').p;
    const v = (p1[0] - p0[0]) / 2;
    expect(v).toBeGreaterThan(0.2); // ~0,3 m/s con r = 5 cm y 6 rad/s
    expect(Math.abs(p1[1] - p0[1])).toBeLessThan(0.02);
    sim.dispose();
  });
});
