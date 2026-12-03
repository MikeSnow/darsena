// Brazo desde URDF: conversión, cinemática, seguimiento de las articulaciones y agarre estable de un cubo.
import { describe, expect, it } from 'vitest';
import { Sim } from '../src/core/sim';
import { parseUrdf, rpyToQuat } from '../src/core/urdf';
import { armTable, MESA_Z } from '../src/core/scenes';
import { BRAZO_JOINTS, BRAZO_URDF, brazoIkVertical } from '../src/core/robots/brazo';

describe('URDF', () => {
  it('rpy → cuaternión', () => {
    const q = rpyToQuat([0, 0, Math.PI / 2]);
    expect(q[0]).toBeCloseTo(Math.SQRT1_2, 9);
    expect(q[3]).toBeCloseTo(Math.SQRT1_2, 9);
    const q2 = rpyToQuat([Math.PI / 2, 0, 0]);
    expect(q2[1]).toBeCloseTo(Math.SQRT1_2, 9);
  });

  it('lee el brazo: 7 articulaciones con actuador y la pinza como mimic', () => {
    const r = parseUrdf(BRAZO_URDF);
    expect(r.root).toBe('base_link');
    expect(r.actuated).toEqual([...BRAZO_JOINTS, 'dedo_izq']);
    expect(r.joints.find((j) => j.name === 'dedo_der')?.mimic?.joint).toBe('dedo_izq');
  });

  it('la cinemática directa en cero pone la pinza a 0,95 m sobre la base', async () => {
    const sim = await Sim.fromXml(armTable(BRAZO_URDF));
    const tcp = sim.sensor('pos_tcp');
    expect(tcp[0]).toBeCloseTo(0, 6);
    expect(tcp[2]).toBeCloseTo(MESA_Z + 0.95, 6);
    sim.dispose();
  });
});

describe('control y agarre', () => {
  const settle = (sim: Sim, q: number[], finger: number, seconds: number) => {
    BRAZO_JOINTS.forEach((j, i) => sim.setCtrl(j, q[i]));
    sim.setCtrl('dedo_izq', finger);
    sim.step(Math.round(seconds / sim.dt));
  };

  it('las 6 articulaciones siguen su consigna (< 0,01 rad) y la IK pone la pinza sobre el punto (< 1 cm)', async () => {
    const sim = await Sim.fromXml(armTable(BRAZO_URDF));
    const q = brazoIkVertical(0.35, 0.15, 0.25)!;
    settle(sim, q, 0.04, 3);
    BRAZO_JOINTS.forEach((j, i) => expect(Math.abs(sim.sensor(`pos_${j}`)[0] - q[i])).toBeLessThan(0.01));
    const tcp = sim.sensor('pos_tcp');
    expect(Math.hypot(tcp[0] - 0.35, tcp[1] - 0.15, tcp[2] - (MESA_Z + 0.25))).toBeLessThan(0.01);
    sim.dispose();
  });

  it('coge el cubo, lo levanta 10 cm y lo sujeta 3 s sin que resbale', async () => {
    const sim = await Sim.fromXml(armTable(BRAZO_URDF));
    const cubo = () => sim.sensor('pos_cubo');
    const [cx, cy] = [cubo()[0], cubo()[1]];
    // la IK trabaja en el marco de la base (que está sobre la mesa)
    const arriba = brazoIkVertical(cx, cy, 0.12)!;
    const agarre = brazoIkVertical(cx, cy, 0.025)!;
    settle(sim, arriba, 0.04, 2.5); // abrir y ponerse encima
    settle(sim, agarre, 0.04, 2); // bajar
    settle(sim, agarre, 0.0, 1); // cerrar (los dedos aprietan contra el cubo)
    settle(sim, arriba, 0.0, 2); // levantar
    const z0 = cubo()[2];
    expect(z0 - (MESA_Z + 0.02)).toBeGreaterThan(0.08);
    sim.step(Math.round(3 / sim.dt)); // sujetar
    const z1 = cubo()[2];
    expect(Math.abs(z1 - z0)).toBeLessThan(0.003);
    sim.dispose();
  });
});
