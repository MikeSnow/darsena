// Sensores de contacto y fuerza (brazo) y estadística del ruido de la cámara y de la odometría.
import { describe, expect, it } from 'vitest';
import { Sim } from '../src/core/sim';
import { Rng } from '../src/core/rng';
import { armTable, diffDriveRoom, MESA_Z } from '../src/core/scenes';
import { BRAZO_JOINTS, BRAZO_URDF, brazoIkVertical } from '../src/core/robots/brazo';
import { ForceTorque, MarkerCamera, WRIST_FT } from '../src/core/sensors';
import { DiffDrive } from '../src/core/vehicles';

const mean = (x: number[]) => x.reduce((a, b) => a + b, 0) / x.length;
const std = (x: number[]) => {
  const m = mean(x);
  return Math.sqrt(x.reduce((a, b) => a + (b - m) ** 2, 0) / (x.length - 1));
};

describe('fuerza y tacto (brazo)', () => {
  const settle = (sim: Sim, q: number[], finger: number, seconds: number) => {
    BRAZO_JOINTS.forEach((j, i) => sim.setCtrl(j, q[i]));
    sim.setCtrl('dedo_izq', finger);
    sim.step(Math.round(seconds / sim.dt));
  };

  it('el tacto solo detecta el cubo agarrado y la muñeca nota su peso al levantarlo', async () => {
    const sim = await Sim.fromXml(armTable(BRAZO_URDF));
    const c = sim.sensor('pos_cubo');
    const arriba = brazoIkVertical(c[0], c[1], 0.12)!;
    const agarre = brazoIkVertical(c[0], c[1], 0.025)!;
    settle(sim, arriba, 0.04, 2.5);
    const fVacia = sim.sensor('fuerza_muneca');
    expect(sim.sensor('tacto_izq')[0]).toBe(0);
    settle(sim, agarre, 0.04, 2);
    settle(sim, agarre, 0.0, 1);
    expect(sim.sensor('tacto_izq')[0]).toBeGreaterThan(1);
    expect(sim.sensor('tacto_der')[0]).toBeGreaterThan(1);
    settle(sim, arriba, 0.0, 2);
    expect(sim.sensor('pos_cubo')[2] - MESA_Z).toBeGreaterThan(0.08);
    const fConCubo = sim.sensor('fuerza_muneca');
    // misma postura del brazo, con y sin el cubo: la diferencia es el peso del cubo (0,05 kg · 9,81)
    const dF = Math.hypot(...[0, 1, 2].map((k) => fConCubo[k] - fVacia[k]));
    expect(Math.abs(dF - 0.05 * 9.81) / (0.05 * 9.81)).toBeLessThan(0.2);
    sim.dispose();
  });

  it('el sensor F/T tiene el ruido blanco configurado (σ = densidad · √frecuencia)', async () => {
    const sim = await Sim.fromXml(armTable(BRAZO_URDF));
    settle(sim, brazoIkVertical(0.35, 0, 0.2)!, 0.04, 2);
    const ft = new ForceTorque({ force: 'fuerza_muneca', torque: 'par_muneca', ...WRIST_FT, forceNoise: { ...WRIST_FT.forceNoise, biasWalk: 0 } }, new Rng(4));
    const e: number[] = [];
    for (let k = 0; k < 6000; k++) {
      sim.step();
      const m = ft.poll(sim);
      if (m) e.push(m.value.force[2] - sim.sensor('fuerza_muneca')[2]);
    }
    expect(std(e) / (WRIST_FT.forceNoise.white * Math.sqrt(WRIST_FT.rate))).toBeCloseTo(1, 1);
    sim.dispose();
  });
});

describe('estadística de la cámara y la odometría', () => {
  it('la cámara de marcadores tiene la σ en píxeles configurada', async () => {
    const sim = await Sim.fromXml(diffDriveRoom());
    sim.step(250);
    const cam = new MarkerCamera({ site: 'camara', rate: 30, width: 640, height: 480, fx: 400, fy: 400, cx: 320, cy: 240, dist: [0, 0, 0, 0, 0], sigmaPx: 0.7, lineTime: 0, latency: 0, markers: ['marca_1'] }, new Rng(9));
    const us: number[] = [];
    while (sim.time < 40) {
      sim.step();
      const m = cam.poll(sim);
      if (m && m.value.length) us.push(m.value[0].u);
    }
    expect(us.length).toBeGreaterThan(1000);
    expect(std(us) / 0.7).toBeCloseTo(1, 1);
    sim.dispose();
  });

  it('la odometría de ruedas tiene escala media 1 y el deslizamiento configurado', async () => {
    const sim = await Sim.fromXml(diffDriveRoom());
    const d = new DiffDrive(new Rng(3));
    sim.step(250);
    const ratios: number[] = [];
    for (let k = 0; k < 5000; k++) {
      d.apply(sim, { v: [0.2, 0, 0], w: 0 });
      sim.step();
      const o = d.odometry(sim);
      const vTrue = sim.sensor('vel_izq')[0] * DiffDrive.R / 2 + sim.sensor('vel_der')[0] * DiffDrive.R / 2;
      if (o && sim.time > 1.5 && vTrue > 0.05) ratios.push(o.v[0] / vTrue);
    }
    // cada rueda: escala (1,01 o 0,99) × (1 + 0,02·N(0,1)) → media 1 y σ ≈ 0,02/√2
    expect(Math.abs(mean(ratios) - 1)).toBeLessThan(0.005);
    expect(std(ratios) / (0.02 / Math.SQRT2)).toBeGreaterThan(0.8);
    expect(std(ratios) / (0.02 / Math.SQRT2)).toBeLessThan(1.2);
    sim.dispose();
  });
});
