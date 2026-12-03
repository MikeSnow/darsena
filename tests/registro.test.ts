// Grabación CSV: cada medida con su verdad, para practicar estimación fuera de línea.
import { expect, it } from 'vitest';
import { SimRunner } from '../src/core/runner';

it('graba IMU, GPS y odometría con su verdad, y la IMU tiene el ruido del modelo', async () => {
  const r = await SimRunner.create('diferencial', 1);
  r.step(250);
  r.startRecording();
  r.step(Math.round(5 / r.sim.dt));
  const lineas = r.stopRecording().trim().split('\n');
  expect(lineas[0]).toMatch(/^t,sensor,medida_1/);
  const filas = lineas.slice(1).map((l) => l.split(','));
  const tipos = new Set(filas.map((f) => f[1]));
  expect([...tipos].sort()).toEqual(['gps', 'imu', 'odom']);
  // giróscopo z: medida − verdad = sesgo + ruido; su dispersión ≈ 2,4e-4·√200 = 3,4e-3 rad/s
  const e = filas.filter((f) => f[1] === 'imu').map((f) => Number(f[4]) - Number(f[10]));
  const m = e.reduce((a, b) => a + b, 0) / e.length;
  const sd = Math.sqrt(e.reduce((a, b) => a + (b - m) ** 2, 0) / (e.length - 1));
  expect(sd / 3.4e-3).toBeGreaterThan(0.85);
  expect(sd / 3.4e-3).toBeLessThan(1.15);
  r.dispose();
});

it('el laboratorio RPO graba la pose cenital del caza y del objetivo', async () => {
  const r = await SimRunner.create('mesa_rpo', 1);
  r.startRecording();
  r.step(Math.round(1 / r.sim.dt));
  const csv = r.stopRecording();
  expect(csv).toContain(',pose_caza,');
  expect(csv).toContain(',pose_objetivo,');
  r.dispose();
});
