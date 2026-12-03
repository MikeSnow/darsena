// Hito 17 (pendiente del 13): el Crazyflie vuela con su estimador de a bordo (IMU y Lighthouse, como el firmware) en
// vez del estado verdadero, y llega a los puntos de paso; el error del estimador, medido frente a la verdad.
import { describe, expect, it, beforeAll } from 'vitest';
import { SimRunner } from '../src/core/runner';
import { asegurarModelo } from '../src/modelos/descarga';
import { readFileSync } from 'node:fs';

const inclinacionEntre = (a: number[], b: number[]) => {
  // ángulo entre los ejes z del cuerpo de dos cuaterniones w, x, y, z
  const z = (q: number[]) => [2 * (q[1] * q[3] + q[0] * q[2]), 2 * (q[2] * q[3] - q[0] * q[1]), 1 - 2 * (q[1] ** 2 + q[2] ** 2)];
  const [u, v] = [z(a), z(b)];
  return Math.acos(Math.min(1, u[0] * v[0] + u[1] * v[1] + u[2] * v[2]));
};
const yaw = (q: number[]) => Math.atan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] ** 2 + q[3] ** 2));

describe('Crazyflie con estimador de a bordo', () => {
  beforeAll(async () => {
    await asegurarModelo('crazyflie');
  }, 300000);

  it('recorre los 6 puntos de paso (< 10 cm, posición verdadera) volando con lo que estima', async () => {
    const e = JSON.parse(readFileSync('escenarios/crazyflie-puntos.json', 'utf8'));
    const puntos = (e as unknown as { puntosDePaso: { p: number[]; yaw?: number }[] }).puntosDePaso;
    const r = await SimRunner.create('escenario:crazyflie-puntos', 1);
    const d = r.dron!;
    expect(d.estimador).not.toBeNull();
    const s = r.sim;
    const err = { p: [] as number[], v: [] as number[], incl: [] as number[], yaw: [] as number[] };
    let llegados = 0;
    for (const pt of puntos) {
      d.objetivo = { p: [...pt.p], yaw: pt.yaw ?? 0 };
      const fin = s.time + 4;
      let dentro = false;
      while (s.time < fin) {
        r.step(1);
        const v = d.verdad;
        const est = d.estimador!.estado;
        if (Math.round(s.time / s.dt) % 10 === 0 && s.time > 0.5) {
          err.p.push(Math.hypot(...est.p.map((x, i) => x - v.p[i])));
          err.v.push(Math.hypot(...est.v.map((x, i) => x - v.v[i])));
          err.incl.push(inclinacionEntre(est.q, v.q));
          err.yaw.push(Math.abs(Math.atan2(Math.sin(yaw(est.q) - yaw(v.q)), Math.cos(yaw(est.q) - yaw(v.q)))));
        }
        if (Math.hypot(...v.p.map((x, i) => x - pt.p[i])) < 0.1) dentro = true;
      }
      if (dentro) llegados++;
    }
    const rms = (x: number[]) => Math.sqrt(x.reduce((a, b) => a + b * b, 0) / x.length);
    const g = 180 / Math.PI;
    console.log(
      `puntos alcanzados: ${llegados}/${puntos.length}; error del estimador (RMS / máx): posición ${(rms(err.p) * 1000).toFixed(1)} / ${(Math.max(...err.p) * 1000).toFixed(1)} mm, velocidad ${(rms(err.v) * 100).toFixed(1)} / ${(Math.max(...err.v) * 100).toFixed(1)} cm/s, inclinación ${(rms(err.incl) * g).toFixed(2)} / ${(Math.max(...err.incl) * g).toFixed(2)}°, guiñada ${(rms(err.yaw) * g).toFixed(2)} / ${(Math.max(...err.yaw) * g).toFixed(2)}°; sesgo del giróscopo estimado ${d.estimador!.sesgoGiro.map((x) => (x * g).toFixed(3)).join(', ')} °/s (verdad ${Array.from(d.estimador!.imu.gyroBias).map((x) => (x * g).toFixed(3)).join(', ')})`,
    );
    expect(llegados).toBe(puntos.length);
    expect(rms(err.p)).toBeLessThan(0.01);
    expect(rms(err.incl) * g).toBeLessThan(2);
    r.dispose();
  }, 300000);
});
