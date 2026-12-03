// Hito 17 (pendiente del 13): el Go2 sigue la velocidad pedida en /cmd_vel (marcha en lazo cerrado), sin caerse.
import { describe, expect, it, beforeAll } from 'vitest';
import { SimRunner } from '../src/core/runner';
import { asegurarModelo } from '../src/modelos/descarga';

/** Velocidad media del cuerpo (en su marco de rumbo) y altura mínima durante [t0, t1] con un mando. */
async function marcha(v: [number, number, number], w: number, t0 = 4, t1 = 8) {
  const r = await SimRunner.create('escenario:go2-marcha', 1);
  const s = r.sim;
  r.step(Math.round(1 / s.dt)); // de pie
  r.setCommand({ v, w });
  const base = s.bodies.get('base')!;
  let p0: number[] | null = null;
  let yaw0 = 0;
  let yawAcum = 0;
  let yawPrev = 0;
  let zMin = Infinity;
  const yawDe = (q: number[]) => Math.atan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] ** 2 + q[3] ** 2));
  for (let k = 0; s.time < 1 + t1; k++) {
    r.setCommand({ v, w }); // el mando caduca si no se renueva (como /cmd_vel)
    r.step(1);
    const b = s.bodyPose('base');
    const yaw = yawDe(b.q);
    yawAcum += Math.atan2(Math.sin(yaw - yawPrev), Math.cos(yaw - yawPrev));
    yawPrev = yaw;
    if (s.time >= 1 + t0 && !p0) {
      p0 = [...b.p];
      yaw0 = yawAcum;
    }
    zMin = Math.min(zMin, b.p[2]);
  }
  void base;
  const b = s.bodyPose('base');
  const d = [b.p[0] - p0![0], b.p[1] - p0![1]];
  const T = t1 - t0;
  // avance en el marco del rumbo medio
  const ym = yawDe(b.q) - (yawAcum - yaw0) / 2;
  const vx = (Math.cos(ym) * d[0] + Math.sin(ym) * d[1]) / T;
  const vy = (-Math.sin(ym) * d[0] + Math.cos(ym) * d[1]) / T;
  r.dispose();
  return { vx, vy, wz: (yawAcum - yaw0) / T, zMin };
}

describe('Go2 en lazo cerrado', () => {
  beforeAll(async () => {
    await asegurarModelo('go2');
  }, 300000);

  it('avanza a 0,4 m/s (±10 %) sin caerse', async () => {
    const m = await marcha([0.4, 0, 0], 0);
    console.log(`0,4 m/s pedidos: ${m.vx.toFixed(3)} m/s (lateral ${m.vy.toFixed(3)}), cuerpo a ≥ ${m.zMin.toFixed(3)} m`);
    expect(Math.abs(m.vx - 0.4) / 0.4).toBeLessThan(0.1);
    expect(m.zMin).toBeGreaterThan(0.2);
  }, 120000);

  it('gira a 0,6 rad/s (±10 %) sin caerse', async () => {
    const m = await marcha([0, 0, 0], 0.6);
    console.log(`0,6 rad/s pedidos: ${m.wz.toFixed(3)} rad/s, cuerpo a ≥ ${m.zMin.toFixed(3)} m`);
    expect(Math.abs(m.wz - 0.6) / 0.6).toBeLessThan(0.1);
    expect(m.zMin).toBeGreaterThan(0.2);
  }, 120000);

  it('de lado a 0,2 m/s (±15 %) sin caerse', async () => {
    const m = await marcha([0, 0.2, 0], 0);
    console.log(`0,2 m/s de lado: ${m.vy.toFixed(3)} m/s (avance ${m.vx.toFixed(3)}), cuerpo a ≥ ${m.zMin.toFixed(3)} m`);
    expect(Math.abs(m.vy - 0.2) / 0.2).toBeLessThan(0.15);
    expect(m.zMin).toBeGreaterThan(0.2);
  }, 120000);
});
