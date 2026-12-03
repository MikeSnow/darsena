// Hito 11: gemelo digital. Ajuste de la simulación a un «robot» (un mundo aleatorizado que el ajuste no conoce) a
// partir de un ensayo de identificación, y validación con 10 s de deriva libre tras un pulso.
import { describe, expect, it } from 'vitest';
import { ensayoSimulado, excitacion } from '../src/gemelo/ensayo';
import { ajustar, pulsos, reproducir } from '../src/gemelo/ajuste';
import { EMPUJE } from '../src/core/rpo';

describe('gemelo digital', () => {
  it('el ensayo tiene los pulsos de la excitación (3 de cada par) y las poses de la cámara a 30 Hz', async () => {
    const e = await ensayoSimulado(8);
    expect(pulsos(e).length).toBe(excitacion().length);
    const dt = (e.poses[e.poses.length - 1].t - e.poses[0].t) / (e.poses.length - 1);
    expect(1 / dt).toBeCloseTo(30, 0);
  });

  for (const semilla of [8, 10]) {
    it(`«robot» ${semilla}: la aceleración de cada par sale a ±8 % y la simulación ajustada predice 10 s de deriva a < 1 cm`, async () => {
      const e = await ensayoSimulado(semilla);
      const p = ajustar(e);
      const v = e.verdad!;
      const mTot = 1.5 + (v.masa - 1) * 1.35; // la aleatorización escala la masa del cuerpo del caza (1,35 kg)
      const a = (i: number, j: number) => (EMPUJE * (v[`empuje_${i}`] + v[`empuje_${j}`])) / mTot;
      const verdad = { '+x': a(2, 3), '-x': a(0, 1), '+y': a(6, 7), '-y': a(4, 5) };
      for (const [par, x] of Object.entries(p.pares)) expect(Math.abs(x.a / verdad[par as keyof typeof verdad] - 1), par).toBeLessThan(0.08);
      const val = await ensayoSimulado(semilla, 'validacion');
      const nominal = (await reproducir(val, null)).at(-1)!.error;
      const ajustada = (await reproducir(val, p)).at(-1)!.error;
      expect(ajustada).toBeLessThan(0.01);
      expect(ajustada).toBeLessThan(nominal);
    }, 60000);
  }
});
