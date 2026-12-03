// Modo espejo en vivo (hito 17, deuda del hito 11): el «robot» es la mesa con un mundo aleatorizado (como en el
// hito 11) que recibe órdenes; el gemelo recibe las mismas y solo ve sus poses de la cámara cenital (30 Hz, con
// ruido y retardo). Con los parámetros ajustados, el gemelo se aparta menos que el nominal.
import { describe, expect, it } from 'vitest';
import { SimRunner } from '../src/core/runner';
import { Rng } from '../src/core/rng';
import { aleatorizar, RANGOS } from '../src/core/aleatorizacion';
import { valvulasPara } from '../src/core/rpo';
import { Espejo } from '../src/gemelo/espejo';
import { ajustar } from '../src/gemelo/ajuste';
import { ensayoSimulado } from '../src/gemelo/ensayo';

const rumbo = (q: ArrayLike<number>) => Math.atan2(2 * (q[3] * q[2] + q[0] * q[1]), 1 - 2 * (q[1] * q[1] + q[2] * q[2]));

/** 30 s de «robot» con pulsos cada 5 s y deriva libre; el espejo recibe las órdenes y las poses. */
async function sesion(semilla: number, espejo: Espejo) {
  const r = await SimRunner.create('mesa_rpo', semilla);
  aleatorizar(r, new Rng(semilla).fork('mundo'), { ...RANGOS.mesa_rpo, x: [-0.22, -0.22], y: [-0.22, -0.22], rumbo: [0, 0], objetivo: { dx: [0, 0], dy: [0, 0], rumbo: [0, 0] } } as typeof RANGOS.mesa_rpo);
  const s = r.sim;
  // pares de pulsos que se compensan: el caza se mueve unos centímetros y se para, sin llegar al objetivo ni a los bordes
  const pulsos = [
    { t0: 1, f: [1, 0] },
    { t0: 4, f: [-1, 0] },
    { t0: 11, f: [0, 1] },
    { t0: 14, f: [0, -1] },
    { t0: 21, f: [1, 0] },
    { t0: 24, f: [-1, 0] },
  ];
  let ultima = -1;
  let mascaraAnterior = -1;
  for (let k = 0; s.time < 31; k++) {
    if (k % Math.round(0.05 / s.dt) === 0) {
      const p = pulsos.find((x) => s.time >= x.t0 && s.time < x.t0 + 0.1);
      const mascara = valvulasPara(p ? p.f[0] : 0, p ? p.f[1] : 0, 0, 0.5);
      r.lab!.ordenar(mascara, false);
      r.lab!.rueda = 0;
      if (mascara !== mascaraAnterior) espejo.orden(s.time, { mascara, rueda: 0 });
      mascaraAnterior = mascara;
    }
    r.step(1);
    const c = r.ultimas.get('/caza/pose_cenital');
    if (c && c.tipo === 'pose' && c.stamp !== ultima) {
      ultima = c.stamp;
      espejo.pose({ t: c.stamp, x: c.p![0], y: c.p![1], th: rumbo(c.q!) });
    }
  }
  r.dispose();
}

describe('espejo en vivo', () => {
  it('sigue al robot con las mismas órdenes; ajustado, se aparta menos que el nominal', async () => {
    const semilla = 8;
    const p = ajustar(await ensayoSimulado(semilla));
    const res: Record<string, number[]> = {};
    for (const [nombre, params] of [['nominal', null], ['ajustado', p]] as const) {
      const e = await Espejo.crear(params);
      await sesion(semilla, e);
      res[nombre] = e.finalesDeVentana().map((x) => x.error);
      expect(e.errores.length).toBeGreaterThan(25 * 30 * 0.9); // ~30 poses por segundo
      e.dispose();
    }
    const media = (x: number[]) => x.reduce((a, b) => a + b, 0) / x.length;
    console.log(`error al final de cada ventana de 10 s: nominal ${res.nominal.map((x) => (x * 100).toFixed(1)).join(', ')} cm · ajustado ${res.ajustado.map((x) => (x * 100).toFixed(1)).join(', ')} cm`);
    expect(res.ajustado.length).toBeGreaterThanOrEqual(2);
    // con el par de giro de cada par de válvulas identificado, el gemelo ajustado se aparta < 1,5 cm en 10 s
    expect(Math.max(...res.ajustado)).toBeLessThan(0.015);
    expect(media(res.ajustado)).toBeLessThan(media(res.nominal));
  }, 300000);
});
