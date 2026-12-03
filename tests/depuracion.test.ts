// Hito 17: las capas de depuración dicen la verdad física (caja de inercia, centro de masa, fuerzas de contacto).
import { describe, expect, it } from 'vitest';
import { Sim } from '../src/core/sim';
import { cajaInercia, datosDepuracion } from '../src/core/depuracion';

const TODAS = { marcos: true, cdm: true, inercias: true, contactos: true };

describe('depuración', () => {
  it('la caja de inercia de una caja maciza es la propia caja', () => {
    const [a, b, c, m] = [0.3, 0.2, 0.1, 5];
    const I = [(m * (4 * b * b + 4 * c * c)) / 12, (m * (4 * a * a + 4 * c * c)) / 12, (m * (4 * a * a + 4 * b * b)) / 12];
    cajaInercia(m, I).forEach((x, i) => expect(x).toBeCloseTo([a, b, c][i], 9));
  });

  it('una caja apoyada: centro de masa, inercia y contactos que suman su peso', async () => {
    const s = await Sim.fromXml(`<mujoco><option timestep="0.002"/><worldbody>
      <geom type="plane" size="2 2 0.1"/>
      <body name="caja" pos="0.5 -0.2 0.1" euler="0 0 30"><freejoint/><geom type="box" size="0.2 0.1 0.1" mass="4"/></body>
      <body name="bola" pos="-0.5 0 0.5"><freejoint/><geom type="sphere" size="0.05" mass="1"/></body></worldbody></mujoco>`);
    for (let k = 0; k < 1500; k++) s.step(1); // 3 s: la bola ya ha caído y todo está quieto
    const d = datosDepuracion(s, TODAS);
    expect(d.marcos.map((x) => x.nombre)).toEqual(['caja', 'bola']);
    const caja = d.inercias.find((x) => x.nombre === 'caja')!;
    // los semilados de la caja (en el orden de sus ejes principales, que MuJoCo puede permutar)
    [...caja.semilados].sort((p, q) => p - q).forEach((x, i) => expect(x).toBeCloseTo([0.1, 0.1, 0.2][i], 6));
    // centro de masa total: media ponderada de los dos
    const pc = d.cdm.find((x) => x.nombre === 'caja')!.p;
    const pb = d.cdm.find((x) => x.nombre === 'bola')!.p;
    [0, 1, 2].forEach((i) => expect(d.total!.p[i]).toBeCloseTo((4 * pc[i] + pb[i]) / 5, 9));
    expect(d.total!.masa).toBeCloseTo(5, 9);
    // las fuerzas normales de contacto equilibran el peso total (5 kg · 9,81)
    const suma = d.contactos.reduce((a, c) => a + c.fuerza * Math.abs(c.n[2]), 0);
    expect(suma).toBeCloseTo(5 * 9.81, 1);
    console.log(`contactos: ${d.contactos.length}, suma de fuerzas normales ${suma.toFixed(3)} N (peso ${(5 * 9.81).toFixed(3)} N)`);
    s.dispose();
  });
});
