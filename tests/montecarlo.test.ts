// Hito 8: episodios de acople sin ROS, aleatorización de dominio y repetibilidad (base de Monte Carlo y RL).
import { describe, expect, it } from 'vitest';
import { correrEpisodio } from '../src/control/episodio';
import { informeHtml } from '../src/control/informe';
import { aleatorizar, RANGOS } from '../src/core/aleatorizacion';
import { Rng } from '../src/core/rng';
import { SimRunner } from '../src/core/runner';

describe('episodios de acople', () => {
  it('el guiado acopla en la mesa sin aleatorizar (el mismo resultado que acoplar.py)', async () => {
    const r = await correrEpisodio({ escena: 'mesa_rpo', semilla: 1, rangos: null, limite: 60 });
    expect(r.acoplado).toBe(true);
    expect(r.t).toBeLessThan(40);
    expect(r.vRel).toBeLessThan(0.05);
  });

  it('la misma semilla da el mismo episodio bit a bit; otra, otro mundo', async () => {
    const a = await correrEpisodio({ escena: 'mesa_rpo', semilla: 7, limite: 10 });
    const b = await correrEpisodio({ escena: 'mesa_rpo', semilla: 7, limite: 10 });
    const c = await correrEpisodio({ escena: 'mesa_rpo', semilla: 8, limite: 10 });
    expect(a.huella).toBe(b.huella);
    expect(a.mundo).toEqual(b.mundo);
    expect(c.huella).not.toBe(a.huella);
    expect(c.mundo.masa).not.toBe(a.mundo.masa);
  });

  it('la aleatorización cambia lo que dice y nada más', async () => {
    const r = await SimRunner.create('mesa_rpo', 1);
    const m0 = r.lab!.masaCaza;
    const gear = r.sim.model.actuator_gear as Float64Array;
    const id = r.sim.actuators.get('valvula_3')!;
    const g0 = gear[6 * id + 2];
    const mundo = aleatorizar(r, new Rng(5), RANGOS.mesa_rpo);
    const caza = r.sim.bodies.get('caza')!;
    // la masa del caza (sin rueda ni sonda) escala con el factor; la del subárbol, en proporción
    expect(r.lab!.masaCaza).toBeCloseTo(m0 + (mundo.masa - 1) * (r.sim.model.body_mass as Float64Array)[caza] / mundo.masa, 9);
    expect(gear[6 * id + 2] / g0).toBeCloseTo(mundo.empuje_3, 12);
    expect(r.lab!.camara.latencia).toBe(mundo.latenciaCamara);
    // el caza empieza donde dice la semilla
    const p = r.sim.bodyPose('caza').p;
    expect(p[0]).toBeCloseTo(mundo.x, 9);
    expect(p[1]).toBeCloseTo(mundo.y, 9);
    for (const [k, v] of Object.entries(mundo)) {
      if (k.startsWith('empuje')) expect(v).toBeGreaterThanOrEqual(0.85);
      if (k === 'latenciaCamara') expect(v).toBeLessThanOrEqual(0.08);
    }
    r.dispose();
  });

  it('el informe resume la campaña y da el comando para repetir cada fallo', async () => {
    const rs = [await correrEpisodio({ escena: 'mesa_rpo', semilla: 1, rangos: null, limite: 60 }), await correrEpisodio({ escena: 'mesa_rpo', semilla: 2, limite: 1 })];
    const html = informeHtml(rs, { escena: 'mesa_rpo', fecha: 'hoy', segundos: 1, hilos: 1, limite: 60 });
    expect(html).toContain('50,0 %');
    expect(html).toContain('--semilla 2 --n 1');
    expect(html).toContain('<svg');
  });
});
