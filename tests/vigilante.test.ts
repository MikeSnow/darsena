// Hito 17: el vigilante avisa de penetraciones y de inestabilidades (y no de lo normal).
import { describe, expect, it } from 'vitest';
import { Sim } from '../src/core/sim';
import { SimRunner } from '../src/core/runner';
import { Vigilante } from '../src/core/vigilante';

describe('vigilante', () => {
  it('sin avisos en escenas normales', async () => {
    for (const e of ['diferencial', 'brazo', 'mesa_rpo']) {
      const r = await SimRunner.create(e, 1);
      r.step(2500);
      expect(r.vigilante.avisos, e).toEqual([]);
      r.dispose();
    }
  });

  it('avisa de una caja que se hunde en un suelo demasiado blando', async () => {
    const s = await Sim.fromXml(`<mujoco><option timestep="0.002"/><worldbody>
      <geom name="suelo" type="plane" size="2 2 0.1" solref="0.3 1" solimp="0.1 0.3 0.05" priority="1"/>
      <body name="caja" pos="0 0 0.1"><freejoint/><geom type="box" size="0.1 0.1 0.1" mass="50"/></body></worldbody></mujoco>`);
    const v = new Vigilante(s);
    for (let k = 0; k < 1500; k++) {
      s.step(1);
      v.revisar();
    }
    expect(v.avisos.some((a) => a.tipo === 'penetracion' && a.mensaje.includes('caja'))).toBe(true);
    s.dispose();
  });

  it('avisa de una inestabilidad (energía que se dispara)', async () => {
    // un muelle muy rígido con un paso demasiado largo para él: Euler explícito y diverge
    const s = await Sim.fromXml(`<mujoco><option timestep="0.01" integrator="Euler"/><worldbody>
      <body name="masa"><joint name="j" type="slide" axis="1 0 0" stiffness="200000" damping="0"/><geom type="sphere" size="0.05" mass="0.1" contype="0" conaffinity="0"/></body>
      </worldbody></mujoco>`);
    s.qpos[0] = 0.01;
    const v = new Vigilante(s);
    for (let k = 0; k < 500; k++) {
      s.step(1);
      v.revisar();
    }
    expect(v.avisos.some((a) => a.tipo === 'energia' || a.tipo === 'no_finito')).toBe(true);
    s.dispose();
  });
});
