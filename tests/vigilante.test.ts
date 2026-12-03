// Hito 17: el vigilante avisa de penetraciones y de inestabilidades (y no de lo normal).
import { describe, expect, it } from 'vitest';
import { Sim } from '../src/core/sim';
import { SimRunner } from '../src/core/runner';
import { Vigilante } from '../src/core/vigilante';
import { asegurarModelo } from '../src/modelos/descarga';

describe('vigilante', () => {
  it('sin avisos en escenas normales', async () => {
    for (const e of ['diferencial', 'brazo', 'mesa_rpo', 'cuadrupedo']) {
      const r = await SimRunner.create(e, 1);
      r.step(2500);
      expect(r.vigilante.avisos, e).toEqual([]);
      r.dispose();
    }
  });

  it('sin avisos con un UR5e moviéndose por orden: la energía la ponen sus motores', async () => {
    await asegurarModelo('ur5e');
    const r = await SimRunner.create('modelo:ur5e', 1);
    const brazo = ['shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint', 'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint'];
    for (const q of [[0.6, -1.2, 1.3, -1.7, -1.5708, 0.3], [-0.5, -1.8, 1.9, -1.6, -1.5708, -0.4], [0, -1.5708, 1.5708, -1.5708, -1.5708, 0]]) {
      r.setJointCommands(brazo, q);
      r.step(1500);
    }
    expect(r.vigilante.avisos).toEqual([]);
    r.dispose();
  }, 120000);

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

  it('avisa de una energía que crece sin parar (un controlador desbocado)', async () => {
    // fuerza = +2·q̇ (amortiguamiento negativo): la velocidad crece como e^(20·t) y la energía cinética, ×55 cada 0,1 s
    const s = await Sim.fromXml(`<mujoco><option timestep="0.002"/><worldbody>
      <body name="masa"><joint name="j" type="slide" axis="1 0 0"/><geom type="sphere" size="0.05" mass="0.1" contype="0" conaffinity="0"/></body>
      </worldbody></mujoco>`);
    s.qvel[0] = 0.001;
    const v = new Vigilante(s);
    const qfrc = (s.data as unknown as { qfrc_applied: Float64Array }).qfrc_applied;
    for (let k = 0; k < 400; k++) {
      qfrc[0] = 2 * s.qvel[0];
      s.step(1);
      v.revisar();
    }
    const a = v.avisos.find((x) => x.tipo === 'energia');
    expect(a, JSON.stringify(v.avisos)).toBeDefined();
    console.log(`aviso a los ${a!.t.toFixed(1)} s: ${a!.mensaje}`);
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
