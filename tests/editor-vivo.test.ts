// Editor de la página: cambios en la simulación en marcha sin recompilar (mover elementos, articulaciones), postura
// inicial guardada en el escenario, reasignación de topics y exportación en .zip.
import { describe, expect, it, beforeAll } from 'vitest';
import { SimRunner } from '../src/core/runner';
import { elementosDeGeoms } from '../src/escenarios/elementos';
import { Recolocador } from '../src/escenarios/mover';
import { asegurarModelo } from '../src/modelos/descarga';
import { validarEscenario, type EscenarioV2 } from '../src/escenarios/escenario';
import { crc32, zip } from '../src/view/zip';

const escenario = (): EscenarioV2 => ({
  version: 2,
  nombre: 'editor en vivo',
  categoria: 'terrestre',
  mundo: {
    tipo: 'terrestre',
    objetos: [
      { nombre: 'fija', tipo: 'box', tamano: [0.1, 0.1, 0.1], pos: [1, 0, 0.1] },
      { nombre: 'libre', tipo: 'sphere', tamano: [0.05], pos: [0, 1, 0.05], masa: 0.2 },
    ],
  },
  modelos: [{ id: 'ur5e', pos: [0, 0, 0] }],
});

describe('editor en vivo', () => {
  beforeAll(async () => {
    await asegurarModelo('ur5e');
  }, 300000);

  it('mueve objetos fijos, libres y un modelo sin recompilar', async () => {
    const e = escenario();
    const r = await SimRunner.create(e, 1);
    const rec = new Recolocador(r.sim, elementosDeGeoms(r, e), e);
    const s = r.sim;
    // objeto fijo (geom del mundo): a (2, 1, 0.3) girado 90° en z
    expect(rec.mover('o0', [2, 1, 0.3], [0, 0, Math.PI / 2])).toBe(true);
    const g = s.geoms.get('fija')!;
    const xpos = s.data.geom_xpos as Float64Array;
    expect([xpos[3 * g], xpos[3 * g + 1], xpos[3 * g + 2]].map((x) => +x.toFixed(6))).toEqual([2, 1, 0.3]);
    // objeto libre (qpos)
    rec.mover('o1', [-1, -1, 0.5], [0, 0, 0]);
    expect(Array.from(s.bodyPose('libre_cuerpo').p).map((x) => +x.toFixed(6))).toEqual([-1, -1, 0.5]);
    // el UR5e (base fija): todo el brazo se desplaza lo mismo
    const antes = s.bodyPose('wrist_3_link').p;
    rec.mover('m0', [0.5, 0, 0.2], [0, 0, 0]);
    const despues = s.bodyPose('wrist_3_link').p;
    [0.5, 0, 0.2].forEach((d, i) => expect(despues[i] - antes[i]).toBeCloseTo(d, 6));
    // y la física sigue sin valores raros
    r.step(200);
    expect(Array.from(s.qpos).every(Number.isFinite)).toBe(true);
    r.dispose();
  }, 120000);

  it('articulaciones: valor y consigna del servo; la postura del escenario se aplica al cargar', async () => {
    const e = escenario();
    const r = await SimRunner.create(e, 1);
    const rec = new Recolocador(r.sim, elementosDeGeoms(r, e), e);
    const arts = rec.articulaciones();
    const codo = arts.find((a) => a.nombre === 'elbow_joint')!;
    expect(codo.clave).toBe('m0');
    expect(codo.tipo).toBe('giro');
    expect(codo.max).toBeGreaterThan(codo.min);
    rec.fijarArticulacion('elbow_joint', 0.8);
    r.step(500); // 1 s: el servo de posición la mantiene
    expect(r.sim.joint('elbow_joint').q).toBeCloseTo(0.8, 2);
    r.dispose();

    const e2 = escenario();
    e2.modelos![0].postura = { elbow_joint: 1.1, shoulder_lift_joint: -0.6 };
    expect(validarEscenario(e2)).toEqual([]);
    const r2 = await SimRunner.create(e2, 1);
    expect(r2.sim.joint('elbow_joint').q).toBeCloseTo(1.1, 6);
    r2.step(500);
    expect(r2.sim.joint('shoulder_lift_joint').q).toBeCloseTo(-0.6, 2);
    r2.dispose();
  }, 120000);

  it('reasignación de topics: validada en el escenario', () => {
    const e = escenario();
    e.ros = { remap: { '/joint_commands': '/ur/joint_commands' } };
    expect(validarEscenario(e)).toEqual([]);
    e.ros = { remap: { '/joint_commands': 'sin barra' } };
    expect(validarEscenario(e).some((x) => x.startsWith('ros.remap'))).toBe(true);
  });

  it('zip: CRC-32 de referencia y estructura', () => {
    expect(crc32(new TextEncoder().encode('123456789'))).toBe(0xcbf43926);
    const z = zip([['a.txt', 'hola'], ['dir/b.bin', new Uint8Array([1, 2, 3])]]);
    const dv = new DataView(z.buffer);
    expect(dv.getUint32(0, true)).toBe(0x04034b50);
    expect(dv.getUint32(z.length - 22, true)).toBe(0x06054b50);
    expect(dv.getUint16(z.length - 22 + 10, true)).toBe(2);
  });

  it('topics: lo que entra en una escena y su frecuencia publicada', async () => {
    const e = escenario();
    const r = await SimRunner.create(e, 1);
    r.step(1000);
    expect(r.entradas().map((x) => x.nombre)).toContain('/joint_commands');
    expect(r.fallosAplicables()).toBeNull();
    const js = r.resumenTopics().find((t) => t.nombre === '/joint_states');
    expect(js?.hz).toBeGreaterThanOrEqual(99);
    r.dispose();
  }, 120000);
});
