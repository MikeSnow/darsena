// Hito 14: escenarios v2. Las escenas predefinidas convertidas a escenarios dan la misma simulación (misma huella),
// la validación explica los errores y un escenario con modelos, mesa y cámara se construye y corre.
import { describe, expect, it } from 'vitest';
import { readFileSync } from 'node:fs';
import { SimRunner, SCENES } from '../src/core/runner';
import { construirEscena, validarEscenario, type EscenarioV2 } from '../src/escenarios/escenario';
import { correrEscenario } from '../src/control/escenario';

describe('escenarios v2', () => {
  for (const n of Object.keys(SCENES))
    it(`escena ${n} como escenario v2: misma huella`, async () => {
      const e = JSON.parse(readFileSync(`escenarios/escena-${n}.json`, 'utf8')) as EscenarioV2;
      const a = await SimRunner.create(n, 3);
      const b = await SimRunner.create(e, 3);
      a.step(300);
      b.step(300);
      expect(b.sim.hash()).toBe(a.sim.hash());
      a.dispose();
      b.dispose();
    });

  it('la validación da mensajes con la ruta del error', () => {
    const errores = validarEscenario(
      { version: 2, nombre: '', categoria: 'luna', mundo: { tipo: 'predefinido', escena: 'no_existe' }, modelos: [{ id: 'ur5e', pos: [0, 0] }, { id: 'zzz' }], sensores: [{ tipo: 'd435' }] },
      { modelos: ['ur5e'], sensores: ['d435'] },
    );
    expect(errores).toEqual([
      'nombre: falta (un texto)',
      'categoria: terrestre, espacio o mesa',
      expect.stringMatching(/^mundo.escena: «no_existe» no existe/),
      'modelos[0].pos: tres números [x, y, z]',
      'modelos[1].id: «zzz» no está en la biblioteca',
      'sensores[0].pos: tres números [x, y, z]',
    ]);
  });

  it('UR5e sobre una mesa con una D435 mirándolo: se construye, corre y se queda quieto', async () => {
    const e: EscenarioV2 = {
      version: 2,
      nombre: 'UR5e en la mesa',
      categoria: 'terrestre',
      mundo: { tipo: 'terrestre' },
      modelos: [{ id: 'mesa_trabajo' }, { id: 'ur5e', pos: [0, 0, 0.75] }],
      sensores: [{ tipo: 'd435', pos: [1.2, 0, 1.4], rpy: [0, 0.5, Math.PI] }],
      duracion: 3,
      exito: { quieto: true },
    };
    expect(validarEscenario(e)).toEqual([]);
    const c = await construirEscena(e);
    expect(c.xml).toContain('<site name="rgbd"/>');
    const r = await correrEscenario(e);
    expect(r.ok, r.motivo).toBe(true);
  });
});

describe('recarga en caliente', () => {
  it('el desfase adelanta los sellos de la cabecera, de /clock y de cada transformada', async () => {
    const { desfasarSello } = await import('../src/ros/desfase');
    const { encodeImu, encodeClock, encodeTf, TYPES } = await import('../src/ros/msgs');
    const { leerCabecera, marcosDeTf } = await import('../src/sensores/contrato');
    const imu = encodeImu({ stamp: { sec: 1, nanosec: 900_000_000 }, frame: 'imu_link', gyro: [0, 0, 0], accel: [0, 0, 9.8], gyroCov: 0, accelCov: 0 });
    const d = desfasarSello(TYPES.Imu, imu, 10.25);
    const v = new DataView(d.buffer);
    expect([v.getInt32(4, true), v.getUint32(8, true)]).toEqual([12, 150_000_000]);
    expect(leerCabecera(d).frame_id).toBe('imu_link');
    expect(leerCabecera(imu).sec).toBe(1); // el original no se toca
    const c = new DataView(desfasarSello(TYPES.Clock, encodeClock({ sec: 0, nanosec: 0 }), 5).buffer);
    expect(c.getInt32(4, true)).toBe(5);
    const tf = encodeTf([
      { stamp: { sec: 2, nanosec: 0 }, parent: 'odom', child: 'base_link', p: [1, 2, 3], q: [0, 0, 0, 1] },
      { stamp: { sec: 2, nanosec: 0 }, parent: 'base_link', child: 'laser_largo_de_verdad', p: [0, 0, 0], q: [0, 0, 0, 1] },
    ]);
    const tf2 = desfasarSello(TYPES.TFMessage, tf, 3);
    expect(marcosDeTf(tf2)).toEqual(['odom', 'base_link', 'laser_largo_de_verdad']);
    // solo cambian los dos sellos (1 byte de cada segundo: 2 → 5); traslaciones y rotaciones, intactas
    const distintos = [...tf2].map((x, i) => (x !== tf[i] ? i : -1)).filter((i) => i >= 0);
    expect(distintos.length).toBe(2);
    for (const i of distintos) expect([tf[i], tf2[i]]).toEqual([2, 5]);
    expect(desfasarSello(TYPES.Bool, new Uint8Array([0, 1, 0, 0, 1]), 3)).toEqual(new Uint8Array([0, 1, 0, 0, 1]));
  });

  it('cambiar el escenario con el robot en marcha: reloj, pose, velocidad y odometría siguen', async () => {
    const { traspasar } = await import('../src/escenarios/recarga');
    const a = await SimRunner.create('diferencial', 1);
    a.setRosCommand({ v: [0.3, 0, 0], w: 0.2 });
    for (let k = 0; k < 1500; k++) {
      if (k % 25 === 0) a.setRosCommand({ v: [0.3, 0, 0], w: 0.2 });
      a.step(1);
    }
    const qa = a.sim.joints.get('base')!;
    const estado = Array.from(a.sim.qpos.subarray(qa.qpos, (qa.qpos) + 7));
    const odom = a.vehicle!.estadoOdometria!();
    // el mismo mundo con una caja más
    const e: EscenarioV2 = { version: 2, nombre: 'diferencial con caja', categoria: 'terrestre', mundo: { tipo: 'predefinido', escena: 'diferencial' }, sensores: [], modelos: [] };
    const b = await SimRunner.create({ ...e, sensores: [{ tipo: 'bmi088', pos: [2, -1.5, 0.3] }] }, 1);
    const t = traspasar(a, b);
    expect(t.relojBase).toBeCloseTo(3, 9);
    expect(t.odometria).toBe(true);
    expect(t.articulaciones).toContain('base');
    const qb = b.sim.joints.get('base')!;
    expect(Array.from(b.sim.qpos.subarray(qb.qpos, (qb.qpos) + 7))).toEqual(estado);
    expect(b.vehicle!.estadoOdometria!()).toEqual(odom);
    expect(Math.hypot(b.sim.qvel[0], b.sim.qvel[1])).toBeGreaterThan(0.2); // sigue moviéndose
    // y lo que publica después lleva el reloj de antes
    const { conDesfase } = await import('../src/ros/desfase');
    let clock = -1;
    b.ros = conDesfase({ publish: (topic: string, _t: string, p: Uint8Array) => ((clock = topic === '/clock' ? new DataView(p.buffer).getInt32(4, true) + new DataView(p.buffer).getUint32(8, true) / 1e9 : clock), Promise.resolve(true)) }, () => b.relojBase);
    b.step(50);
    expect(clock).toBeGreaterThanOrEqual(3);
    a.dispose();
    b.dispose();
  });
});

describe('ángulos', () => {
  it('rpy como en URDF: yaw π y pitch positivo miran hacia −x y hacia abajo', async () => {
    const { rpyAQuat } = await import('../src/modelos/biblioteca');
    const [w, x, y, z] = rpyAQuat([0, 0.45, Math.PI]).split(' ').map(Number);
    // eje x del cuerpo en el mundo: primera columna de la matriz del cuaternión
    const ex = [1 - 2 * (y * y + z * z), 2 * (x * y + w * z), 2 * (x * z - w * y)];
    expect(ex[0]).toBeCloseTo(-Math.cos(0.45), 5);
    expect(ex[1]).toBeCloseTo(0, 5);
    expect(ex[2]).toBeCloseTo(-Math.sin(0.45), 5);
  });
});
