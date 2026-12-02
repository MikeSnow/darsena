// Mensajes ROS 2 en CDR, claves de rmw_zenoh, grabación y repetición.
import { describe, expect, it } from 'vitest';
import { CdrWriter } from '../src/ros/cdr';
import { decodeClock, decodeTwist, encodeClock, encodeImu, encodeTf, encodeTwist, toTime, TYPES } from '../src/ros/msgs';
import { attachment, dataKey, livelinessKey, parseLiveliness, TypeHashes } from '../src/ros/rmwZenoh';
import { Sim } from '../src/core/sim';
import { quadrupedBench } from '../src/core/scenes';
import { Recorder, replay } from '../src/core/record';

describe('CDR', () => {
  it('Clock: cabecera + int32 + uint32 (bytes exactos)', () => {
    expect(Array.from(encodeClock({ sec: 2, nanosec: 500 }))).toEqual([0, 1, 0, 0, 2, 0, 0, 0, 0xf4, 1, 0, 0]);
    expect(decodeClock(encodeClock({ sec: 7, nanosec: 123 }))).toEqual({ sec: 7, nanosec: 123 });
  });
  it('string: longitud con NUL y alineación de 8 para el double siguiente', () => {
    const b = new CdrWriter().str('ab').f64(1).bytes();
    // 4 cabecera | 3,0,0,0 | 'a','b',0 | relleno hasta múltiplo de 8 (contado desde el byte 4) | double
    expect(b.length).toBe(4 + 4 + 3 + 1 + 8);
    expect(Array.from(b.slice(4, 11))).toEqual([3, 0, 0, 0, 97, 98, 0]);
  });
  it('Twist ida y vuelta; Imu con el tamaño esperado', () => {
    const t = { linear: [0.5, 0, 0], angular: [0, 0, -0.3] };
    expect(decodeTwist(encodeTwist(t))).toEqual(t);
    const imu = encodeImu({ stamp: toTime(1.25), frame: 'imu', gyro: [0, 0, 1], accel: [0, 0, 9.81], gyroCov: 1e-6, accelCov: 1e-4 });
    // cabecera(4) + stamp(8) + 'imu'(4+4) = 20 bytes; el double siguiente ya está alineado (16 contando desde el byte 4)
    expect(imu.length).toBe(20 + 37 * 8);
    const tf = encodeTf([{ stamp: toTime(0), parent: 'odom', child: 'base_link', p: [1, 2, 3], q: [0, 0, 0, 1] }]);
    expect(tf.length).toBeGreaterThan(4 + 4 + 8 + 9 + 14 + 56);
  });
  it('toTime separa segundos y nanosegundos sin pasarse', () => {
    expect(toTime(3.9999999999)).toEqual({ sec: 3, nanosec: 999_999_999 });
    expect(toTime(12.5)).toEqual({ sec: 12, nanosec: 500_000_000 });
  });
});

describe('rmw_zenoh', () => {
  const hash = 'RIHS01_' + 'a'.repeat(64);
  it('clave de datos: dominio/topic/tipo/hash', () => {
    expect(dataKey(0, '/clock', TYPES.Clock, hash)).toBe(`0/clock/rosgraph_msgs::msg::dds_::Clock_/${hash}`);
    expect(dataKey(3, '/robot1/imu', TYPES.Imu, hash)).toBe(`3/robot1/imu/sensor_msgs::msg::dds_::Imu_/${hash}`);
  });
  it('presencia: ida y vuelta, y aprendizaje del hash', () => {
    const key = livelinessKey({ domain: 0, zid: 'abc', nodeId: 1, entityId: 7, kind: 'MS', node: 'amcl', namespace: '/', topic: '/clock', type: TYPES.Clock, hash });
    const l = parseLiveliness(key)!;
    expect(l).toMatchObject({ domain: 0, kind: 'MS', node: 'amcl', topic: '/clock', type: TYPES.Clock, hash });
    const h = new TypeHashes();
    h.learn(l);
    expect(h.get(TYPES.Clock)).toBe(hash);
    h.learn({ ...l, hash: 'basura' });
    expect(h.get(TYPES.Clock)).toBe(hash);
  });
  it('adjunto: secuencia, sello de tiempo y GID', () => {
    const a = attachment(5n, 1_000_000_000n, new Uint8Array(16).fill(9));
    expect(a.length).toBe(33);
    expect(new DataView(a.buffer).getBigInt64(0, true)).toBe(5n);
    expect(a[16]).toBe(16);
  });
});

describe('grabación', () => {
  it('repetir una grabación reproduce todas las huellas y detecta un cambio mínimo', async () => {
    const sim = await Sim.fromXml(quadrupedBench());
    const rec = new Recorder(sim, quadrupedBench(), 1, 250);
    for (let k = 0; k < 1500; k++) {
      for (let i = 0; i < sim.nu; i++) sim.ctrl[i] = Math.sin(0.01 * k * (i + 1));
      rec.beforeStep();
      sim.step();
      rec.afterStep();
    }
    const r = rec.finish();
    expect(r.checkpoints.length).toBe(6);
    const out = await replay(r);
    expect(out.divergedAt).toBeNull();
    expect(out.sim.hash()).toBe(sim.hash());
    const bad = { ...r, ctrl: r.ctrl.map((c, i) => (i === 800 ? c + 1e-9 : c)) };
    expect((await replay(bad)).divergedAt).not.toBeNull();
  });
});
