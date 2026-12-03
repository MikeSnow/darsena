// Hito 10: grabación MCAP (formato de rosbag2 con almacenamiento MCAP, para Foxglove y `ros2 bag`).
import { describe, expect, it } from 'vitest';
import { GrabadorMcap, leerMcap, nombreRos } from '../src/ros/mcap';
import { encodeClock, encodeImu, TYPES } from '../src/ros/msgs';
import definiciones from '../src/ros/definiciones.json';
import { SimRunner } from '../src/core/runner';

describe('MCAP', () => {
  it('todos los tipos que publica Dársena tienen su definición ros2msg', () => {
    for (const t of Object.values(TYPES)) expect(definiciones, nombreRos(t)).toHaveProperty([nombreRos(t)]);
  });

  it('cabecera, un esquema y un canal por tipo y topic, los mensajes con su instante, fin de datos, pie y magia', () => {
    const g = new GrabadorMcap();
    g.escribir('/clock', TYPES.Clock, encodeClock({ sec: 1, nanosec: 0 }), 1_000_000_000n);
    g.escribir('/clock', TYPES.Clock, encodeClock({ sec: 2, nanosec: 0 }), 2_000_000_000n);
    g.escribir('/imu', TYPES.Imu, encodeImu({ stamp: { sec: 2, nanosec: 0 }, frame: 'imu_link', gyro: [0, 0, 0], accel: [0, 0, 9.8], gyroCov: 0, accelCov: 0 }), 2_000_000_000n);
    const b = g.cerrar();
    expect(Array.from(b.subarray(0, 8))).toEqual([0x89, 0x4d, 0x43, 0x41, 0x50, 0x30, 0x0d, 0x0a]);
    expect(Array.from(b.subarray(b.length - 8))).toEqual([0x89, 0x4d, 0x43, 0x41, 0x50, 0x30, 0x0d, 0x0a]);
    const ops = leerMcap(b).map((r) => r.op);
    expect(ops).toEqual([0x01, 0x03, 0x04, 0x05, 0x05, 0x03, 0x04, 0x05, 0x0f, 0x02]);
    const esquema = new TextDecoder().decode(leerMcap(b)[1].cuerpo);
    expect(esquema).toContain('rosgraph_msgs/msg/Clock');
    expect(esquema).toContain('ros2msg');
    // el segundo /clock: secuencia 2 e instante 2 s
    const m = leerMcap(b)[4].cuerpo;
    const dv = new DataView(m.buffer, m.byteOffset);
    expect(dv.getUint16(0, true)).toBe(1);
    expect(dv.getUint32(2, true)).toBe(2);
    expect(dv.getBigUint64(6, true)).toBe(2_000_000_000n);
  });

  it('una simulación grabada: todos sus topics, sin tipos sin definición', async () => {
    const r = await SimRunner.create('diferencial', 1);
    const g = new GrabadorMcap();
    r.ros = { publish: async (topic, type, cdr, stamp) => (g.escribir(topic, type, cdr, stamp), true) };
    r.step(500);
    expect(g.sinDefinicion.size).toBe(0);
    expect([...g.cuentas.keys()].sort()).toEqual(['/clock', '/gps/fix', '/imu', '/odom', '/scan', '/tf']);
    r.dispose();
  });
});
