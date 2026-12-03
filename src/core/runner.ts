// Bucle de simulación con sensores y publicación ROS 2, común al Web Worker (navegador) y al modo sin
// interfaz (Node). No depende del DOM ni de Three.js.
import { Sim } from './sim';
import { Rng } from './rng';
import { Imu, Lidar, MEMS_IMU, WheelOdometry } from './sensors';
import { diffDriveRoom, quadrupedBench } from './scenes';
import { encodeClock, encodeImu, encodeLaserScan, encodeOdometry, encodeTf, Tf, toTime, TYPES } from '../ros/msgs';

export const SCENES: Record<string, () => string> = {
  diferencial: () => diffDriveRoom(),
  cuadrupedo: () => quadrupedBench(),
};

/** Lo mínimo que necesita el bucle para publicar (lo cumplen RosBridge y los dobles de prueba). */
export interface Publisher {
  publish(topic: string, type: string, payload: Uint8Array, stampNs: bigint): Promise<boolean>;
}

const WHEEL_R = 0.05;
const TRACK = 0.28;
/** Si ROS deja de mandar /cmd_vel durante este tiempo (simulado), el robot se para. */
const CMD_TIMEOUT = 0.5;

/** Marcos fijos del robot respecto a base_link (los mismos sites que la escena). Cuaterniones x, y, z, w. */
const STATIC_FRAMES: { child: string; p: number[]; q: number[] }[] = [
  // proyección de base_link en el suelo (REP-105): la usan el collision_monitor y otros nodos de Nav2
  { child: 'base_footprint', p: [0, 0, -0.06], q: [0, 0, 0, 1] },
  { child: 'laser', p: [0.05, 0, 0.07], q: [0, 0, 0, 1] },
  { child: 'imu_link', p: [0, 0, 0.02], q: [0, 0, 0, 1] },
  { child: 'camera_link', p: [0.15, 0, 0.03], q: [0, 0, 0, 1] },
  // marco óptico: z adelante, x a la derecha, y hacia abajo
  { child: 'camera_optical', p: [0.15, 0, 0.03], q: [-0.5, 0.5, -0.5, 0.5] },
];

const ns = (t: number) => BigInt(Math.round(t * 1e9));

export class SimRunner {
  twist = { v: 0, w: 0 };
  lastScan: Float32Array | null = null;
  ros: Publisher | null = null;
  private lastCmd = -Infinity;
  private cmdFromRos = false;

  private constructor(
    readonly sim: Sim,
    readonly scene: string,
    private readonly imu: Imu | null,
    private readonly lidar: Lidar | null,
    private readonly odom: WheelOdometry | null,
  ) {}

  static async create(scene: string, seed = 1): Promise<SimRunner> {
    const sim = await Sim.fromXml(SCENES[scene]());
    const rng = new Rng(seed);
    const imu = sim.sensors.has('giro') ? new Imu({ gyro: 'giro', accel: 'acel', rate: 200, ...MEMS_IMU }, rng) : null;
    const lidar = sim.sites.has('lidar')
      ? new Lidar({ site: 'lidar', body: 'robot', rate: 10, beams: 360, fov: 2 * Math.PI, layers: [0], rangeMin: 0.08, rangeMax: 12, sigma: 0.01, dropout: 0.02, resolution: 0.001 }, rng.fork('lidar'))
      : null;
    const odom = sim.sensors.has('vel_izq')
      ? new WheelOdometry({ left: 'vel_izq', right: 'vel_der', radius: WHEEL_R, track: TRACK, rate: 50, scaleL: 1.01, scaleR: 0.99, slipSigma: 0.02 }, rng.fork('odom'))
      : null;
    return new SimRunner(sim, scene, imu, lidar, odom);
  }

  /** Mando desde el teclado o la interfaz. */
  setTwist(v: number, w: number) {
    this.twist = { v, w };
    this.cmdFromRos = false;
  }

  /** Mando desde ROS (/cmd_vel): caduca si deja de llegar. */
  setRosTwist(v: number, w: number) {
    this.twist = { v, w };
    this.cmdFromRos = true;
    this.lastCmd = this.sim.time;
  }

  private publish(topic: string, type: string, payload: Uint8Array, t: number) {
    if (this.ros) void this.ros.publish(topic, type, payload, ns(t));
  }

  /** Avanza n pasos de física, con sensores y publicación. */
  step(n: number) {
    const s = this.sim;
    for (let k = 0; k < n; k++) {
      if (this.cmdFromRos && s.time - this.lastCmd > CMD_TIMEOUT) this.twist = { v: 0, w: 0 };
      if (s.actuators.has('motor_izq')) {
        s.setCtrl('motor_izq', (this.twist.v - (this.twist.w * TRACK) / 2) / WHEEL_R);
        s.setCtrl('motor_der', (this.twist.v + (this.twist.w * TRACK) / 2) / WHEEL_R);
      }
      s.step();
      const im = this.imu?.poll(s);
      if (im) this.publish('/imu', TYPES.Imu, encodeImu({ stamp: toTime(im.stamp), frame: 'imu_link', gyro: im.value.gyro, accel: im.value.accel, gyroCov: 1e-6, accelCov: 1e-4 }), im.stamp);
      const sc = this.lidar?.poll(s);
      if (sc) {
        this.lastScan = sc.value.ranges;
        this.publish('/scan', TYPES.LaserScan, encodeLaserScan({ stamp: toTime(sc.stamp), frame: 'laser', angleMin: sc.value.angleMin, angleInc: sc.value.angleInc, ranges: sc.value.ranges, rangeMin: 0.08, rangeMax: 12, scanTime: 0.1 }), sc.stamp);
      }
      const od = this.odom?.poll(s);
      if (od) {
        const st = toTime(od.stamp);
        const q = [0, 0, Math.sin(od.value.th / 2), Math.cos(od.value.th / 2)];
        this.publish('/odom', TYPES.Odometry, encodeOdometry({ stamp: st, frame: 'odom', child: 'base_link', p: [od.value.x, od.value.y, 0], q, v: [od.value.v, 0, 0], w: [0, 0, od.value.w], poseVar: 0.01, twistVar: 0.001 }), od.stamp);
        // odom → base_link y los marcos fijos de los sensores, en el mismo mensaje
        const tfs: Tf[] = [{ stamp: st, parent: 'odom', child: 'base_link', p: [od.value.x, od.value.y, 0], q }, ...STATIC_FRAMES.map((f) => ({ stamp: st, parent: 'base_link', child: f.child, p: f.p, q: f.q }))];
        this.publish('/tf', TYPES.TFMessage, encodeTf(tfs), od.stamp);
      }
      if (Math.round(s.time / s.dt) % 10 === 0) this.publish('/clock', TYPES.Clock, encodeClock(toTime(s.time)), s.time);
    }
  }

  dispose() {
    this.sim.dispose();
  }
}
