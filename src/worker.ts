// Web Worker de simulación: física con paso fijo, sensores y puente ROS 2. La vista solo recibe poses.
import { Sim } from './core/sim';
import { Rng } from './core/rng';
import { Imu, Lidar, MEMS_IMU, WheelOdometry } from './core/sensors';
import { diffDriveRoom, quadrupedBench } from './core/scenes';
import type { RosBridge } from './ros/bridge';
import * as THREE from 'three';
import { buildScene, GeomInfo, placeMeshes } from './view/meshes';
import { DEFAULT_CAMERA, RenderedCamera } from './view/camera';
import { encodeCameraInfo, encodeClock, encodeImage, encodeImu, encodeLaserScan, encodeOdometry, encodeTf, toTime, TYPES } from './ros/msgs';

export const SCENES: Record<string, () => string> = {
  diferencial: () => diffDriveRoom(),
  cuadrupedo: () => quadrupedBench(),
};

export type ToWorker =
  | { t: 'load'; scene: string; seed: number }
  | { t: 'ctrl'; values: Record<string, number> }
  | { t: 'twist'; v: number; w: number }
  | { t: 'speed'; speed: number; paused: boolean }
  | { t: 'bench'; steps: number }
  | { t: 'ros'; url: string | null };

export type { GeomInfo };
export type FromWorker =
  | { t: 'loaded'; geoms: GeomInfo[]; actuators: string[]; dt: number }
  | { t: 'frame'; time: number; xpos: Float64Array; xmat: Float64Array; robot: { p: number[]; q: number[] } | null; scan: Float32Array | null; physHz: number; rtf: number; ros: ReturnType<RosBridge['status']> | null }
  | { t: 'camera'; width: number; height: number; pixels: Uint8Array }
  | { t: 'bench'; steps: number; ms: number; hz: number }
  | { t: 'error'; msg: string };

let sim: Sim | null = null;
let imu: Imu | null = null;
let lidar: Lidar | null = null;
let odom: WheelOdometry | null = null;
let ros: RosBridge | null = null;
let speed = 1;
let paused = false;
let twist = { v: 0, w: 0 };
let lastScan: Float32Array | null = null;
// cámara renderizada aquí mismo (OffscreenCanvas): sigue a 10 Hz aunque la pestaña no esté visible
let camRig: { renderer: THREE.WebGLRenderer; scene: THREE.Scene; meshes: THREE.Mesh[]; rcam: RenderedCamera; next: number } | null = null;
let stepsThisSecond = 0;
let physHz = 0;
let rtf = 0;
let hzWindow = performance.now();
let simWindow = 0;
const post = (m: FromWorker, transfer: Transferable[] = []) => (self as unknown as Worker).postMessage(m, transfer);

const WHEEL_R = 0.05;
const TRACK = 0.28;

async function load(scene: string, seed: number) {
  sim?.dispose();
  sim = await Sim.fromXml(SCENES[scene]());
  const rng = new Rng(seed);
  imu = sim.sensors.has('giro') ? new Imu({ gyro: 'giro', accel: 'acel', rate: 200, ...MEMS_IMU }, rng) : null;
  lidar = sim.sites.has('lidar')
    ? new Lidar({ site: 'lidar', body: 'robot', rate: 10, beams: 360, fov: 2 * Math.PI, layers: [0], rangeMin: 0.08, rangeMax: 12, sigma: 0.01, dropout: 0.02, resolution: 0.001 }, rng.fork('lidar'))
    : null;
  odom = sim.sensors.has('vel_izq')
    ? new WheelOdometry({ left: 'vel_izq', right: 'vel_der', radius: WHEEL_R, track: TRACK, rate: 50, scaleL: 1.01, scaleR: 0.99, slipSigma: 0.02 }, rng.fork('odom'))
    : null;
  const m = sim.model as unknown as Record<string, ArrayLike<number> & number>;
  const geoms: GeomInfo[] = [];
  for (let i = 0; i < m.ngeom; i++)
    geoms.push({
      type: (m.geom_type as unknown as Int32Array)[i],
      size: Array.from((m.geom_size as unknown as Float64Array).slice(3 * i, 3 * i + 3)),
      rgba: Array.from((m.geom_rgba as unknown as Float32Array).slice(4 * i, 4 * i + 4)),
    });
  camRig?.renderer.dispose();
  camRig = null;
  if (sim.sites.has('camara') && typeof OffscreenCanvas !== 'undefined') {
    const renderer = new THREE.WebGLRenderer({ canvas: new OffscreenCanvas(DEFAULT_CAMERA.width, DEFAULT_CAMERA.height) as unknown as HTMLCanvasElement });
    const { scene, meshes } = buildScene(geoms);
    camRig = { renderer, scene, meshes, rcam: new RenderedCamera(DEFAULT_CAMERA), next: 0 };
  }
  post({ t: 'loaded', geoms, actuators: [...sim.actuators.keys()], dt: sim.dt });
}

function publishRos(s: Sim) {
  if (!ros) return;
  const now = toTime(s.time);
  const ns = BigInt(now.sec) * 1_000_000_000n + BigInt(now.nanosec);
  void ros.publish('/clock', TYPES.Clock, encodeClock(now), ns);
}

function captureCamera(s: Sim, c: NonNullable<typeof camRig>) {
  placeMeshes(c.meshes, s.data.geom_xpos as Float64Array, s.data.geom_xmat as Float64Array);
  c.rcam.setPose(s.sitePos('camara'), s.siteMat('camara'));
  c.rcam.capture(c.renderer, c.scene);
  const m = c.rcam.m;
  const pixels = Uint8Array.from(c.rcam.pixels);
  post({ t: 'camera', width: m.width, height: m.height, pixels }, [pixels.buffer]);
  if (ros) {
    const st = toTime(s.time);
    const ns = BigInt(Math.round(s.time * 1e9));
    void ros.publish('/camera/image_raw', TYPES.Image, encodeImage({ stamp: st, frame: 'camera_optical', width: m.width, height: m.height, rgb: c.rcam.rgb() }), ns);
    void ros.publish('/camera/camera_info', TYPES.CameraInfo, encodeCameraInfo({ stamp: st, frame: 'camera_optical', width: m.width, height: m.height, fx: m.fx, fy: m.fy, cx: m.cx, cy: m.cy, dist: m.dist }), ns);
  }
}

function tick() {
  if (!sim || paused) return;
  const s = sim;
  // pasos fijos: tantos como toque por tiempo real × velocidad (con tope para no bloquear)
  const target = Math.min(2000, Math.round((0.016 * speed) / s.dt));
  if (s.actuators.has('motor_izq')) {
    s.setCtrl('motor_izq', (twist.v - (twist.w * TRACK) / 2) / WHEEL_R);
    s.setCtrl('motor_der', (twist.v + (twist.w * TRACK) / 2) / WHEEL_R);
  }
  for (let k = 0; k < target; k++) {
    s.step();
    const im = imu?.poll(s);
    if (im && ros) {
      const st = toTime(im.stamp);
      void ros.publish('/imu', TYPES.Imu, encodeImu({ stamp: st, frame: 'imu_link', gyro: im.value.gyro, accel: im.value.accel, gyroCov: 1e-6, accelCov: 1e-4 }), BigInt(Math.round(im.stamp * 1e9)));
    }
    const sc = lidar?.poll(s);
    if (sc) {
      lastScan = sc.value.ranges;
      if (ros)
        void ros.publish('/scan', TYPES.LaserScan, encodeLaserScan({ stamp: toTime(sc.stamp), frame: 'laser', angleMin: sc.value.angleMin, angleInc: sc.value.angleInc, ranges: sc.value.ranges, rangeMin: 0.08, rangeMax: 12, scanTime: 0.1 }), BigInt(Math.round(sc.stamp * 1e9)));
    }
    const od = odom?.poll(s);
    if (od && ros) {
      const st = toTime(od.stamp);
      const q = [0, 0, Math.sin(od.value.th / 2), Math.cos(od.value.th / 2)];
      const ns = BigInt(Math.round(od.stamp * 1e9));
      void ros.publish('/odom', TYPES.Odometry, encodeOdometry({ stamp: st, frame: 'odom', child: 'base_link', p: [od.value.x, od.value.y, 0], q, v: [od.value.v, 0, 0], w: [0, 0, od.value.w], poseVar: 0.01, twistVar: 0.001 }), ns);
      void ros.publish('/tf', TYPES.TFMessage, encodeTf([{ stamp: st, parent: 'odom', child: 'base_link', p: [od.value.x, od.value.y, 0], q }]), ns);
    }
    if (k % 10 === 0) publishRos(s);
    if (camRig && s.time + 1e-12 >= camRig.next) {
      camRig.next += 0.1;
      captureCamera(s, camRig);
    }
  }
  stepsThisSecond += target;
  simWindow += target * s.dt;
  const now = performance.now();
  if (now - hzWindow > 1000) {
    physHz = (stepsThisSecond * 1000) / (now - hzWindow);
    rtf = simWindow / ((now - hzWindow) / 1000);
    stepsThisSecond = 0;
    simWindow = 0;
    hzWindow = now;
  }
  const xpos = Float64Array.from(s.data.geom_xpos as Float64Array);
  const xmat = Float64Array.from(s.data.geom_xmat as Float64Array);
  const scan = lastScan ? Float32Array.from(lastScan) : null;
  const robot = s.bodies.has('robot') ? s.bodyPose('robot') : null;
  post({ t: 'frame', time: s.time, xpos, xmat, robot, scan, physHz, rtf, ros: ros?.status() ?? null }, [xpos.buffer, xmat.buffer]);
}

setInterval(tick, 16);

self.onmessage = async (e: MessageEvent<ToWorker>) => {
  const m = e.data;
  try {
    if (m.t === 'load') await load(m.scene, m.seed);
    else if (m.t === 'ctrl') for (const [k, v] of Object.entries(m.values)) sim?.setCtrl(k, v);
    else if (m.t === 'twist') twist = { v: m.v, w: m.w };
    else if (m.t === 'speed') ({ speed, paused } = m);
    else if (m.t === 'bench' && sim) {
      const snap = sim.snapshot();
      const t0 = performance.now();
      sim.step(m.steps);
      const ms = performance.now() - t0;
      sim.restore(snap);
      post({ t: 'bench', steps: m.steps, ms, hz: (m.steps / ms) * 1000 });
    } else if (m.t === 'ros') {
      await ros?.close();
      ros = null;
      if (m.url) {
        // el cliente Zenoh (con su propio WASM) solo se carga si se usa el puente
        const { RosBridge } = await import('./ros/bridge');
        const b = new RosBridge({ url: m.url, node: 'darsena' });
        await b.connect();
        ros = b;
        await ros.onTwist('/cmd_vel', (tw) => (twist = { v: tw.linear[0], w: tw.angular[2] }));
      }
    }
  } catch (err) {
    post({ t: 'error', msg: String((err as Error)?.message ?? err) });
  }
};
