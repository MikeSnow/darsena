// Web Worker de simulación: SimRunner (física, sensores, ROS) + cámara renderizada. La vista solo recibe poses.
import * as THREE from 'three';
import { SCENES, SimRunner } from './core/runner';
import type { RosBridge } from './ros/bridge';
import { buildScene, GeomInfo, placeMeshes } from './view/meshes';
import { DEFAULT_CAMERA, RenderedCamera } from './view/camera';
import { decodeFloat32, decodeJointTrajectory, decodeUInt16, encodeCameraInfo, encodeImage, toTime, TYPES } from './ros/msgs';

export { SCENES };
export type { GeomInfo };

export type ToWorker =
  | { t: 'load'; scene: string; seed: number }
  | { t: 'ctrl'; values: Record<string, number> }
  | { t: 'twist'; v: [number, number, number]; w: number }
  | { t: 'speed'; speed: number; paused: boolean }
  | { t: 'bench'; steps: number }
  | { t: 'ros'; url: string | null }
  | { t: 'grabar'; on: boolean };

export type FromWorker =
  | { t: 'loaded'; geoms: GeomInfo[]; actuators: string[]; dt: number }
  | { t: 'frame'; time: number; xpos: Float64Array; xmat: Float64Array; robot: { p: number[]; q: number[] } | null; scan: Float32Array | null; physHz: number; rtf: number; ros: ReturnType<RosBridge['status']> | null }
  | { t: 'camera'; width: number; height: number; pixels: Uint8Array }
  | { t: 'bench'; steps: number; ms: number; hz: number }
  | { t: 'csv'; text: string; scene: string }
  | { t: 'error'; msg: string };

let runner: SimRunner | null = null;
let ros: RosBridge | null = null;
let speed = 1;
let paused = false;
// cámara renderizada aquí mismo (OffscreenCanvas): sigue a 10 Hz aunque la pestaña no esté visible
let camRig: { renderer: THREE.WebGLRenderer; scene: THREE.Scene; meshes: THREE.Mesh[]; rcam: RenderedCamera; next: number } | null = null;
let stepsThisSecond = 0;
let physHz = 0;
let rtf = 0;
let hzWindow = performance.now();
let simWindow = 0;
let lastTickWall = performance.now();
let simDebt = 0;
const post = (m: FromWorker, transfer: Transferable[] = []) => (self as unknown as Worker).postMessage(m, transfer);

async function load(scene: string, seed: number) {
  runner?.dispose();
  runner = await SimRunner.create(scene, seed);
  runner.ros = ros;
  const sim = runner.sim;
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
    const built = buildScene(geoms);
    camRig = { renderer, scene: built.scene, meshes: built.meshes, rcam: new RenderedCamera(DEFAULT_CAMERA), next: 0 };
  }
  post({ t: 'loaded', geoms, actuators: [...sim.actuators.keys()], dt: sim.dt });
}

function captureCamera(r: SimRunner, c: NonNullable<typeof camRig>) {
  const s = r.sim;
  placeMeshes(c.meshes, s.data.geom_xpos as Float64Array, s.data.geom_xmat as Float64Array);
  c.rcam.setPose(s.sitePos('camara'), s.siteMat('camara'));
  c.rcam.capture(c.renderer, c.scene);
  const m = c.rcam.m;
  const pixels = Uint8Array.from(c.rcam.pixels);
  post({ t: 'camera', width: m.width, height: m.height, pixels }, [pixels.buffer]);
  if (ros) {
    const st = toTime(s.time);
    const stamp = BigInt(Math.round(s.time * 1e9));
    void ros.publish('/camera/image_raw', TYPES.Image, encodeImage({ stamp: st, frame: 'camera_optical', width: m.width, height: m.height, rgb: c.rcam.rgb() }), stamp);
    void ros.publish('/camera/camera_info', TYPES.CameraInfo, encodeCameraInfo({ stamp: st, frame: 'camera_optical', width: m.width, height: m.height, fx: m.fx, fy: m.fy, cx: m.cx, cy: m.cy, dist: m.dist }), stamp);
  }
}

function tick() {
  if (!runner || paused) return;
  const r = runner;
  const s = r.sim;
  // pasos fijos: tantos como pida el tiempo real transcurrido × velocidad (con tope para no bloquear;
  // si el tick tarda más de lo previsto, el siguiente recupera en vez de quedarse atrás)
  const nowWall = performance.now();
  const elapsed = Math.min(0.25, (nowWall - lastTickWall) / 1000);
  lastTickWall = nowWall;
  simDebt += elapsed * speed;
  const target = Math.min(4000, Math.floor(simDebt / s.dt));
  simDebt -= target * s.dt;
  for (let k = 0; k < target; k++) {
    r.step(1);
    if (camRig && s.time + 1e-12 >= camRig.next) {
      camRig.next += 0.1;
      captureCamera(r, camRig);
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
  const scan = r.lastScan ? Float32Array.from(r.lastScan) : null;
  const robot = s.bodies.has('robot') ? s.bodyPose('robot') : null;
  post({ t: 'frame', time: s.time, xpos, xmat, robot, scan, physHz, rtf, ros: ros?.status() ?? null }, [xpos.buffer, xmat.buffer]);
}

setInterval(tick, 16);

self.onmessage = async (e: MessageEvent<ToWorker>) => {
  const m = e.data;
  try {
    if (m.t === 'load') await load(m.scene, m.seed);
    else if (m.t === 'grabar' && runner) {
      if (m.on) runner.startRecording();
      else post({ t: 'csv', text: runner.stopRecording(), scene: runner.scene });
    } else if (m.t === 'ctrl') for (const [k, v] of Object.entries(m.values)) runner?.sim.setCtrl(k, v);
    else if (m.t === 'twist') runner?.setCommand({ v: m.v, w: m.w });
    else if (m.t === 'speed') {
      ({ speed, paused } = m);
      simDebt = 0;
    }
    else if (m.t === 'bench' && runner) {
      const sim = runner.sim;
      const snap = sim.snapshot();
      const t0 = performance.now();
      sim.step(m.steps);
      const ms = performance.now() - t0;
      sim.restore(snap);
      post({ t: 'bench', steps: m.steps, ms, hz: (m.steps / ms) * 1000 });
    } else if (m.t === 'ros') {
      await ros?.close();
      ros = null;
      if (runner) runner.ros = null;
      if (m.url) {
        // el cliente Zenoh (con su propio WASM) solo se carga si se usa el puente
        const { RosBridge } = await import('./ros/bridge');
        const b = new RosBridge({ url: m.url, node: 'darsena' });
        await b.connect();
        ros = b;
        if (runner) runner.ros = b;
        await b.subscribe('/darsena/trayectoria', TYPES.JointTrajectory, (cdr) => {
          const t = decodeJointTrajectory(cdr);
          runner?.followTrajectory(t.names, t.points);
        });
        await b.subscribe('/caza/valvulas', TYPES.UInt16, (cdr) => runner?.setRosValves(decodeUInt16(cdr)));
        await b.subscribe('/caza/rueda', TYPES.Float32, (cdr) => {
          if (runner?.lab) runner.lab.rueda = decodeFloat32(cdr);
        });
        await b.onTwist('/cmd_vel', (tw) => runner?.setRosCommand({ v: [tw.linear[0], tw.linear[1], tw.linear[2]], w: tw.angular[2] }));
      }
    }
  } catch (err) {
    post({ t: 'error', msg: String((err as Error)?.message ?? err) });
  }
};
