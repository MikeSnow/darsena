// Web Worker de simulación: SimRunner (física, sensores, ROS) + cámara renderizada. La vista solo recibe poses.
import { SCENES, SimRunner } from './core/runner';
import type { RosBridge } from './ros/bridge';
import type { GeomInfo } from './view/meshes';
import { DEFAULT_CAMERA } from './view/camera';
import type { ACamara, DeCamara } from './camara.worker';
import { encodeCameraInfo, encodeImage, toTime, TYPES } from './ros/msgs';
import { conectarMandos } from './ros/mandos';
import { Bucle, EstadoBucle, ModoReloj, plataformaWorker } from './tiempo/bucle';

export { SCENES };
export type { GeomInfo };

export type ToWorker =
  | { t: 'load'; scene: string; seed: number }
  | { t: 'ctrl'; values: Record<string, number> }
  | { t: 'twist'; v: [number, number, number]; w: number }
  | { t: 'speed'; speed: number; paused: boolean }
  | { t: 'reloj'; modo: ModoReloj; eco: boolean; periodo: number }
  | { t: 'experimento'; sinCamara: boolean; sinVista: boolean }
  | { t: 'bench'; steps: number }
  | { t: 'ros'; url: string | null }
  | { t: 'grabar'; on: boolean }
  | { t: 'fallo'; texto: string };

export type FromWorker =
  | { t: 'loaded'; geoms: GeomInfo[]; actuators: string[]; dt: number }
  | { t: 'frame'; time: number; xpos: Float64Array; xmat: Float64Array; robot: { p: number[]; q: number[] } | null; scan: Float32Array | null; physHz: number; rtf: number; reloj: EstadoBucle; aislado: boolean; ros: ReturnType<RosBridge['status']> | null }
  | { t: 'camera'; width: number; height: number; pixels: Uint8Array }
  | { t: 'bench'; steps: number; ms: number; hz: number }
  | { t: 'csv'; text: string; scene: string }
  | { t: 'error'; msg: string };

let runner: SimRunner | null = null;
let ros: RosBridge | null = null;
// cámara renderizada aquí mismo (OffscreenCanvas): sigue a 10 Hz aunque la pestaña no esté visible
// (en su propio Worker: el render y readPixels no frenan la física)
let camara: Worker | null = null;
let camNext = Infinity;
/** Sello de la última foto pedida: las que lleguen de una escena anterior se descartan. */
let camEscena = 0;
let periodoLockstep = 0.002;
/** Para medir qué frena el bucle (?sin=camara,vista): apaga la cámara o el envío de fotogramas a la vista. */
const experimento = { sinCamara: false, sinVista: false };
const aislado = (globalThis as { crossOriginIsolated?: boolean }).crossOriginIsolated === true;
const post = (m: FromWorker, transfer: Transferable[] = []) => (self as unknown as Worker).postMessage(m, transfer);

async function load(scene: string, seed: number) {
  runner?.dispose();
  runner = await SimRunner.create(scene, seed);
  runner.ros = ros;
  if (bucle.modo === 'lockstep') runner.setLockstep(periodoLockstep);
  bucle.vaciarEstadisticas();
  bucle.resincronizar();
  const sim = runner.sim;
  const m = sim.model as unknown as Record<string, ArrayLike<number> & number>;
  const geoms: GeomInfo[] = [];
  for (let i = 0; i < m.ngeom; i++)
    geoms.push({
      type: (m.geom_type as unknown as Int32Array)[i],
      size: Array.from((m.geom_size as unknown as Float64Array).slice(3 * i, 3 * i + 3)),
      rgba: Array.from((m.geom_rgba as unknown as Float32Array).slice(4 * i, 4 * i + 4)),
    });
  camNext = Infinity;
  camEscena++;
  if (sim.sites.has('camara') && typeof OffscreenCanvas !== 'undefined') {
    camara ??= crearCamara();
    camara.postMessage({ t: 'escena', geoms } satisfies ACamara);
    camNext = 0;
  }
  post({ t: 'loaded', geoms, actuators: [...sim.actuators.keys()], dt: sim.dt });
}

function crearCamara(): Worker {
  const w = new Worker(new URL('./camara.worker.ts', import.meta.url), { type: 'module' });
  w.onmessage = (e: MessageEvent<DeCamara & { escena: number }>) => {
    const f = e.data;
    if (f.escena !== camEscena) return;
    post({ t: 'camera', width: f.width, height: f.height, pixels: f.pixels }, [f.pixels.buffer]);
    if (ros) {
      const m = DEFAULT_CAMERA;
      const stamp = BigInt(Math.round(f.stamp * 1e9));
      const st = toTime(f.stamp);
      void ros.publish('/camera/image_raw', TYPES.Image, encodeImage({ stamp: st, frame: 'camera_optical', width: f.width, height: f.height, rgb: f.rgb }), stamp);
      void ros.publish('/camera/camera_info', TYPES.CameraInfo, encodeCameraInfo({ stamp: st, frame: 'camera_optical', width: f.width, height: f.height, fx: m.fx, fy: m.fy, cx: m.cx, cy: m.cy, dist: m.dist }), stamp);
    }
  };
  return w;
}

/** Pide una foto al Worker de la cámara con las poses de este instante (se copian: la física sigue). */
function pedirFoto(r: SimRunner) {
  const s = r.sim;
  const xpos = Float64Array.from(s.data.geom_xpos as Float64Array);
  const xmat = Float64Array.from(s.data.geom_xmat as Float64Array);
  const R = s.siteMat('camara');
  const luz = r.lab?.espacio?.luz();
  camara?.postMessage({ t: 'foto', stamp: s.time, xpos, xmat, p: s.sitePos('camara'), R, escena: camEscena, luz } as ACamara, [xpos.buffer, xmat.buffer]);
}

/** Un paso de física con sensores, ROS y la cámara renderizada (10 Hz de tiempo simulado). */
function paso() {
  const r = runner;
  if (!r) return;
  r.step(1);
  if (!experimento.sinCamara && r.sim.time + 1e-12 >= camNext) {
    camNext += 0.1;
    pedirFoto(r);
  }
}

/** Manda a la vista las poses y las cifras (unas 60 veces por segundo de pared). */
function frame() {
  const r = runner;
  if (!r) return;
  const s = r.sim;
  const e = bucle.estado();
  if (experimento.sinVista) {
    post({ t: 'frame', time: s.time, xpos: new Float64Array(0), xmat: new Float64Array(0), robot: null, scan: null, physHz: e.hz, rtf: e.rtf, reloj: e, aislado, ros: null });
    return;
  }
  const xpos = Float64Array.from(s.data.geom_xpos as Float64Array);
  const xmat = Float64Array.from(s.data.geom_xmat as Float64Array);
  const scan = r.lastScan ? Float32Array.from(r.lastScan) : null;
  const robot = s.bodies.has('robot') ? s.bodyPose('robot') : null;
  post({ t: 'frame', time: s.time, xpos, xmat, robot, scan, physHz: e.hz, rtf: e.rtf, reloj: e, aislado, ros: ros?.status() ?? null }, [xpos.buffer, xmat.buffer]);
}

const bucle = new Bucle({ get dt() { return runner?.sim.dt ?? 0.002; }, paso, puedeAvanzar: () => runner?.puedeAvanzar() ?? true }, plataformaWorker(), frame);
void bucle.correr();

self.onmessage = async (e: MessageEvent<ToWorker>) => {
  const m = e.data;
  try {
    if (m.t === 'load') await load(m.scene, m.seed);
    else if (m.t === 'grabar' && runner) {
      if (m.on) runner.startRecording();
      else post({ t: 'csv', text: runner.stopRecording(), scene: runner.scene });
    } else if (m.t === 'ctrl') for (const [k, v] of Object.entries(m.values)) runner?.sim.setCtrl(k, v);
    else if (m.t === 'twist') runner?.setCommand({ v: m.v, w: m.w });
    else if (m.t === 'fallo') {
      const error = runner?.inyectarFallo(m.texto);
      if (error) post({ t: 'error', msg: error });
    } else if (m.t === 'experimento') Object.assign(experimento, { sinCamara: m.sinCamara, sinVista: m.sinVista });
    else if (m.t === 'speed') {
      bucle.velocidad = m.speed;
      bucle.pausado = m.paused;
      bucle.resincronizar();
    } else if (m.t === 'reloj') {
      bucle.modo = m.modo;
      bucle.eco = m.eco;
      periodoLockstep = m.periodo;
      runner?.setLockstep(m.modo === 'lockstep' ? m.periodo : null);
      bucle.vaciarEstadisticas();
      bucle.resincronizar();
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
        await conectarMandos(b, () => runner);
      }
    }
  } catch (err) {
    post({ t: 'error', msg: String((err as Error)?.message ?? err) });
  }
};
