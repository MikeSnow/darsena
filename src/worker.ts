// Web Worker de simulación: SimRunner (física, sensores, ROS) + cámara renderizada. La vista solo recibe poses.
import { conDesfase } from './ros/desfase';
import { conectarServicios } from './ros/servicios';
import { datosDepuracion, type CapasDepuracion, type DatosDepuracion } from './core/depuracion';
import { registrarCacheCompilados } from './core/sim';
import { traspasar } from './escenarios/recarga';
import type { EscenarioV2 } from './escenarios/escenario';
import { SCENES, SimRunner } from './core/runner';
import { elementosDeGeoms } from './escenarios/elementos';
import { Recolocador, type Articulacion } from './escenarios/mover';
import { vistasPrevias, type VistaPrevia } from './view/previas';
import type { RosBridge } from './ros/bridge';
import type { GeomInfo } from './view/meshes';
import { DEFAULT_CAMERA } from './view/camera';
import type { ACamara, DeCamara } from './camara.worker';
import { encodeCameraInfo, encodeImage, toTime, TYPES } from './ros/msgs';
import { RGBD } from './view/rgbd';
import { GrabadorMcap } from './ros/mcap';
import type { Publisher } from './core/runner';
import { conectarMandos } from './ros/mandos';
import { Bucle, EstadoBucle, ModoReloj, plataformaWorker } from './tiempo/bucle';

export { SCENES };
export type { GeomInfo };

export type ToWorker =
  /** Escena por nombre o escenario v2; `caliente`: sin cortar ROS ni el reloj (hito 14). */
  | { t: 'load'; scene: string | EscenarioV2; seed: number; caliente?: boolean }
  | { t: 'ctrl'; values: Record<string, number> }
  | { t: 'twist'; v: [number, number, number]; w: number }
  | { t: 'speed'; speed: number; paused: boolean }
  | { t: 'reloj'; modo: ModoReloj; eco: boolean; periodo: number }
  | { t: 'experimento'; sinCamara: boolean; sinVista: boolean }
  | { t: 'bench'; steps: number }
  | { t: 'ros'; url: string | null }
  | { t: 'grabar'; on: boolean }
  | { t: 'fallo'; texto: string }
  | { t: 'mcap'; on: boolean }
  | { t: 'rgbd'; vista: 'color' | 'profundidad' | 'etiquetas'; medir: boolean }
  /** Capas de depuración de la vista (hito 17). */
  | { t: 'depuracion'; capas: CapasDepuracion }
  /** Editor: un elemento del escenario a otra pose, en la simulación en marcha (sin recompilar). */
  | { t: 'pose'; clave: string; pos: number[]; rpy: number[] }
  /** Editor: una articulación a un valor (y su consigna, si es un servo de posición). */
  | { t: 'articulacion'; nombre: string; valor: number }
  /** Reasignación de topics (remapping) del escenario. */
  | { t: 'remap'; mapa: Record<string, string> }
  /** El MJCF de la simulación cargada y sus ficheros (mallas), para exportarlo. */
  | { t: 'exportar' };

/** Un topic para el panel de la página: lo que se publica (con su frecuencia) o lo que se escucha (y qué mueve). */
export interface TopicPanel {
  nombre: string;
  /** Nombre en la simulación (antes de reasignarlo). */
  original: string;
  tipo: string;
  hz?: number;
  bytes?: number;
  para?: string;
}

export type FromWorker =
  | { t: 'loaded'; geoms: GeomInfo[]; elementos?: (string | null)[]; articulaciones: Articulacion[]; fallos: ReturnType<SimRunner['fallosAplicables']>; actuators: string[]; dt: number; traspaso?: { articulaciones: number; odometria: boolean; relojBase: number } }
  /** Panel de topics y sensores (unas 3 veces por segundo): lo que sale, lo que entra y vistas previas de las medidas. */
  | { t: 'topics'; salidas: TopicPanel[]; entradas: TopicPanel[]; vistas: VistaPrevia[]; articulaciones: { nombre: string; q: number }[]; tarea: string | null }
  | { t: 'frame'; time: number; xpos: Float64Array; xmat: Float64Array; robot: { p: number[]; q: number[] } | null; scan: Float32Array | null; drones?: number[][]; physHz: number; rtf: number; reloj: EstadoBucle; aislado: boolean; ros: ReturnType<RosBridge['status']> | null; depuracion?: DatosDepuracion }
  | { t: 'camera'; width: number; height: number; pixels: Uint8Array }
  /** Vista previa de la RGB-D: color, profundidad o etiquetas ya pasadas a RGBA (filas de arriba abajo). */
  | { t: 'rgbd'; width: number; height: number; rgba: Uint8ClampedArray; error?: { media: number; max: number; n: number }; hz: number; ms: number; desglose?: string }
  | { t: 'nube'; xyz: Float32Array }
  | { t: 'bench'; steps: number; ms: number; hz: number }
  | { t: 'mjcf'; xml: string; archivos: [string, Uint8Array][]; scene: string }
  | { t: 'csv'; text: string; scene: string }
  | { t: 'mcap'; bytes: Uint8Array; scene: string; resumen: string }
  | { t: 'error'; msg: string };

// modelos compilados (MJB) en Cache Storage, por su huella (hito 17): el UR5e con su cámara arranca en < 1 s
if (typeof caches !== 'undefined')
  registrarCacheCompilados({
    async leer(clave) {
      const r = await (await caches.open('darsena-compilados')).match(`/compilados/${clave}`);
      return r ? new Uint8Array(await r.arrayBuffer()) : null;
    },
    async guardar(clave, mjb) {
      await (await caches.open('darsena-compilados')).put(`/compilados/${clave}`, new Response(Uint8Array.from(mjb)));
    },
  });

let runner: SimRunner | null = null;
/** Para mover elementos y articulaciones sin recompilar (editor de la página). */
let recolocador: Recolocador | null = null;
/** Reasignación de topics del escenario cargado. */
let remapActual: Record<string, string> = {};
let siguientePanel = 0;
let ros: RosBridge | null = null;
// cámara renderizada aquí mismo (OffscreenCanvas): sigue a 10 Hz aunque la pestaña no esté visible
// (en su propio Worker: el render y readPixels no frenan la física)
let camara: Worker | null = null;
let camNext = Infinity;
/** Sello de la última foto pedida: las que lleguen de una escena anterior se descartan. */
let camEscena = 0;
/** RGB-D (escena diferencial_3d): siguiente instante, fotos pedidas y semilla del ruido. */
let rgbdNext = Infinity;
let rgbdN = 0;
/** Orientación y tiempo del site de la RGB-D en la foto anterior: su velocidad angular (rolling shutter, desenfoque). */
let rgbdAnterior: { R: Float64Array; t: number } | null = null;
let semillaEscena = 1;
let vistaRgbd: 'color' | 'profundidad' | 'etiquetas' = 'color';
let medirProfundidad = false;
let rgbdLlegadas: number[] = [];
/** Contrapresión: no se pide otra foto RGB-D mientras la anterior no ha vuelto (si la GPU no da, se saltan fotos). */
let rgbdPendiente = false;
let rgbdSaltadas = 0;
let periodoLockstep = 0.002;
/** Para medir qué frena el bucle (?sin=camara,vista): apaga la cámara o el envío de fotogramas a la vista. */
const experimento = { sinCamara: false, sinVista: false };
const aislado = (globalThis as { crossOriginIsolated?: boolean }).crossOriginIsolated === true;
const post = (m: FromWorker, transfer: Transferable[] = []) => (self as unknown as Worker).postMessage(m, transfer);

/**
 * Carga una escena o un escenario. En caliente (hito 14), la simulación anterior sigue hasta que la nueva está
 * lista y le pasa su reloj, el estado de las articulaciones y la odometría: ROS no ve saltos.
 */
async function load(scene: string | EscenarioV2, seed: number, caliente = false) {
  const anterior = caliente ? runner : null;
  if (!caliente) {
    // fuera la anterior ya (y nadie debe tocarla mientras se compila la nueva: el bucle sigue llamando a frame)
    runner?.dispose();
    runner = null;
  }
  // durante la carga el bucle en pausa: espera con temporizador y deja pasar las respuestas de red (los modelos de
  // la biblioteca se leen con fetch; cediendo el turno con MessageChannel sin parar, Chrome no las atiende)
  const pausadoAntes = bucle.pausado;
  bucle.pausado = true;
  let traspaso: ReturnType<typeof traspasar> | null = null;
  try {
    const nuevo = await SimRunner.create(scene, seed);
    if (anterior) {
      traspaso = traspasar(anterior, nuevo);
      anterior.dispose();
    }
    runner = nuevo;
  } finally {
    bucle.pausado = pausadoAntes;
  }
  runner.ros = publicador();
  if (bucle.modo === 'lockstep') runner.setLockstep(periodoLockstep);
  bucle.vaciarEstadisticas();
  bucle.resincronizar();
  const sim = runner.sim;
  const m = sim.model as unknown as Record<string, ArrayLike<number> & number>;
  const geoms: GeomInfo[] = [];
  const arr = <T>(k: string) => m[k] as unknown as T;
  for (let i = 0; i < m.ngeom; i++) {
    const type = arr<Int32Array>('geom_type')[i];
    let malla: GeomInfo['malla'];
    if (type === 7) {
      // malla: sus vértices y caras, del modelo ya compilado (MuJoCo las recentra; la pose del geom lo tiene en cuenta)
      const id = arr<Int32Array>('geom_dataid')[i];
      const va = arr<Int32Array>('mesh_vertadr')[id];
      const vn = arr<Int32Array>('mesh_vertnum')[id];
      const fa = arr<Int32Array>('mesh_faceadr')[id];
      const fn = arr<Int32Array>('mesh_facenum')[id];
      malla = { v: Float32Array.from(arr<Float32Array>('mesh_vert').slice(3 * va, 3 * (va + vn))), f: Uint32Array.from(arr<Int32Array>('mesh_face').slice(3 * fa, 3 * (fa + fn))) };
    }
    // color: el del material si tiene (los modelos de Menagerie lo ponen ahí); los geoms de colisión (grupo ≥ 3)
    // no se dibujan: van debajo de las mallas visuales
    const mat = arr<Int32Array>('geom_matid')[i];
    const rgba = mat >= 0 ? Array.from(arr<Float32Array>('mat_rgba').slice(4 * mat, 4 * mat + 4)) : Array.from(arr<Float32Array>('geom_rgba').slice(4 * i, 4 * i + 4));
    geoms.push({
      type,
      size: Array.from(arr<Float64Array>('geom_size').slice(3 * i, 3 * i + 3)),
      rgba,
      malla,
      oculto: arr<Int32Array>('geom_group')[i] >= 3,
    });
  }
  camNext = Infinity;
  rgbdNext = Infinity;
  rgbdN = 0;
  rgbdPendiente = false;
  rgbdSaltadas = 0;
  semillaEscena = seed;
  camEscena++;
  const hayRgbd = sim.sites.has('rgbd');
  if ((sim.sites.has('camara') || hayRgbd) && typeof OffscreenCanvas !== 'undefined') {
    if (!camara) {
      camara = crearCamara();
      if (rosUrl) camara.postMessage({ t: 'ros', url: rosUrl } satisfies ACamara);
    }
    camara.postMessage({ t: 'escena', geoms, rgbd: hayRgbd } satisfies ACamara);
    if (sim.sites.has('camara')) camNext = 0;
    if (hayRgbd) rgbdNext = 0;
  }
  const elementos = typeof scene === 'string' ? undefined : elementosDeGeoms(runner, scene);
  recolocador = new Recolocador(sim, elementos ?? [], typeof scene === 'string' ? { version: 2, nombre: scene, categoria: 'terrestre', mundo: { tipo: 'predefinido', escena: scene } } : scene);
  remapActual = typeof scene === 'string' ? {} : (scene.ros?.remap ?? {});
  await ros?.reasignar(remapActual);
  camara?.postMessage({ t: 'remap', mapa: remapActual } satisfies ACamara);
  post({ t: 'loaded', geoms, elementos, articulaciones: recolocador.articulaciones(), fallos: runner.fallosAplicables(), actuators: [...sim.actuators.keys()], dt: sim.dt, traspaso: traspaso ? { articulaciones: traspaso.articulaciones.length, odometria: traspaso.odometria, relojBase: traspaso.relojBase } : undefined });
}

function crearCamara(): Worker {
  const w = new Worker(new URL('./camara.worker.ts', import.meta.url), { type: 'module' });
  w.onmessage = (e: MessageEvent<DeCamara & { escena: number }>) => {
    const f = e.data;
    if (f.escena !== camEscena) return;
    if ((f as unknown as { t: string }).t === 'error') return post({ t: 'error', msg: (f as unknown as { msg: string }).msg });
    if (f.t === 'rgbd') return recibirRgbd(f);
    post({ t: 'camera', width: f.width, height: f.height, pixels: f.pixels }, [f.pixels.buffer]);
    if (ros) {
      const m = DEFAULT_CAMERA;
      const stamp = BigInt(Math.round(f.stamp * 1e9));
      const st = toTime(f.stamp);
      void ros.publish('/camera/image_raw', TYPES.Image, encodeImage({ stamp: st, frame: 'camara_optical', width: f.width, height: f.height, rgb: f.rgb }), stamp);
      void ros.publish('/camera/camera_info', TYPES.CameraInfo, encodeCameraInfo({ stamp: st, frame: 'camara_optical', width: f.width, height: f.height, fx: m.fx, fy: m.fy, cx: m.cx, cy: m.cy, dist: m.dist }), stamp);
    }
  };
  return w;
}

/** RGB-D recibida: se publica (color, profundidad, etiquetas y calibración) y se manda una vista previa. */
function recibirRgbd(f: Extract<DeCamara, { t: 'rgbd' }>) {
  rgbdPendiente = false;
  const ahora = performance.now();
  rgbdLlegadas = [...rgbdLlegadas.filter((t) => ahora - t < 1000), ahora];
  // las imágenes las publica el propio Worker de la cámara (son grandes: así no frenan la física)
  // la vista previa la calcula el Worker de la cámara (en una de cada tres fotos): aquí solo se reenvía
  if (f.previa) post({ t: 'rgbd', width: f.width, height: f.height, rgba: f.previa, error: f.error, hz: rgbdLlegadas.length, ms: f.ms, desglose: `captura ${f.msCaptura?.toFixed(1)} · ruido ${f.msRuido?.toFixed(1)} ms · ${rgbdSaltadas} saltadas${f.ros ? ` · ${f.ros}` : ''}` }, [f.previa.buffer]);
}

/** Pide una foto RGB-D (30 Hz de tiempo simulado). Si se mide, con la profundidad verdadera de una rejilla de píxeles. */
function pedirRgbd(r: SimRunner) {
  const s = r.sim;
  const xpos = Float64Array.from(s.data.geom_xpos as Float64Array);
  const xmat = Float64Array.from(s.data.geom_xmat as Float64Array);
  const R = s.siteMat('rgbd');
  const p = s.sitePos('rgbd');
  let verdad: { px: number[]; z: number[] } | undefined;
  if (medirProfundidad) {
    // rayo por el centro de cada píxel de una rejilla de 32×24: dirección en el site (x delante, y izquierda, z arriba)
    const px: number[] = [];
    const dirs: number[] = [];
    const norm: number[] = [];
    for (let j = 0; j < 24; j++)
      for (let i = 0; i < 32; i++) {
        const u = Math.floor(((i + 0.5) * RGBD.width) / 32);
        const v = Math.floor(((j + 0.5) * RGBD.height) / 24);
        const d = [1, -(u + 0.5 - RGBD.cx) / RGBD.fx, -(v + 0.5 - RGBD.cy) / RGBD.fy];
        const nd = Math.hypot(d[0], d[1], d[2]);
        px.push(v * RGBD.width + u);
        norm.push(nd);
        for (let k = 0; k < 3; k++) dirs.push((R[3 * k] * d[0] + R[3 * k + 1] * d[1] + R[3 * k + 2] * d[2]) / nd);
      }
    const dist = s.multiRay(p, new Float64Array(dirs), s.bodies.get('robot') ?? -1, RGBD.far);
    // profundidad = distancia × componente sobre el eje óptico (1/|d|)
    verdad = { px, z: Array.from(dist, (d, k) => (d > 0 ? d / norm[k] : 0)) };
  }
  // velocidad angular de la cámara: vee(R_antᵀ·R)/Δt en el site (x delante, y izquierda, z arriba), al marco óptico
  // (x derecha = −y, y abajo = −z, z delante = x)
  let w = [0, 0, 0];
  if (rgbdAnterior && s.time > rgbdAnterior.t) {
    const A = rgbdAnterior.R;
    const M = (i: number, j: number) => A[i] * R[j] + A[3 + i] * R[3 + j] + A[6 + i] * R[6 + j]; // (Aᵀ·R)[i][j]
    const dt = s.time - rgbdAnterior.t;
    const ws = [(M(2, 1) - M(1, 2)) / (2 * dt), (M(0, 2) - M(2, 0)) / (2 * dt), (M(1, 0) - M(0, 1)) / (2 * dt)];
    w = [-ws[1], -ws[2], ws[0]];
  }
  rgbdAnterior = { R: Float64Array.from(R), t: s.time };
  camara?.postMessage({ t: 'rgbd', stamp: s.time + r.relojBase, xpos, xmat, p, R, w, escena: camEscena, semilla: semillaEscena, n: rgbdN++, verdad, vista: vistaRgbd } as ACamara, [xpos.buffer, xmat.buffer]);
}

/** Pide una foto al Worker de la cámara con las poses de este instante (se copian: la física sigue). */
function pedirFoto(r: SimRunner) {
  const s = r.sim;
  const xpos = Float64Array.from(s.data.geom_xpos as Float64Array);
  const xmat = Float64Array.from(s.data.geom_xmat as Float64Array);
  const R = s.siteMat('camara');
  const luz = r.lab?.espacio?.luz();
  camara?.postMessage({ t: 'foto', stamp: s.time + r.relojBase, xpos, xmat, p: s.sitePos('camara'), R, escena: camEscena, luz } as ACamara, [xpos.buffer, xmat.buffer]);
}

/** URL del puente ROS (para conectar también la cámara si se crea después). */
let rosUrl: string | null = null;
let siguientesHashes = 0;
/** Grabación MCAP en curso (todo lo que publica la simulación, con ROS o sin él). */
let mcap: GrabadorMcap | null = null;
/** Lo que publica la simulación: al puente ROS, a la grabación MCAP o a los dos (null si ninguno: no se codifica nada). */
function publicador(): Publisher | null {
  // tras una recarga en caliente, los sellos siguen el reloj de antes (relojBase + t)
  const base = () => runner?.relojBase ?? 0;
  if (!mcap) return ros ? conDesfase(ros, base) : null;
  const g = mcap;
  return conDesfase(
    {
      publish(topic, type, payload, stampNs) {
        g.escribir(topic, type, payload, stampNs);
        return ros ? ros.publish(topic, type, payload, stampNs) : Promise.resolve(false);
      },
    },
    base,
  );
}
let ultimaNubeEnviada: SimRunner['ultimaNube'] = null;

/** Un paso de física con sensores, ROS y la cámara renderizada (10 Hz de tiempo simulado). */
function paso() {
  const r = runner;
  if (!r) return;
  r.step(1);
  if (!experimento.sinCamara && r.sim.time + 1e-12 >= camNext) {
    camNext += 0.1;
    pedirFoto(r);
  }
  if (!experimento.sinCamara && r.sim.time + 1e-12 >= rgbdNext) {
    rgbdNext = (Math.floor(r.sim.time * 30 + 1e-9) + 1) / 30; // 30 Hz de tiempo simulado
    if (rgbdPendiente) rgbdSaltadas++;
    else {
      rgbdPendiente = true;
      pedirRgbd(r);
    }
  }
  // la cámara publica con su propia sesión de Zenoh: se le pasan los hashes de tipo que conoce la física (1 Hz)
  if (ros && camara && r.sim.time >= siguientesHashes) {
    siguientesHashes = r.sim.time + 1;
    camara.postMessage({ t: 'hashes', mapa: ros.hashes.toJSON() } satisfies ACamara);
  }
  if (r.ultimaNube && r.ultimaNube !== ultimaNubeEnviada) {
    ultimaNubeEnviada = r.ultimaNube;
    const xyz = Float32Array.from(r.ultimaNube.xyz);
    post({ t: 'nube', xyz }, [xyz.buffer]);
  }
}

const capas: CapasDepuracion = { marcos: false, cdm: false, inercias: false, contactos: false };

/** Manda a la vista las poses y las cifras (unas 60 veces por segundo de pared). */
function frame() {
  const r = runner;
  if (!r) return;
  const s = r.sim;
  const e = bucle.estado();
  if (experimento.sinVista) {
    post({ t: 'frame', time: s.time + (runner?.relojBase ?? 0), xpos: new Float64Array(0), xmat: new Float64Array(0), robot: null, scan: null, physHz: e.hz, rtf: e.rtf, reloj: e, aislado, ros: null });
    return;
  }
  const xpos = Float64Array.from(s.data.geom_xpos as Float64Array);
  const xmat = Float64Array.from(s.data.geom_xmat as Float64Array);
  const scan = r.lastScan ? Float32Array.from(r.lastScan) : null;
  const robot = s.bodies.has('robot') ? s.bodyPose('robot') : null;
  const depuracion = Object.values(capas).some(Boolean) ? datosDepuracion(s, capas) : undefined;
  const drones = r.drones.length ? r.drones.map((d) => d.verdad.p) : undefined;
  post({ t: 'frame', time: s.time + (runner?.relojBase ?? 0), xpos, xmat, robot, scan, drones, physHz: e.hz, rtf: e.rtf, reloj: e, aislado, ros: ros?.status() ?? null, depuracion }, [xpos.buffer, xmat.buffer]);
  const ahora = performance.now();
  if (ahora >= siguientePanel) {
    siguientePanel = ahora + 330;
    panel(r);
  }
}

/** Tipo DDS («sensor_msgs::msg::dds_::Imu_») al de ROS («sensor_msgs/msg/Imu»). */
const tipoRos = (t: string) => t.replace('::dds_::', '::').replace(/::/g, '/').replace(/_$/, '');

/** Topics (salen y entran, con el nombre reasignado) y vistas previas de las medidas, para la página. */
function panel(r: SimRunner) {
  const nombre = (t: string) => remapActual[t] ?? t;
  const vivos = r.resumenTopics();
  const salidas: TopicPanel[] = vivos.map((x) => ({ nombre: nombre(x.nombre), original: x.nombre, tipo: tipoRos(x.tipo), hz: x.hz, bytes: x.bytes }));
  // lo que publica el Worker de la cámara (imágenes) no pasa por el runner: de la autodescripción
  for (const t of r.autodescripcion().topics) if (!vivos.some((v) => v.nombre === t.nombre)) salidas.push({ nombre: nombre(t.nombre), original: t.nombre, tipo: t.tipo, hz: t.hz, para: t.motivo ?? (/image|camera_info|depth|points/i.test(t.nombre) ? 'imágenes (Worker de la cámara)' : 'aún sin publicar') });
  if (r.sim.sites.has('camara') && !salidas.some((x) => x.nombre === nombre('/camera/image_raw'))) salidas.push({ nombre: nombre('/camera/image_raw'), original: '/camera/image_raw', tipo: 'sensor_msgs/msg/Image', hz: 10, para: 'cámara del robot (Worker de la cámara)' });
  salidas.sort((a, b) => a.nombre.localeCompare(b.nombre));
  const entradas: TopicPanel[] = r.entradas().map((x) => ({ ...x, original: x.nombre, nombre: nombre(x.nombre) }));
  const articulaciones = recolocador ? recolocador.articulaciones().map((a) => ({ nombre: a.nombre, q: a.q })) : [];
  post({ t: 'topics', salidas, entradas, vistas: vistasPrevias(r, nombre), articulaciones, tarea: r.tarea?.estado ?? null });
}

const bucle = new Bucle({ get dt() { return runner?.sim.dt ?? 0.002; }, paso, puedeAvanzar: () => runner?.puedeAvanzar() ?? true }, plataformaWorker(), frame);
void bucle.correr();

let cargas: Promise<void> = Promise.resolve();
let peticiones = 0;
self.onmessage = async (e: MessageEvent<ToWorker>) => {
  const m = e.data;
  try {
    if (m.t === 'load') {
      // las cargas, de una en una; de varias recargas en caliente seguidas (editando), solo la última
      const n = ++peticiones;
      cargas = cargas.then(() => (m.caliente && n !== peticiones ? undefined : load(m.scene, m.seed, m.caliente))).catch((err) => post({ t: 'error', msg: String((err as Error)?.message ?? err) }));
      await cargas;
    }
    else if (m.t === 'grabar' && runner) {
      if (m.on) runner.startRecording();
      else post({ t: 'csv', text: runner.stopRecording(), scene: runner.scene });
    } else if (m.t === 'ctrl') for (const [k, v] of Object.entries(m.values)) runner?.sim.setCtrl(k, v);
    else if (m.t === 'twist') runner?.setCommand({ v: m.v, w: m.w });
    else if (m.t === 'rgbd') {
      vistaRgbd = m.vista;
      medirProfundidad = m.medir;
    } else if (m.t === 'mcap') {
      if (m.on) mcap = new GrabadorMcap();
      else if (mcap) {
        const g = mcap;
        mcap = null;
        const bytes = g.cerrar();
        post({ t: 'mcap', bytes, scene: runner?.scene ?? '', resumen: [...g.cuentas].map(([t, n]) => `${t} ${n}`).join(' · ') }, [bytes.buffer]);
      }
      if (runner) runner.ros = publicador();
    } else if (m.t === 'fallo') {
      const error = runner?.inyectarFallo(m.texto);
      if (error) post({ t: 'error', msg: error });
    } else if (m.t === 'depuracion') Object.assign(capas, m.capas);
    else if (m.t === 'pose') recolocador?.mover(m.clave, m.pos, m.rpy);
    else if (m.t === 'articulacion') {
      runner?.follower.stop();
      recolocador?.fijarArticulacion(m.nombre, m.valor);
    } else if (m.t === 'exportar' && runner) {
      post({ t: 'mjcf', xml: runner.construida.xml, archivos: [...(runner.construida.archivos ?? [])], scene: runner.scene });
    } else if (m.t === 'remap') {
      remapActual = m.mapa;
      await ros?.reasignar(remapActual);
      camara?.postMessage({ t: 'remap', mapa: remapActual } satisfies ACamara);
    }
    else if (m.t === 'experimento') Object.assign(experimento, { sinCamara: m.sinCamara, sinVista: m.sinVista });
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
      rosUrl = m.url;
      camara?.postMessage({ t: 'ros', url: m.url } satisfies ACamara);
      await ros?.close();
      ros = null;
      if (runner) runner.ros = publicador();
      if (m.url) {
        // el cliente Zenoh (con su propio WASM) solo se carga si se usa el puente
        const { RosBridge } = await import('./ros/bridge');
        const b = new RosBridge({ url: m.url, node: 'darsena' });
        await b.connect();
        await b.reasignar(remapActual);
        ros = b;
        if (runner) runner.ros = publicador();
        await conectarMandos(b, () => runner);
        // /darsena/pausa y /darsena/paso (hito 17)
        await conectarServicios(b, {
          pausar(si) {
            bucle.pausado = si;
            bucle.resincronizar();
            const t = (runner?.relojBase ?? 0) + (runner?.sim.time ?? 0);
            return si ? `en pausa en t = ${t.toFixed(3)} s` : `en marcha desde t = ${t.toFixed(3)} s`;
          },
          paso() {
            if (!bucle.pausado || !runner) return { ok: false, mensaje: 'la simulación no está en pausa: /darsena/pausa true' };
            paso();
            return { ok: true, mensaje: `t = ${(runner.relojBase + runner.sim.time).toFixed(4)} s` };
          },
        });
      }
    }
  } catch (err) {
    post({ t: 'error', msg: String((err as Error)?.message ?? err) });
  }
};
