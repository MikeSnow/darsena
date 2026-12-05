// Vista de Dársena: Three.js dibuja lo que calcula el Worker; aquí solo hay interfaz y teclado.
import { iniciarEditor, type Editor } from './view/editor';
import * as THREE from 'three';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';
import type { FromWorker, ToWorker } from './worker';
import type { EscenarioV2 } from './escenarios/escenario';
import { drawPixels } from './view/camera';
import { geomMesh } from './view/meshes';
import { CapasVista } from './view/depuracion';
import { actualizarSensores, actualizarTopics, prepararFallos, vaciarSensores } from './view/paneles';
import { zip } from './view/zip';

const $ = <T extends HTMLElement>(id: string) => document.getElementById(id) as T;
const parametros = new URLSearchParams(location.search);
const worker = new Worker(new URL('./worker.ts', import.meta.url), { type: 'module' });
const send = (m: ToWorker) => worker.postMessage(m);
worker.onerror = (e) => {
  console.error('worker:', e.message, e.filename, e.lineno);
  $('ros').textContent = `error en el simulador: ${e.message}`;
};

/** Ejemplos: las escenas predefinidas (src/core/escenas.ts). */
const EJEMPLOS: [string, string][] = [
  ['diferencial', 'Robot diferencial con lidar'],
  ['diferencial_3d', 'Robot diferencial con lidar 3D y cámara RGB-D'],
  ['ackermann', 'Coche Ackermann 1:10'],
  ['dron', 'Cuadricóptero'],
  ['brazo', 'Brazo de 6 GDL con pinza (URDF)'],
  ['brazo_mallas', 'Brazo de 6 GDL con colisiones de mallas STL'],
  ['mesa_rpo', 'Laboratorio RPO: mesa de aire'],
  ['orbita_rpo', 'Laboratorio RPO: órbita (Hill)'],
  ['orbita_dos', 'Laboratorio RPO: dos cazas, una estación (Hill)'],
  ['orbita_real', 'Laboratorio RPO: órbita real (J2, arrastre, Sol, sensores)'],
  ['cuadrupedo', 'Cuadrúpedo (rendimiento)'],
];

// ---------- escena 3D (z arriba, como MuJoCo y ROS)
THREE.Object3D.DEFAULT_UP.set(0, 0, 1);
// sin WebGL (aceleración por hardware desactivada, o la GPU del navegador caída) no hay vista: se dice cómo arreglarlo
let renderer: THREE.WebGLRenderer;
try {
  renderer = new THREE.WebGLRenderer({ antialias: true, canvas: $('vista') as HTMLCanvasElement, powerPreference: 'high-performance', preserveDrawingBuffer: false });
} catch (e) {
  const aviso = document.createElement('div');
  aviso.style.cssText = 'position:fixed;inset:0;display:grid;place-items:center;background:#070d1c;color:#e2e8f0;font:15px system-ui;z-index:99;padding:24px';
  aviso.innerHTML = `<div style="max-width:560px;line-height:1.5"><h2 style="color:#f87171;font-size:18px;text-transform:none;letter-spacing:0">Este navegador no puede dibujar en 3D (WebGL)</h2><p>Dársena necesita WebGL 2. Suele arreglarse así:</p><ul><li>Activa la <b>aceleración por hardware</b> (Chrome: <code>chrome://settings/system</code>; Edge: <code>edge://settings/system</code>) y reinicia el navegador.</li><li>Si estaba activada, <b>cierra del todo el navegador</b> y vuelve a abrirlo (a veces su proceso de la GPU se cae).</li><li>Prueba con <b>Edge</b> o <b>Chrome</b> actualizados.</li></ul><p style="color:#94a3b8;font-size:13px">${String((e as Error).message)}</p></div>`;
  document.body.append(aviso);
  throw e;
}
renderer.setPixelRatio(Math.min(2, window.devicePixelRatio));
const scene = new THREE.Scene();
scene.background = new THREE.Color(0x070d1c);
const camera = new THREE.PerspectiveCamera(55, 1, 0.01, 2000);
camera.position.set(-3, -4, 3.5);
const controls = new OrbitControls(camera, renderer.domElement);
controls.target.set(0, 0, 0.2);
scene.add(new THREE.HemisphereLight(0xdbeafe, 0x1e293b, 1.1));
const sun = new THREE.DirectionalLight(0xffffff, 1.4);
sun.position.set(3, -2, 6);
scene.add(sun);

let meshes: THREE.Mesh[] = [];
/** Rejilla de 1 m sobre el suelo (se ve la escala de un mundo grande). */
let rejilla: THREE.GridHelper | null = null;
// nube del lidar 3D (escena diferencial_3d)
const nubeGeom = new THREE.BufferGeometry();
const nubePts = new THREE.Points(nubeGeom, new THREE.PointsMaterial({ color: 0x22d3ee, size: 0.025 }));
nubePts.matrixAutoUpdate = false;
nubePts.visible = false;
scene.add(nubePts);
const scanGeom = new THREE.BufferGeometry();
const scanPts = new THREE.Points(scanGeom, new THREE.PointsMaterial({ color: 0xf59e0b, size: 0.04 }));
scene.add(scanPts);
// drones: una marca de color y su estela (un Crazyflie mide 9 cm: de lejos no se ve)
const COLORES_DRON = [0x22d3ee, 0xfbbf24, 0xa78bfa, 0x4ade80];
const ESTELA = 360;
const marcasDron: { marca: THREE.Mesh; estela: THREE.Line; puntos: Float32Array; n: number }[] = [];
function dibujarDrones(ps: number[][] | undefined) {
  ps ??= [];
  while (marcasDron.length > ps.length) {
    const m = marcasDron.pop()!;
    scene.remove(m.marca, m.estela);
  }
  ps.forEach((p, i) => {
    let m = marcasDron[i];
    if (!m) {
      const color = COLORES_DRON[i % COLORES_DRON.length];
      const marca = new THREE.Mesh(new THREE.SphereGeometry(0.045, 16, 12), new THREE.MeshBasicMaterial({ color, transparent: true, opacity: 0.45 }));
      const puntos = new Float32Array(3 * ESTELA);
      const g = new THREE.BufferGeometry();
      g.setAttribute('position', new THREE.BufferAttribute(puntos, 3));
      const estela = new THREE.Line(g, new THREE.LineBasicMaterial({ color }));
      estela.frustumCulled = false;
      scene.add(marca, estela);
      m = marcasDron[i] = { marca, estela, puntos, n: 0 };
    }
    m.marca.position.set(p[0], p[1], p[2]);
    // la estela: los últimos ESTELA puntos (se desplaza el búfer)
    m.puntos.copyWithin(0, 3);
    m.puntos.set(p, 3 * (ESTELA - 1));
    if (m.n === 0) for (let k = 0; k < ESTELA; k++) m.puntos.set(p, 3 * k);
    m.n++;
    (m.estela.geometry.getAttribute('position') as THREE.BufferAttribute).needsUpdate = true;
  });
}
// capas de depuración: marcos, centros de masa, inercias y contactos
const capasVista = new CapasVista(scene);
const capasIds = { marcos: 'dep-marcos', cdm: 'dep-cdm', inercias: 'dep-inercias', contactos: 'dep-contactos' } as const;
const pedirCapas = () => send({ t: 'depuracion', capas: { marcos: $<HTMLInputElement>(capasIds.marcos).checked, cdm: $<HTMLInputElement>(capasIds.cdm).checked, inercias: $<HTMLInputElement>(capasIds.inercias).checked, contactos: $<HTMLInputElement>(capasIds.contactos).checked } });
for (const id of Object.values(capasIds)) $<HTMLInputElement>(id).onchange = pedirCapas;

// ---------- mensajes del Worker
let lastScan: Float32Array | null = null;
// la cámara del robot la renderiza el Worker (10 Hz de tiempo simulado); aquí solo se muestra
const camCtx = $<HTMLCanvasElement>('camara').getContext('2d')!;
const rgbdCtx = $<HTMLCanvasElement>('rgbd').getContext('2d')!;
let ultimaRgbd: Extract<FromWorker, { t: 'rgbd' }> | null = null;
let nubeNueva = false;
let robotPose: THREE.Matrix4 | null = null;
let ultimoFrame: Extract<FromWorker, { t: 'frame' }> | null = null;
/** Vista a la que ir en la próxima carga (al abrir un escenario; no al recargar en caliente ni al reiniciar). */
let encuadre: EscenarioV2 | null = null;
let primeraArticulacion: string | undefined;
/** Manda una medida al servidor local (si lo hay), para leerla sin depurador conectado al navegador. */
const informar = (datos: unknown) => void fetch('./api/informe', { method: 'POST', body: JSON.stringify(datos) }).catch(() => {});
worker.onmessage = (e: MessageEvent<FromWorker>) => {
  const m = e.data;
  if (m.t === 'loaded') {
    meshes.forEach((x) => scene.remove(x));
    meshes = m.geoms.map((g) => {
      const mesh = geomMesh(g) ?? new THREE.Mesh();
      scene.add(mesh);
      return mesh;
    });
    if (rejilla) scene.remove(rejilla);
    rejilla = null;
    const suelo = m.geoms.find((g) => g.type === 0 && !g.oculto);
    if (suelo) {
      const lado = 2 * Math.max(suelo.size[0] || 10, suelo.size[1] || 10);
      rejilla = new THREE.GridHelper(lado, Math.min(400, Math.round(lado)), 0x334155, 0x1e293b);
      rejilla.rotation.x = Math.PI / 2;
      rejilla.position.z = 0.001;
      rejilla.matrixAutoUpdate = true;
      scene.add(rejilla);
    }
    $('dt').textContent = `${(m.dt * 1000).toFixed(1)} ms`;
    // fuera el barrido del lidar de la escena anterior
    lastScan = null;
    scanPts.visible = false;
    nubePts.visible = false;
    if (!m.traspaso) {
      vaciarSensores();
      $('rgbd-panel').hidden = true;
      $('tarjeta-camara').hidden = true;
      if (encuadre) encuadrar(encuadre);
      encuadre = null;
    }
    primeraArticulacion = m.articulaciones[0]?.nombre;
    prepararFallos(m.fallos, (texto) => send({ t: 'fallo', texto }));
    editor?.alCargar(m.elementos, m.articulaciones);
  } else if (m.t === 'frame') {
    ultimoFrame = m;
    capasVista.dibujar(m.depuracion ?? null);
    if (m.depuracion) $('dep-resumen').textContent = `${m.depuracion.marcos.length} marcos · ${m.depuracion.cdm.length} cuerpos con masa${m.depuracion.total ? ` (${m.depuracion.total.masa.toFixed(2)} kg)` : ''} · ${m.depuracion.contactos.length} contactos (${m.depuracion.contactos.reduce((a, c) => a + c.fuerza, 0).toFixed(1)} N)`;
    const M = new THREE.Matrix4();
    meshes.forEach((mesh, i) => {
      const R = m.xmat.subarray(9 * i, 9 * i + 9);
      const p = m.xpos.subarray(3 * i, 3 * i + 3);
      M.set(R[0], R[1], R[2], p[0], R[3], R[4], R[5], p[1], R[6], R[7], R[8], p[2], 0, 0, 0, 1);
      mesh.matrix.copy(M);
    });
    editor?.trasMallas();
    dibujarDrones(m.drones);
    if (m.robot) {
      const [w, x, y, z] = m.robot.q;
      robotPose = new THREE.Matrix4().compose(new THREE.Vector3(...m.robot.p), new THREE.Quaternion(x, y, z, w), new THREE.Vector3(1, 1, 1));
    } else robotPose = null;
    lastScan = m.scan;
    $('t').textContent = `${m.time.toFixed(2)} s`;
    $('hz').textContent = `${Math.round(m.physHz)} Hz`;
    $('rtf').textContent = `${m.rtf.toFixed(3)}×${m.reloj.esperandoMando ? ' · esperando mando' : ''}`;
    const j = m.reloj.jitter;
    $('jitter').textContent = m.reloj.modo === 'real' ? `${j.p50.toFixed(2)} / ${j.p99.toFixed(2)} ms` : '—';
    $('jitter-max').textContent = m.reloj.modo === 'real' ? `${j.max.toFixed(2)} ms` : '—';
    $('resinc').textContent = String(m.reloj.resincronizaciones);
    $('espera').textContent = `${m.reloj.espera}${Number.isFinite(m.reloj.granularidadMs) ? ` (dormir ≈ ${m.reloj.granularidadMs.toFixed(1)} ms)` : ''}`;
    $('aislado').textContent = m.aislado ? 'sí' : 'no (web pública)';
    if (!!m.ros?.connected !== !!rosStats?.connected || m.ros?.sent !== rosStats?.sent) {
      rosStats = m.ros;
      pintarRos();
    }
    $('ros').textContent = m.ros
      ? `conectado · ${m.ros.hashes} tipos conocidos · ${m.ros.sent} enviados · ${m.ros.received} recibidos${m.ros.pending.length ? ` · esperando hash de: ${m.ros.pending.map((p) => p.split('::')[3].replace(/_$/, '')).join(', ')}` : ''}`
      : 'sin conectar';
  } else if (m.t === 'topics') {
    actualizarSensores(m.vistas, m.salidas);
    actualizarTopics(m.entradas, m.salidas, (original, nuevo) => (editor ? editor.reasignar(original, nuevo) : send({ t: 'remap', mapa: { [original]: nuevo } })), primeraArticulacion);
    editor?.alArticulaciones(m.articulaciones);
    $('tarea').hidden = !m.tarea;
    $('tarea').textContent = m.tarea ? `▶ ${m.tarea}` : '';
  } else if (m.t === 'mcap') {
    guardar(`darsena-${m.scene}-${sello()}.mcap`, m.bytes, 'application/octet-stream');
    $('mcap-nota').textContent = `Grabado: ${m.resumen}`;
  } else if (m.t === 'csv') {
    guardar(`darsena-${m.scene}-${sello()}.csv`, m.text);
  } else if (m.t === 'mjcf') {
    guardar(`darsena-${archivoDe(m.scene)}-mujoco.zip`, zip([['modelo.xml', m.xml], ...m.archivos]), 'application/zip');
  } else if (m.t === 'rgbd') {
    $('rgbd-panel').hidden = false;
    rgbdCtx.putImageData(new ImageData(m.rgba as unknown as Uint8ClampedArray<ArrayBuffer>, m.width, m.height), 0, 0);
    $('rgbd-hz').textContent = `${m.hz} · ${m.ms.toFixed(0)} ms por foto (${m.desglose})`;
    ultimaRgbd = m;
  } else if (m.t === 'nube') {
    nubeGeom.setAttribute('position', new THREE.BufferAttribute(m.xyz, 3));
    nubeGeom.computeBoundingSphere();
    nubeNueva = true;
  } else if (m.t === 'camera') {
    $('tarjeta-camara').hidden = false;
    drawPixels(camCtx, m.width, m.height, m.pixels);
  } else if (m.t === 'bench') {
    $('bench').textContent = `${m.steps} pasos en ${m.ms.toFixed(0)} ms → ${Math.round(m.hz)} Hz`;
  } else if (m.t === 'error') {
    if (/remote api|timeout|websocket/i.test(m.msg)) ultimoIntento = performance.now() - 9000; // reintenta en unos 3 s
    $('ros').textContent = `error: ${m.msg}`;
    $('ed-estado').textContent = `error: ${m.msg.split('\n')[0]}`;
  }
};
const sello = () => new Date().toISOString().slice(0, 19).replace(/[:T]/g, '-');
const archivoDe = (n: string) => n.toLowerCase().normalize('NFD').replace(/[^a-z0-9]+/g, '-').replace(/^-|-$/g, '').slice(0, 40) || 'escena';

/** La nube del lidar 3D va en el marco del lidar: se coloca con la pose del robot (el lidar está 14 cm encima). */
function updateNube() {
  if (!nubeNueva && !nubePts.visible) return;
  if (!robotPose || !nubeGeom.getAttribute('position')) {
    nubePts.visible = false;
    return;
  }
  nubePts.matrix.copy(robotPose).multiply(new THREE.Matrix4().makeTranslation(0, 0, 0.14));
  nubePts.visible = true;
  nubeNueva = false;
}

function updateScan() {
  if (!lastScan || !robotPose) {
    scanPts.visible = false;
    return;
  }
  const n = lastScan.length;
  const pos = new Float32Array(n * 3);
  for (let i = 0; i < n; i++) {
    const r = lastScan[i];
    if (!Number.isFinite(r)) continue;
    const a = -Math.PI + (i * 2 * Math.PI) / n;
    pos.set([0.05 + r * Math.cos(a), r * Math.sin(a), 0.07], 3 * i); // el lidar va 5 cm por delante y 7 cm por encima del centro
  }
  scanGeom.setAttribute('position', new THREE.BufferAttribute(pos, 3));
  scanPts.matrixAutoUpdate = false;
  scanPts.matrix.copy(robotPose);
  scanPts.visible = true;
}

// ---------- teclado (WASD / flechas) para los vehículos; espacio: pausa
const keys = new Set<string>();
const enCampo = (ev: KeyboardEvent) => ['INPUT', 'SELECT', 'TEXTAREA'].includes((ev.target as HTMLElement).tagName);
window.addEventListener('keydown', (e: KeyboardEvent) => {
  if (enCampo(e)) return;
  if (e.key === ' ') {
    e.preventDefault();
    pausar(!pausado);
    return;
  }
  keys.add(e.key.toLowerCase());
});
window.addEventListener('keyup', (e: KeyboardEvent) => keys.delete(e.key.toLowerCase()));
let lastTwist = '';
function teleop() {
  const k = (...ks: string[]) => (ks.some((x) => keys.has(x)) ? 1 : 0);
  const f = k('w', 'arrowup') - k('s', 'arrowdown');
  const t = k('a', 'arrowleft') - k('d', 'arrowright');
  const up = k('r', 'pageup') - k('f', 'pagedown'); // dron: subir y bajar
  const side = k('q') - k('e'); // dron: de lado
  const tw = { v: [0.6 * f, 0.6 * side, 0.6 * up] as [number, number, number], w: 1.5 * t };
  const key = JSON.stringify(tw);
  if (key !== lastTwist) {
    lastTwist = key;
    send({ t: 'twist', ...tw });
  }
}

// ---------- barra: pausa, reiniciar, exportar
let pausado = false;
const velocidad = () => Number($<HTMLInputElement>('velocidad').value);
function pausar(si: boolean) {
  pausado = si;
  send({ t: 'speed', speed: velocidad(), paused: si });
  $('play').textContent = si ? '▶' : '⏸';
  $('play').classList.toggle('activo', si);
}
$('play').onclick = () => pausar(!pausado);
/** Escena actual sin editor (sin servidor local): una escena predefinida por su nombre. */
let escenaSinEditor = 'diferencial';
$('reiniciar').onclick = () => (editor ? editor.reiniciar() : send({ t: 'load', scene: escenaSinEditor, seed: 1 }));
$<HTMLInputElement>('velocidad').oninput = () => {
  $('velocidad-txt').textContent = `${velocidad()}×`;
  send({ t: 'speed', speed: velocidad(), paused: pausado });
};
$<HTMLSelectElement>('exportar').onchange = (e) => {
  const sel = e.target as HTMLSelectElement;
  const v = sel.value;
  sel.value = '';
  if (v === 'json') {
    const esc = editor?.actual ?? { version: 2, nombre: escenaSinEditor, categoria: 'terrestre', mundo: { tipo: 'predefinido', escena: escenaSinEditor } };
    guardar(`${archivoDe(esc.nombre)}.json`, JSON.stringify(esc, null, 1), 'application/json');
  } else if (v === 'mjcf') send({ t: 'exportar' });
  else if (v === 'video') void grabarVideo();
};
$<HTMLSelectElement>('reloj').onchange = (e) => {
  const v = (e.target as HTMLSelectElement).value;
  send({ t: 'reloj', modo: v === 'eco' ? 'real' : (v as 'real' | 'lockstep' | 'rapido'), eco: v === 'eco', periodo: 0.002 });
  $('lockstep-nota').hidden = v !== 'lockstep';
};
const pedirRgbd = () => send({ t: 'rgbd', vista: $<HTMLSelectElement>('rgbd-vista').value as 'color' | 'profundidad' | 'etiquetas', medir: parametros.get('medir') === 'rgbd' });
$<HTMLSelectElement>('rgbd-vista').onchange = pedirRgbd;
pedirRgbd();
$('bench-btn').onclick = () => send({ t: 'bench', steps: 20000 });
let grabando = false;
let grabandoMcap = false;
$('mcap-btn').onclick = () => {
  grabandoMcap = !grabandoMcap;
  send({ t: 'mcap', on: grabandoMcap });
  $('mcap-btn').textContent = grabandoMcap ? '■ Parar y descargar MCAP' : '● Grabar MCAP (Foxglove, ros2 bag)';
};
$('grabar-btn').onclick = () => {
  grabando = !grabando;
  send({ t: 'grabar', on: grabando });
  $('grabar-btn').textContent = grabando ? '■ Parar y descargar CSV' : '● Grabar datos (CSV)';
};

// ---------- vídeo de la vista (MediaRecorder sobre el lienzo)
let grabadora: MediaRecorder | null = null;
/**
 * Graba la vista a 30 fps en WebM. Sin `segundos`, hasta que se pulse otra vez; con `subir`, al terminar se manda al
 * servidor local (videos/<nombre>.webm) en vez de descargarse.
 */
async function grabarVideo(segundos?: number, subir?: string) {
  if (grabadora) {
    grabadora.stop();
    return;
  }
  const flujo = renderer.domElement.captureStream(30);
  const tipo = ['video/webm;codecs=vp9', 'video/webm;codecs=vp8', 'video/webm'].find((t) => MediaRecorder.isTypeSupported(t)) ?? 'video/webm';
  const g = new MediaRecorder(flujo, { mimeType: tipo, videoBitsPerSecond: 8_000_000 });
  const trozos: Blob[] = [];
  g.ondataavailable = (e) => e.data.size && trozos.push(e.data);
  const fin = new Promise<void>((ok) => (g.onstop = () => ok()));
  g.start(1000);
  grabadora = g;
  const t0 = performance.now();
  const aviso = $('grabando');
  aviso.hidden = false;
  const reloj = setInterval(() => (aviso.textContent = `● grabando ${((performance.now() - t0) / 1000).toFixed(0)} s (Exportar → Vídeo para parar)`), 500);
  $('video-btn').textContent = '■ Parar y guardar el vídeo';
  if (segundos) setTimeout(() => g.state !== 'inactive' && g.stop(), segundos * 1000);
  await fin;
  clearInterval(reloj);
  aviso.hidden = true;
  grabadora = null;
  $('video-btn').textContent = '● Grabar vídeo de la vista (WebM)';
  const blob = new Blob(trozos, { type: 'video/webm' });
  if (subir) {
    const r = await fetch(`./api/video?nombre=${encodeURIComponent(subir)}`, { method: 'POST', body: blob }).catch(() => null);
    informar({ medida: 'video', nombre: subir, bytes: blob.size, ok: !!r?.ok, segundos: (performance.now() - t0) / 1000 });
  } else guardar(`darsena-${archivoDe(editor?.actual?.nombre ?? escenaSinEditor)}-${sello()}.webm`, new Uint8Array(await blob.arrayBuffer()), 'video/webm');
}
$('video-btn').onclick = () => void grabarVideo();

/** Descarga un fichero; dentro de la app Android de Próxima usa su puente (los WebView no descargan blobs). */
function guardar(nombre: string, texto: string | Uint8Array, tipo = 'text/csv') {
  type Puente = { saveText(n: string, m: string, t: string): void };
  const w = window as unknown as { ProximaAndroid?: Puente; parent: { ProximaAndroid?: Puente } };
  const puente =
    w.ProximaAndroid ??
    (() => {
      try {
        return w.parent.ProximaAndroid;
      } catch {
        return undefined;
      }
    })();
  if (puente && typeof texto === 'string') return puente.saveText(nombre, tipo, texto);
  const a = document.createElement('a');
  a.href = URL.createObjectURL(new Blob([texto as BlobPart], { type: tipo }));
  a.download = nombre;
  a.click();
  setTimeout(() => URL.revokeObjectURL(a.href), 1000);
}

// ---------- ROS en la barra: el puente (zenohd en WSL), la conexión de la página y los nodos; arrancar y conectar
interface EstadoLocal {
  puente: boolean;
  router: boolean;
  wsUrl?: string;
}
let estadoLocal: EstadoLocal | null = null;
let nodosRos: string[] = [];
let rosStats: Extract<FromWorker, { t: 'frame' }>['ros'] = null;
/** La página quiere estar conectada (se reintenta si el primer intento falla: el puente tarda en aceptar). */
let quiereRos = false;
let ultimoIntento = 0;
let arrancando = -Infinity;
const urlRos = () => $<HTMLInputElement>('ros-url').value || estadoLocal?.wsUrl || 'ws://localhost:10000';
function conectarRos() {
  quiereRos = true;
  ultimoIntento = performance.now();
  send({ t: 'ros', url: urlRos() });
}
function pintarRos() {
  if (!estadoLocal && !rosStats) return;
  $('ros-pildora').hidden = false;
  const punto = $('ros-punto');
  const texto = $('ros-texto');
  const accion = $<HTMLButtonElement>('ros-accion');
  const nodos = nodosRos.filter((n) => !/darsena/.test(n));
  if (rosStats?.connected) {
    punto.className = 'punto verde';
    texto.textContent = `conectado · ${nodos.length} nodo${nodos.length === 1 ? '' : 's'} · ↑${rosStats.sent} ↓${rosStats.received}`;
    accion.hidden = false;
    accion.textContent = 'Desconectar';
  } else if (estadoLocal?.puente) {
    punto.className = quiereRos ? 'punto ambar' : 'punto ambar';
    texto.textContent = quiereRos ? 'conectando…' : 'puente en marcha · sin conectar';
    accion.hidden = quiereRos;
    accion.textContent = '▶ Conectar';
  } else if (estadoLocal) {
    const arr = performance.now() - arrancando < 30000;
    punto.className = arr ? 'punto ambar' : 'punto rojo';
    texto.textContent = arr ? 'arrancando el puente en WSL…' : 'parado';
    accion.hidden = arr;
    accion.textContent = '▶ Arrancar ROS';
  }
  $('ros-pildora').title = `Puente zenohd: ${estadoLocal?.puente ? 'en marcha' : 'parado'}\nPágina: ${rosStats?.connected ? 'conectada' : 'sin conectar'}\nNodos ROS: ${nodosRos.length ? nodosRos.join(', ') : 'ninguno'}\n(clic: topics)`;
}
async function local() {
  const r = await fetch('./api/estado', { cache: 'no-store' }).catch(() => null);
  if (!r?.ok) return; // web pública o servidor de desarrollo: sin API local
  const e = (await r.json()) as EstadoLocal;
  estadoLocal = e;
  // la URL que de verdad responde (si WSL dejó de reenviar localhost, la de su IP)
  if (e.wsUrl && !rosUrl && $<HTMLInputElement>('ros-url').value === 'ws://localhost:10000') $<HTMLInputElement>('ros-url').value = e.wsUrl;
  $('local').hidden = false;
  $('local-puente').textContent = e.puente ? 'en marcha' : e.router ? 'arrancando…' : 'parado';
  $('local-puente-btn').hidden = e.puente;
  if (e.puente) {
    nodosRos = ((await (await fetch('./api/ros/nodos')).json()) as { nodos: string[] }).nodos;
    $('local-nodos').textContent = nodosRos.length ? nodosRos.join(', ') : 'ninguno';
    // recién arrancado o primer intento fallido: (re)conectar
    if (quiereRos && !rosStats?.connected && performance.now() - ultimoIntento > 12000) conectarRos();
  } else $('local-nodos').textContent = '—';
  pintarRos();
  setTimeout(() => void local(), 3000);
}
async function arrancarRos() {
  arrancando = performance.now();
  quiereRos = true;
  pintarRos();
  await fetch('./api/puente/arrancar', { method: 'POST' });
}
$('local-puente-btn').onclick = () => void arrancarRos();
$('ros-accion').onclick = () => {
  if (rosStats?.connected) {
    quiereRos = false;
    send({ t: 'ros', url: null });
  } else if (estadoLocal?.puente) conectarRos();
  else void arrancarRos();
  pintarRos();
};
$('ros-pildora').onclick = () => (document.querySelector('#sim-tabs button[data-pane=ros]') as HTMLButtonElement).click();
void local();

// ?ros=ws://…: se conecta solo al puente al cargar (para pruebas y ejemplos); ?ros=auto: arranca el puente si hace
// falta y se conecta
const rosUrl = parametros.get('ros');
if (rosUrl === 'auto') {
  quiereRos = true;
  void (async () => {
    for (let i = 0; i < 20 && !estadoLocal; i++) await new Promise((ok) => setTimeout(ok, 300));
    const e = estadoLocal as EstadoLocal | null;
    if (e && !e.puente) await arrancarRos();
    else conectarRos();
  })();
} else if (rosUrl) {
  $<HTMLInputElement>('ros-url').value = rosUrl;
  conectarRos();
}
$('ros-btn').onclick = () => conectarRos();

// ?lienzo=1280x720: la vista a ese tamaño fijo (los vídeos salen así); ?limpio=1: solo la vista, sin paneles
const lienzo = /^(\d+)x(\d+)$/.exec(parametros.get('lienzo') ?? '');
if (parametros.get('limpio')) document.body.classList.add('limpio');
// ?compacto=1: sin los paneles laterales ni las herramientas del editor (ventanas estrechas, vídeos)
if (parametros.get('compacto')) document.body.classList.add('compacto');
if (lienzo) renderer.setPixelRatio(1);
function resize() {
  const c = renderer.domElement;
  const w = lienzo ? Number(lienzo[1]) : c.clientWidth;
  const h = lienzo ? Number(lienzo[2]) : c.clientHeight;
  if (c.width !== w || c.height !== h) {
    renderer.setSize(w, h, false);
    camera.aspect = w / h;
    camera.updateProjectionMatrix();
  }
}
/** Órbita lenta de la cámara alrededor de su objetivo (?orbitar=grados por segundo: para los vídeos de las demos). */
const orbitar = Number(parametros.get('orbitar') ?? 0);
let tOrbita = performance.now();
renderer.setAnimationLoop(() => {
  resize();
  teleop();
  updateScan();
  updateNube();
  if (orbitar) {
    const ahora = performance.now();
    const a = ((orbitar * Math.PI) / 180) * ((ahora - tOrbita) / 1000);
    tOrbita = ahora;
    const d = camera.position.clone().sub(controls.target);
    d.applyAxisAngle(new THREE.Vector3(0, 0, 1), a);
    camera.position.copy(controls.target).add(d);
  }
  controls.update();
  renderer.render(scene, camera);
});

/** Vista inicial: la del escenario si la trae; si no, adaptada al tamaño de cada ejemplo (la mesa de aire mide 60 cm). */
function encuadrar(e: EscenarioV2) {
  const vistas: Record<string, [number[], number[]]> = {
    mesa_rpo: [[-0.55, -0.75, 0.8], [0, 0, 0]],
    orbita_rpo: [[-2.5, -5.5, 3], [0, -1.5, 0]],
    orbita_real: [[-2.5, -5.5, 3], [0, -1.5, 0]],
    orbita_dos: [[-6, -2, 4], [0, 0, 0]],
    brazo_mallas: [[1.3, -1.1, 1.2], [0.3, 0, 0.55]],
    brazo: [[1.3, -1.1, 1.2], [0.3, 0, 0.55]],
    dron: [[-4, -6, 4], [0, 0, 1]],
    ackermann: [[-4, -5, 4], [0, 0, 0.2]],
  };
  const base = e.mundo.tipo === 'predefinido' ? e.mundo.escena : '';
  const [pos, obj] = e.vista ? [e.vista.desde, e.vista.hacia] : (vistas[base] ?? [[-3, -4, 3.5], [0, 0, 0.2]]);
  camera.position.set(pos[0], pos[1], pos[2]);
  controls.target.set(obj[0], obj[1], obj[2]);
  controls.update();
}

// paneles de la simulación (abajo): una pestaña a la vez; «Paneles ▾» los pliega
{
  const panel = $('sim-panel');
  const pestañas = [...document.querySelectorAll<HTMLButtonElement>('#sim-tabs button')];
  const mostrarPane = (n: string | null) => {
    panel.hidden = !n;
    pestañas.forEach((b) => b.classList.toggle('activo', b.dataset.pane === n));
    document.querySelectorAll<HTMLElement>('#sim-panel .pane').forEach((p) => (p.hidden = p.dataset.pane !== n));
    localStorage.setItem('darsena.pane', n ?? '');
  };
  const guardado = localStorage.getItem('darsena.pane');
  let ultimo = guardado && pestañas.some((b) => b.dataset.pane === guardado) ? guardado : 'sensores';
  pestañas.forEach((b) => (b.onclick = () => (panel.hidden || b.dataset.pane !== ultimo ? mostrarPane((ultimo = b.dataset.pane!)) : mostrarPane(null))));
  $('sim-plegar').onclick = () => mostrarPane(panel.hidden ? ultimo : null);
  mostrarPane(guardado === '' ? null : ultimo);
}

// bordes de los paneles: se arrastran para cambiar su tamaño (se recuerda; doble clic: el de por defecto)
{
  const VARS: Record<string, string> = { izq: 'ancho-izq', der: 'ancho-der', sim: 'alto-sim' };
  const tam = JSON.parse(localStorage.getItem('darsena.tamanos') ?? '{}') as Record<string, number>;
  const aplicar = () => {
    for (const [k, v] of Object.entries(VARS)) {
      if (tam[k]) document.body.style.setProperty(`--${v}`, `${tam[k]}px`);
      else document.body.style.removeProperty(`--${v}`);
    }
    localStorage.setItem('darsena.tamanos', JSON.stringify(tam));
  };
  aplicar();
  for (const t of document.querySelectorAll<HTMLElement>('.tirador')) {
    const k = t.dataset.tira!;
    t.onpointerdown = (ev) => {
      ev.preventDefault();
      t.setPointerCapture(ev.pointerId);
      t.classList.add('arrastrando');
      const panel = $('sim-panel');
      if (k === 'sim' && panel.hidden) $('sim-plegar').click();
      t.onpointermove = (e) => {
        if (k === 'izq') tam.izq = Math.max(150, Math.min(700, e.clientX));
        else if (k === 'der') tam.der = Math.max(200, Math.min(800, window.innerWidth - e.clientX));
        else tam.sim = Math.max(60, Math.min(window.innerHeight * 0.75, panel.getBoundingClientRect().bottom - e.clientY));
        aplicar();
      };
      t.onpointerup = () => {
        t.onpointermove = null;
        t.classList.remove('arrastrando');
      };
    };
    t.ondblclick = () => {
      delete tam[k];
      aplicar();
    };
  }
}

// ---------- editor de escenarios (con el servidor local) y escena inicial
let editor: Editor | null = null;
// escena inicial desde la URL (?escena=mesa_rpo, ?escena=escenario:ur5e-ajedrez, ?escena=modelo:go2)
const inicial = parametros.get('escena') ?? 'diferencial';
void iniciarEditor({
  cargar: (e, caliente) => send({ t: 'load', scene: e, seed: e.semilla ?? 1, caliente }),
  mover: (clave, pos, rpy) => send({ t: 'pose', clave, pos, rpy }),
  articulacion: (nombre, valor) => send({ t: 'articulacion', nombre, valor }),
  remap: (mapa) => send({ t: 'remap', mapa }),
  alAbrir: (e) => (encuadre = e),
  ejemplos: EJEMPLOS,
  camara: camera,
  lienzo: renderer.domElement,
  mallas: () => meshes,
  escena: scene,
  controles: controls,
}).then(async (e) => {
  editor = e;
  if (e) await e.abrir(inicial);
  else {
    // sin servidor local (web pública): solo los ejemplos
    const sel = $<HTMLSelectElement>('abrir');
    sel.replaceChildren(new Option('Abrir…', ''), ...EJEMPLOS.map(([k, n]) => new Option(n, k)));
    sel.onchange = () => {
      if (!sel.value) return;
      escenaSinEditor = sel.value;
      encuadre = { version: 2, nombre: sel.value, categoria: 'terrestre', mundo: { tipo: 'predefinido', escena: sel.value } };
      send({ t: 'load', scene: sel.value, seed: 1 });
    };
    escenaSinEditor = EJEMPLOS.some(([k]) => k === inicial) ? inicial : 'diferencial';
    sel.value = escenaSinEditor;
    sel.dispatchEvent(new Event('change'));
  }
  // ?grabar=segundos&nombre=x: graba un vídeo de la vista y lo deja en videos/ (servidor local): las demos
  const grabar = Number(parametros.get('grabar') ?? 0);
  if (grabar) setTimeout(() => void grabarVideo(grabar, parametros.get('nombre') ?? 'demo'), Number(parametros.get('espera') ?? 3) * 1000);
});

// ?reloj=real|lockstep|rapido|eco: modo de reloj inicial
const relojUrl = parametros.get('reloj');
if (relojUrl) {
  $<HTMLSelectElement>('reloj').value = relojUrl;
  $<HTMLSelectElement>('reloj').dispatchEvent(new Event('change'));
}
// ?medir=tiempo-real&duracion=60: al cabo de ese tiempo de pared manda RTF y jitter al servidor local
const medir = parametros.get('medir');
if (medir) {
  const sin = (parametros.get('sin') ?? '').split(',');
  send({ t: 'experimento', sinCamara: sin.includes('camara'), sinVista: sin.includes('vista') });
  const s = Number(parametros.get('duracion') ?? '60');
  // la ventana empieza a los 5 s (carga de la escena y calentamiento del compilador de WASM)
  let inicio = { t: 0, pared: 0 };
  setTimeout(() => {
    send({ t: 'reloj', modo: 'real', eco: relojUrl === 'eco', periodo: 0.002 });
    inicio = { t: ultimoFrame?.time ?? 0, pared: performance.now() };
  }, 5000);
  setTimeout(() => {
    // RTF medio de toda la ventana (el del panel es el del último segundo)
    const rtfMedio = ((ultimoFrame?.time ?? 0) - inicio.t) / ((performance.now() - inicio.pared) / 1000);
    // GPU que usa WebGL (en un portátil con dos, el navegador puede elegir la integrada)
    const gl = new OffscreenCanvas(4, 4).getContext('webgl2', { powerPreference: 'high-performance' });
    const info = gl?.getExtension('WEBGL_debug_renderer_info');
    const gpu = gl && info ? String(gl.getParameter(info.UNMASKED_RENDERER_WEBGL)) : null;
    informar({ medida: medir, gpu, sin: parametros.get('sin'), escena: inicial, segundos: s, oculta: document.hidden, aislado: crossOriginIsolated, t: ultimoFrame?.time, rtf: ultimoFrame?.rtf, rtfMedio, reloj: ultimoFrame?.reloj, rgbd: ultimaRgbd ? { hz: ultimaRgbd.hz, error: ultimaRgbd.error, ms: ultimaRgbd.ms, desglose: ultimaRgbd.desglose } : null, navegador: navigator.userAgent });
    // medida hecha: en pausa, para no seguir ocupando un núcleo si la pestaña se queda abierta
    pausar(true);
    $('rtf').textContent = 'medida enviada; simulación en pausa';
  }, 5000 + s * 1000);
}
