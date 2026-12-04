// Vista de Dársena: Three.js dibuja lo que calcula el Worker; aquí solo hay interfaz y teclado.
import { iniciarEditor, type Editor } from './view/editor';
import * as THREE from 'three';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';
import type { FromWorker, ToWorker } from './worker';
import { drawPixels } from './view/camera';
import { geomMesh } from './view/meshes';
import { CapasVista } from './view/depuracion';

const $ = <T extends HTMLElement>(id: string) => document.getElementById(id) as T;
const worker = new Worker(new URL('./worker.ts', import.meta.url), { type: 'module' });
const send = (m: ToWorker) => worker.postMessage(m);
worker.onerror = (e) => {
  console.error('worker:', e.message, e.filename, e.lineno);
  $('ros').textContent = `error en el simulador: ${e.message}`;
};

// ---------- escena 3D (z arriba, como MuJoCo y ROS)
THREE.Object3D.DEFAULT_UP.set(0, 0, 1);
const renderer = new THREE.WebGLRenderer({ antialias: true, canvas: $('vista') as HTMLCanvasElement, powerPreference: 'high-performance' });
renderer.setPixelRatio(Math.min(2, window.devicePixelRatio));
const scene = new THREE.Scene();
scene.background = new THREE.Color(0x070d1c);
const camera = new THREE.PerspectiveCamera(55, 1, 0.01, 200);
camera.position.set(-3, -4, 3.5);
const controls = new OrbitControls(camera, renderer.domElement);
controls.target.set(0, 0, 0.2);
scene.add(new THREE.HemisphereLight(0xdbeafe, 0x1e293b, 1.1));
const sun = new THREE.DirectionalLight(0xffffff, 1.4);
sun.position.set(3, -2, 6);
scene.add(sun);

let meshes: THREE.Mesh[] = [];
// nube del lidar 3D (escena diferencial_3d)
const nubeGeom = new THREE.BufferGeometry();
const nubePts = new THREE.Points(nubeGeom, new THREE.PointsMaterial({ color: 0x22d3ee, size: 0.025 }));
nubePts.matrixAutoUpdate = false;
nubePts.visible = false;
scene.add(nubePts);
const scanGeom = new THREE.BufferGeometry();
const scanPts = new THREE.Points(scanGeom, new THREE.PointsMaterial({ color: 0xf59e0b, size: 0.04 }));
scene.add(scanPts);
// capas de depuración (hito 17): marcos, centros de masa, inercias y contactos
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
    $('dt').textContent = `${(m.dt * 1000).toFixed(1)} ms`;
    // fuera el barrido del lidar de la escena anterior
    lastScan = null;
    scanPts.visible = false;
    nubePts.visible = false;
    // en una recarga en caliente la vista se queda donde estaba
    if (!m.traspaso) encuadrar(selEscena.value);
    editor?.alCargar(m.elementos);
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
    $('ros').textContent = m.ros
      ? `conectado · ${m.ros.hashes} tipos conocidos · ${m.ros.sent} enviados · ${m.ros.received} recibidos${m.ros.pending.length ? ` · esperando hash de: ${m.ros.pending.map((p) => p.split('::')[3].replace(/_$/, '')).join(', ')}` : ''}`
      : 'sin conectar';
  } else if (m.t === 'mcap') {
    guardar(`darsena-${m.scene}-${new Date().toISOString().slice(0, 19).replace(/[:T]/g, '-')}.mcap`, m.bytes, 'application/octet-stream');
    $('mcap-nota').textContent = `Grabado: ${m.resumen}`;
  } else if (m.t === 'csv') {
    guardar(`darsena-${m.scene}-${new Date().toISOString().slice(0, 19).replace(/[:T]/g, '-')}.csv`, m.text);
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
    drawPixels(camCtx, m.width, m.height, m.pixels);
  } else if (m.t === 'bench') {
    $('bench').textContent = `${m.steps} pasos en ${m.ms.toFixed(0)} ms → ${Math.round(m.hz)} Hz`;
  } else if (m.t === 'error') {
    $('ros').textContent = `error: ${m.msg}`;
  }
};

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

// ---------- teclado (WASD / flechas) para el robot diferencial
const keys = new Set<string>();
window.addEventListener('keydown', (e: KeyboardEvent) => keys.add(e.key.toLowerCase()));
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

// ---------- interfaz
$<HTMLSelectElement>('escena').onchange = (e) => send({ t: 'load', scene: (e.target as HTMLSelectElement).value, seed: 1 });
$<HTMLInputElement>('velocidad').oninput = (e) => send({ t: 'speed', speed: Number((e.target as HTMLInputElement).value), paused: false });
$<HTMLSelectElement>('reloj').onchange = (e) => {
  const v = (e.target as HTMLSelectElement).value;
  send({ t: 'reloj', modo: v === 'eco' ? 'real' : (v as 'real' | 'lockstep' | 'rapido'), eco: v === 'eco', periodo: 0.002 });
  $('lockstep-nota').hidden = v !== 'lockstep';
};
const pedirRgbd = () => send({ t: 'rgbd', vista: $<HTMLSelectElement>('rgbd-vista').value as 'color' | 'profundidad' | 'etiquetas', medir: new URLSearchParams(location.search).get('medir') === 'rgbd' });
$<HTMLSelectElement>('rgbd-vista').onchange = pedirRgbd;
pedirRgbd();
$('fallo-btn').onclick = () => {
  const texto = $<HTMLInputElement>('fallo').value.trim();
  if (texto) send({ t: 'fallo', texto });
};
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

/** Descarga un fichero; dentro de la app Android de Próxima usa su puente (los WebView no descargan blobs). */
function guardar(nombre: string, texto: string | Uint8Array, tipo = 'text/csv') {
  type Puente = { saveText(n: string, m: string, t: string): void };
  const w = window as unknown as { ProximaAndroid?: Puente; parent: { ProximaAndroid?: Puente } };
  const puente = w.ProximaAndroid ?? (() => {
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

// ---------- Dársena local (darsena.cmd): estado del puente y botón para arrancarlo
async function local() {
  const r = await fetch('./api/estado', { cache: 'no-store' }).catch(() => null);
  if (!r?.ok) return; // web pública o servidor de desarrollo: sin API local
  const e = (await r.json()) as { puente: boolean; router: boolean; wsUrl?: string };
  // la URL que de verdad responde (si WSL dejó de reenviar localhost, la de su IP)
  if (e.wsUrl && !rosUrl && $<HTMLInputElement>('ros-url').value === 'ws://localhost:10000') $<HTMLInputElement>('ros-url').value = e.wsUrl;
  $('local').hidden = false;
  $('local-puente').textContent = e.puente ? 'en marcha' : e.router ? 'arrancando…' : 'parado';
  $('local-puente-btn').hidden = e.puente;
  if (e.puente) {
    const n = (await (await fetch('./api/ros/nodos')).json()) as { nodos: string[] };
    $('local-nodos').textContent = n.nodos.length ? n.nodos.join(', ') : 'ninguno';
  } else $('local-nodos').textContent = '—';
  setTimeout(() => void local(), 5000);
}
$('local-puente-btn').onclick = async () => {
  $('local-puente').textContent = 'arrancando…';
  await fetch('./api/puente/arrancar', { method: 'POST' });
};
void local();

// ?ros=ws://localhost:10000: se conecta solo al puente al cargar (para pruebas y ejemplos)
const rosUrl = new URLSearchParams(location.search).get('ros');
if (rosUrl) {
  $<HTMLInputElement>('ros-url').value = rosUrl;
  send({ t: 'ros', url: rosUrl });
}
$('ros-btn').onclick = () => send({ t: 'ros', url: $<HTMLInputElement>('ros-url').value || null });

function resize() {
  const c = renderer.domElement;
  const w = c.clientWidth;
  const h = c.clientHeight;
  if (c.width !== w || c.height !== h) {
    renderer.setSize(w, h, false);
    camera.aspect = w / h;
    camera.updateProjectionMatrix();
  }
}
renderer.setAnimationLoop(() => {
  resize();
  teleop();
  updateScan();
  updateNube();
  controls.update();
  renderer.render(scene, camera);
});

/** Vista inicial adaptada al tamaño de cada escena (la mesa de aire mide 60 cm; la nave del dron, 10 m). */
function encuadrar(escena: string) {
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
  const [pos, obj] = vistas[escena] ?? [[-3, -4, 3.5], [0, 0, 0.2]];
  camera.position.set(pos[0], pos[1], pos[2]);
  controls.target.set(obj[0], obj[1], obj[2]);
  controls.update();
}

// modelos de la biblioteca (servidor local): una escena «modelo:<id>» por cada uno
void fetch('./api/modelos')
  .then((r) => (r.ok ? r.json() : []))
  .then((fichas: { id: string; nombre: string; categoria: string }[]) => {
    if (!fichas.length) return;
    const grupo = document.createElement('optgroup');
    grupo.label = 'Biblioteca de modelos';
    for (const f of fichas) grupo.append(new Option(`${f.nombre} (${f.categoria})`, `modelo:${f.id}`));
    selEscena.append(grupo);
    if (inicial.startsWith('modelo:')) selEscena.value = inicial;
  })
  .catch(() => {});

// editor de escenarios (con el servidor local): árbol, biblioteca, propiedades y manipulador en la vista
let editor: Editor | null = null;
void iniciarEditor({
  cargar: (e, caliente) => send({ t: 'load', scene: e, seed: e.semilla ?? 1, caliente }),
  camara: camera,
  lienzo: renderer.domElement,
  mallas: () => meshes,
  escena: scene,
  controles: controls,
}).then((e) => (editor = e));

// paneles de la simulación (abajo): una pestaña a la vez; «Simulación ▾» los pliega
{
  const panel = $('sim-panel');
  const pestañas = [...document.querySelectorAll<HTMLButtonElement>('#sim-tabs button')];
  const mostrarPane = (n: string | null) => {
    panel.hidden = !n;
    pestañas.forEach((b) => b.classList.toggle('activo', b.dataset.pane === n));
    document.querySelectorAll<HTMLElement>('#sim-panel .pane').forEach((p) => (p.hidden = p.dataset.pane !== n));
    localStorage.setItem('darsena.pane', n ?? '');
  };
  let ultimo = localStorage.getItem('darsena.pane') || 'camaras';
  pestañas.forEach((b) => (b.onclick = () => (panel.hidden || b.dataset.pane !== ultimo ? mostrarPane((ultimo = b.dataset.pane!)) : mostrarPane(null))));
  $('sim-plegar').onclick = () => mostrarPane(panel.hidden ? ultimo : null);
  mostrarPane(localStorage.getItem('darsena.pane') === '' ? null : ultimo);
}

// escena inicial desde la URL (?escena=mesa_rpo): así Próxima abre directamente la escena de cada proyecto
const inicial = new URLSearchParams(location.search).get('escena') ?? 'diferencial';
const selEscena = $<HTMLSelectElement>('escena');
if ([...selEscena.options].some((o) => o.value === inicial)) selEscena.value = inicial;
// (un modelo de la biblioteca se carga ya, aunque su opción llegue después con la lista del servidor)
send({ t: 'load', scene: inicial.startsWith('modelo:') ? inicial : selEscena.value, seed: 1 });
// ?reloj=real|lockstep|rapido|eco: modo de reloj inicial
const relojUrl = new URLSearchParams(location.search).get('reloj');
if (relojUrl) {
  $<HTMLSelectElement>('reloj').value = relojUrl;
  $<HTMLSelectElement>('reloj').dispatchEvent(new Event('change'));
}
// ?medir=tiempo-real&duracion=60: al cabo de ese tiempo de pared manda RTF y jitter al servidor local
const medir = new URLSearchParams(location.search).get('medir');
if (medir) {
  const sin = (new URLSearchParams(location.search).get('sin') ?? '').split(',');
  send({ t: 'experimento', sinCamara: sin.includes('camara'), sinVista: sin.includes('vista') });
  const s = Number(new URLSearchParams(location.search).get('duracion') ?? '60');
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
    informar({ medida: medir, gpu, sin: new URLSearchParams(location.search).get('sin'), escena: selEscena.value, segundos: s, oculta: document.hidden, aislado: crossOriginIsolated, t: ultimoFrame?.time, rtf: ultimoFrame?.rtf, rtfMedio, reloj: ultimoFrame?.reloj, rgbd: ultimaRgbd ? { hz: ultimaRgbd.hz, error: ultimaRgbd.error, ms: ultimaRgbd.ms, desglose: ultimaRgbd.desglose } : null, navegador: navigator.userAgent });
    // medida hecha: en pausa, para no seguir ocupando un núcleo si la pestaña se queda abierta
    send({ t: 'speed', speed: 1, paused: true });
    $('rtf').textContent = 'medida enviada; simulación en pausa';
  }, 5000 + s * 1000);
}
