// Vista de Dársena: Three.js dibuja lo que calcula el Worker; aquí solo hay interfaz y teclado.
import * as THREE from 'three';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';
import type { FromWorker, ToWorker } from './worker';
import { drawPixels } from './view/camera';
import { geomMesh } from './view/meshes';

const $ = <T extends HTMLElement>(id: string) => document.getElementById(id) as T;
const worker = new Worker(new URL('./worker.ts', import.meta.url), { type: 'module' });
const send = (m: ToWorker) => worker.postMessage(m);
worker.onerror = (e) => {
  console.error('worker:', e.message, e.filename, e.lineno);
  $('ros').textContent = `error en el simulador: ${e.message}`;
};

// ---------- escena 3D (z arriba, como MuJoCo y ROS)
THREE.Object3D.DEFAULT_UP.set(0, 0, 1);
const renderer = new THREE.WebGLRenderer({ antialias: true, canvas: $('vista') as HTMLCanvasElement });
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
const scanGeom = new THREE.BufferGeometry();
const scanPts = new THREE.Points(scanGeom, new THREE.PointsMaterial({ color: 0xf59e0b, size: 0.04 }));
scene.add(scanPts);

// ---------- mensajes del Worker
let lastScan: Float32Array | null = null;
// la cámara del robot la renderiza el Worker (10 Hz de tiempo simulado); aquí solo se muestra
const camCtx = $<HTMLCanvasElement>('camara').getContext('2d')!;
let robotPose: THREE.Matrix4 | null = null;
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
    encuadrar(selEscena.value);
  } else if (m.t === 'frame') {
    const M = new THREE.Matrix4();
    meshes.forEach((mesh, i) => {
      const R = m.xmat.subarray(9 * i, 9 * i + 9);
      const p = m.xpos.subarray(3 * i, 3 * i + 3);
      M.set(R[0], R[1], R[2], p[0], R[3], R[4], R[5], p[1], R[6], R[7], R[8], p[2], 0, 0, 0, 1);
      mesh.matrix.copy(M);
    });
    if (m.robot) {
      const [w, x, y, z] = m.robot.q;
      robotPose = new THREE.Matrix4().compose(new THREE.Vector3(...m.robot.p), new THREE.Quaternion(x, y, z, w), new THREE.Vector3(1, 1, 1));
    } else robotPose = null;
    lastScan = m.scan;
    $('t').textContent = `${m.time.toFixed(2)} s`;
    $('hz').textContent = `${Math.round(m.physHz)} Hz`;
    $('rtf').textContent = `${m.rtf.toFixed(2)}×`;
    $('ros').textContent = m.ros
      ? `conectado · ${m.ros.hashes} tipos conocidos · ${m.ros.sent} enviados · ${m.ros.received} recibidos${m.ros.pending.length ? ` · esperando hash de: ${m.ros.pending.map((p) => p.split('::')[3].replace(/_$/, '')).join(', ')}` : ''}`
      : 'sin conectar';
  } else if (m.t === 'csv') {
    guardar(`darsena-${m.scene}-${new Date().toISOString().slice(0, 19).replace(/[:T]/g, '-')}.csv`, m.text);
  } else if (m.t === 'camera') {
    drawPixels(camCtx, m.width, m.height, m.pixels);
  } else if (m.t === 'bench') {
    $('bench').textContent = `${m.steps} pasos en ${m.ms.toFixed(0)} ms → ${Math.round(m.hz)} Hz`;
  } else if (m.t === 'error') {
    $('ros').textContent = `error: ${m.msg}`;
  }
};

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
$('bench-btn').onclick = () => send({ t: 'bench', steps: 20000 });
let grabando = false;
$('grabar-btn').onclick = () => {
  grabando = !grabando;
  send({ t: 'grabar', on: grabando });
  $('grabar-btn').textContent = grabando ? '■ Parar y descargar CSV' : '● Grabar datos (CSV)';
};

/** Descarga un fichero; dentro de la app Android de Próxima usa su puente (los WebView no descargan blobs). */
function guardar(nombre: string, texto: string) {
  type Puente = { saveText(n: string, m: string, t: string): void };
  const w = window as unknown as { ProximaAndroid?: Puente; parent: { ProximaAndroid?: Puente } };
  const puente = w.ProximaAndroid ?? (() => {
    try {
      return w.parent.ProximaAndroid;
    } catch {
      return undefined;
    }
  })();
  if (puente) return puente.saveText(nombre, 'text/csv', texto);
  const a = document.createElement('a');
  a.href = URL.createObjectURL(new Blob([texto], { type: 'text/csv' }));
  a.download = nombre;
  a.click();
  setTimeout(() => URL.revokeObjectURL(a.href), 1000);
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
  controls.update();
  renderer.render(scene, camera);
});

/** Vista inicial adaptada al tamaño de cada escena (la mesa de aire mide 60 cm; la nave del dron, 10 m). */
function encuadrar(escena: string) {
  const vistas: Record<string, [number[], number[]]> = {
    mesa_rpo: [[-0.55, -0.75, 0.8], [0, 0, 0]],
    orbita_rpo: [[-2.5, -5.5, 3], [0, -1.5, 0]],
    brazo: [[1.3, -1.1, 1.2], [0.3, 0, 0.55]],
    dron: [[-4, -6, 4], [0, 0, 1]],
    ackermann: [[-4, -5, 4], [0, 0, 0.2]],
  };
  const [pos, obj] = vistas[escena] ?? [[-3, -4, 3.5], [0, 0, 0.2]];
  camera.position.set(pos[0], pos[1], pos[2]);
  controls.target.set(obj[0], obj[1], obj[2]);
  controls.update();
}

// escena inicial desde la URL (?escena=mesa_rpo): así Próxima abre directamente la escena de cada proyecto
const inicial = new URLSearchParams(location.search).get('escena') ?? 'diferencial';
const selEscena = $<HTMLSelectElement>('escena');
if ([...selEscena.options].some((o) => o.value === inicial)) selEscena.value = inicial;
send({ t: 'load', scene: selEscena.value, seed: 1 });
