// Vista de Dársena: Three.js dibuja lo que calcula el Worker; aquí solo hay interfaz y teclado.
import * as THREE from 'three';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';
import type { FromWorker, GeomInfo, ToWorker } from './worker';
import { DEFAULT_CAMERA, RenderedCamera } from './view/camera';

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

function geomMesh(g: GeomInfo): THREE.Mesh | null {
  const [a, b, c] = g.size;
  let geo: THREE.BufferGeometry;
  switch (g.type) {
    case 0: // plano
      geo = new THREE.PlaneGeometry(2 * (a || 10), 2 * (b || 10));
      break;
    case 2:
      geo = new THREE.SphereGeometry(a, 24, 16);
      break;
    case 3: // cápsula: eje z local
      geo = new THREE.CapsuleGeometry(a, 2 * b, 8, 16).rotateX(Math.PI / 2);
      break;
    case 4:
      geo = new THREE.SphereGeometry(1, 24, 16).scale(a, b, c);
      break;
    case 5:
      geo = new THREE.CylinderGeometry(a, a, 2 * b, 24).rotateX(Math.PI / 2);
      break;
    case 6:
      geo = new THREE.BoxGeometry(2 * a, 2 * b, 2 * c);
      break;
    default:
      return null;
  }
  const [r, gg, bb, al] = g.rgba;
  const mat = new THREE.MeshStandardMaterial({ color: new THREE.Color(r, gg, bb), transparent: al < 1, opacity: al, roughness: 0.7 });
  const mesh = new THREE.Mesh(geo, mat);
  mesh.matrixAutoUpdate = false;
  return mesh;
}

// ---------- mensajes del Worker
let lastScan: Float32Array | null = null;
// cámara del robot: se renderiza a 10 Hz con distorsión y ruido, se muestra en el panel y se publica en ROS
const rcam = new RenderedCamera(DEFAULT_CAMERA);
const camCtx = $<HTMLCanvasElement>('camara').getContext('2d')!;
let camPose: { p: number[]; R: number[] } | null = null;
let simTime = 0;
let lastCapture = -1;
let rosOn = false;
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
    camPose = m.cam;
    simTime = m.time;
    rosOn = !!m.ros;
    $('t').textContent = `${m.time.toFixed(2)} s`;
    $('hz').textContent = `${Math.round(m.physHz)} Hz`;
    $('rtf').textContent = `${m.rtf.toFixed(2)}×`;
    $('ros').textContent = m.ros
      ? `conectado · ${m.ros.hashes} tipos conocidos · ${m.ros.sent} enviados · ${m.ros.received} recibidos${m.ros.pending.length ? ` · esperando hash de: ${m.ros.pending.map((p) => p.split('::')[3].replace(/_$/, '')).join(', ')}` : ''}`
      : 'sin conectar';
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
  const f = (keys.has('w') || keys.has('arrowup') ? 1 : 0) - (keys.has('s') || keys.has('arrowdown') ? 1 : 0);
  const t = (keys.has('a') || keys.has('arrowleft') ? 1 : 0) - (keys.has('d') || keys.has('arrowright') ? 1 : 0);
  const tw = { v: 0.4 * f, w: 1.5 * t };
  const k = JSON.stringify(tw);
  if (k !== lastTwist) {
    lastTwist = k;
    send({ t: 'twist', ...tw });
  }
}

// ---------- interfaz
$<HTMLSelectElement>('escena').onchange = (e) => send({ t: 'load', scene: (e.target as HTMLSelectElement).value, seed: 1 });
$<HTMLInputElement>('velocidad').oninput = (e) => send({ t: 'speed', speed: Number((e.target as HTMLInputElement).value), paused: false });
$('bench-btn').onclick = () => send({ t: 'bench', steps: 20000 });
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
function captureCamera() {
  if (!camPose || simTime - lastCapture < 0.1) return;
  lastCapture = simTime;
  scanPts.visible = false; // el barrido del lidar no lo ve la cámara
  rcam.setPose(camPose.p, camPose.R);
  rcam.capture(renderer, scene);
  rcam.draw(camCtx);
  if (rosOn) {
    const c = rcam.m;
    const rgb = rcam.rgb();
    worker.postMessage({ t: 'image', stamp: simTime, width: c.width, height: c.height, rgb, fx: c.fx, fy: c.fy, cx: c.cx, cy: c.cy, dist: [...c.dist] } satisfies ToWorker, [rgb.buffer]);
  }
}

renderer.setAnimationLoop(() => {
  resize();
  captureCamera();
  teleop();
  updateScan();
  controls.update();
  renderer.render(scene, camera);
});

send({ t: 'load', scene: 'diferencial', seed: 1 });
