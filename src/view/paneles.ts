// Paneles de abajo de la página: sensores (lo que mide cada uno ahora, con su topic y su frecuencia), topics de ROS
// (lo que la simulación publica y lo que escucha, con qué mueve cada cosa, un ejemplo de `ros2 topic pub` y la
// reasignación de nombres) y fallos (solo en las escenas donde aplican).
import type { TopicPanel } from '../worker';
import type { VistaPrevia } from './previas';
import { el } from './editor';

const $ = <T extends HTMLElement = HTMLElement>(id: string) => document.getElementById(id) as T;
const f3 = (x: number) => (Number.isFinite(x) ? x.toFixed(3) : '—');

// ---------------------------------------------------------------------------------------------- sensores
let seleccionada: string | null = null;
const tarjetas = new Map<string, { div: HTMLElement; canvas: HTMLCanvasElement | null; texto: HTMLElement; tipo: string }>();

/** Barrido de un lidar 2D visto desde arriba (x del sensor hacia arriba), con anillos cada metro. */
function dibujarScan(c: HTMLCanvasElement, v: Extract<VistaPrevia, { tipo: 'scan' }>) {
  const g = c.getContext('2d')!;
  const w = c.width;
  const h = c.height;
  g.fillStyle = '#020617';
  g.fillRect(0, 0, w, h);
  let max = 0;
  for (const r of v.ranges) if (Number.isFinite(r) && r > max) max = r;
  max = Math.max(1, Math.min(30, Math.ceil(max)));
  const k = (Math.min(w, h) / 2 - 6) / max;
  const cx = w / 2;
  const cy = h / 2;
  g.strokeStyle = '#1e293b';
  for (let m = 1; m <= max; m++) {
    g.beginPath();
    g.arc(cx, cy, m * k, 0, 2 * Math.PI);
    g.stroke();
  }
  g.fillStyle = '#f59e0b';
  v.ranges.forEach((r, i) => {
    if (!Number.isFinite(r) || r <= 0) return;
    const a = v.angleMin + i * v.angleInc;
    // x del sensor hacia arriba, y hacia la izquierda
    g.fillRect(cx - r * Math.sin(a) * k - 1, cy - r * Math.cos(a) * k - 1, 2, 2);
  });
  g.fillStyle = '#38bdf8';
  g.beginPath();
  g.moveTo(cx, cy - 6);
  g.lineTo(cx - 4, cy + 4);
  g.lineTo(cx + 4, cy + 4);
  g.fill();
  g.fillStyle = '#64748b';
  g.font = '10px system-ui';
  g.fillText(`anillos cada 1 m · ${max} m`, 4, h - 4);
}

/** Nube de un lidar 3D vista desde arriba, coloreada por la altura. */
function dibujarNube(c: HTMLCanvasElement, v: Extract<VistaPrevia, { tipo: 'nube' }>) {
  const g = c.getContext('2d')!;
  const w = c.width;
  const h = c.height;
  g.fillStyle = '#020617';
  g.fillRect(0, 0, w, h);
  const n = v.xyz.length / 3;
  let max = 1;
  let zmin = Infinity;
  let zmax = -Infinity;
  for (let i = 0; i < n; i++) {
    max = Math.max(max, Math.abs(v.xyz[3 * i]), Math.abs(v.xyz[3 * i + 1]));
    zmin = Math.min(zmin, v.xyz[3 * i + 2]);
    zmax = Math.max(zmax, v.xyz[3 * i + 2]);
  }
  max = Math.min(60, max);
  const k = (Math.min(w, h) / 2 - 4) / max;
  for (let i = 0; i < n; i++) {
    const t = (v.xyz[3 * i + 2] - zmin) / Math.max(1e-3, zmax - zmin);
    g.fillStyle = `hsl(${220 - 200 * t} 85% 60%)`;
    g.fillRect(w / 2 - v.xyz[3 * i + 1] * k, h / 2 - v.xyz[3 * i] * k, 1.5, 1.5);
  }
  g.fillStyle = '#64748b';
  g.font = '10px system-ui';
  g.fillText(`desde arriba · color: altura (${f3(zmin)} a ${f3(zmax)} m)`, 4, h - 4);
}

/**
 * Actualiza las tarjetas de los sensores: una por topic con medida. `salidas` da su tipo y frecuencia. La tarjeta
 * seleccionada se dibuja en grande.
 */
export function actualizarSensores(vistas: VistaPrevia[], salidas: TopicPanel[]) {
  const lista = $('sensores-lista');
  const vivas = new Set(vistas.map((v) => v.topic));
  for (const [t, x] of tarjetas)
    if (!vivas.has(t)) {
      x.div.remove();
      tarjetas.delete(t);
    }
  for (const v of vistas) {
    let x = tarjetas.get(v.topic);
    if (!x || x.tipo !== v.tipo) {
      x?.div.remove();
      const conDibujo = v.tipo === 'scan' || v.tipo === 'nube';
      const canvas = conDibujo ? (el('canvas', { width: 280, height: 200 }) as HTMLCanvasElement) : null;
      const texto = el('div');
      const div = el('div', { className: 'tarjeta', title: 'Clic: verlo en grande' }, el('h4', {}, v.topic), texto, canvas);
      div.onclick = () => {
        seleccionada = seleccionada === v.topic ? null : v.topic;
        for (const [t, y] of tarjetas) {
          y.div.classList.toggle('sel', t === seleccionada);
          y.div.style.gridColumn = t === seleccionada ? 'span 2' : '';
          if (y.canvas) {
            y.canvas.width = t === seleccionada ? 600 : 280;
            y.canvas.height = t === seleccionada ? 420 : 200;
          }
        }
      };
      lista.append(div);
      x = { div, canvas, texto, tipo: v.tipo };
      tarjetas.set(v.topic, x);
    }
    const s = salidas.find((y) => y.nombre === v.topic);
    const cabecera = el('div', { className: 'stat' }, el('span', {}, s?.tipo.replace(/^.*\//, '') ?? v.tipo), el('span', {}, s?.hz ? `${s.hz} Hz` : ''));
    const filas: [string, string][] = [];
    if (v.tipo === 'scan') {
      const validos = Array.from(v.ranges).filter((r) => Number.isFinite(r) && r > 0);
      filas.push(['haces', `${v.ranges.length} (${validos.length} con eco)`], ['más cerca', `${f3(Math.min(...validos))} m`]);
      dibujarScan(x.canvas!, v);
    } else if (v.tipo === 'nube') {
      filas.push(['puntos', `${v.total} (se dibujan ${v.xyz.length / 3})`]);
      dibujarNube(x.canvas!, v);
    } else if (v.tipo === 'imu') {
      filas.push(['giro [rad/s]', v.gyro.map(f3).join('  ')], ['acel. [m/s²]', v.accel.map(f3).join('  ')]);
    } else filas.push(...v.valores);
    x.texto.replaceChildren(cabecera, ...filas.map(([a, b]) => el('div', { className: 'stat' }, el('span', {}, a), el('span', {}, b))));
  }
  const camara = !$('tarjeta-camara').hidden || !$('rgbd-panel').hidden;
  $('sensores-vacio').hidden = vistas.length > 0 || camara;
}

/** Al cargar otra escena: fuera las tarjetas de la anterior. */
export function vaciarSensores() {
  for (const x of tarjetas.values()) x.div.remove();
  tarjetas.clear();
  seleccionada = null;
}

// ---------------------------------------------------------------------------------------------- topics
/** Un `ros2 topic pub` de ejemplo para cada tipo que escucha la simulación. */
function ejemplo(t: TopicPanel, articulacion?: string): string | null {
  const n = t.nombre;
  switch (t.tipo) {
    case 'geometry_msgs/msg/Twist':
      return `ros2 topic pub -r 10 ${n} geometry_msgs/msg/Twist "{linear: {x: 0.3}, angular: {z: 0.5}}"`;
    case 'sensor_msgs/msg/JointState':
      return `ros2 topic pub --once ${n} sensor_msgs/msg/JointState "{name: [${articulacion ?? 'joint'}], position: [0.5]}"`;
    case 'std_msgs/msg/UInt16':
      return `ros2 topic pub --once ${n} std_msgs/msg/UInt16 "{data: 3}"`;
    case 'std_msgs/msg/Float32':
      return `ros2 topic pub --once ${n} std_msgs/msg/Float32 "{data: 0.001}"`;
    case 'geometry_msgs/msg/Vector3':
      return `ros2 topic pub --once ${n} geometry_msgs/msg/Vector3 "{x: 0.01, y: 0.0, z: 0.0}"`;
    case 'geometry_msgs/msg/PoseStamped':
      return `ros2 topic pub --once ${n} geometry_msgs/msg/PoseStamped "{pose: {position: {x: 1.0, y: 0.0, z: 1.0}, orientation: {w: 1.0}}}"`;
    case 'std_msgs/msg/Bool':
      return `ros2 topic pub --once ${n} std_msgs/msg/Bool "{data: true}"`;
    case 'std_msgs/msg/String':
      return `ros2 topic pub --once ${n} std_msgs/msg/String "{data: 'en 5 valvula 2 abierta'}"`;
    default:
      return null;
  }
}

let claveTablas = '';
const celdasHz = new Map<string, HTMLElement>();
const celdasTam = new Map<string, HTMLElement>();
const tamaño = (t: TopicPanel) => (t.bytes ? (t.bytes < 2048 ? `${t.bytes} B` : `${(t.bytes / 1024).toFixed(0)} kB`) : (t.para ?? ''));

/**
 * Tablas de topics: lo que entra (y qué mueve) y lo que sale (frecuencia y tamaño). El nombre se puede editar
 * (reasignación); `alReasignar(original, nuevo)` lo guarda.
 */
export function actualizarTopics(entradas: TopicPanel[], salidas: TopicPanel[], alReasignar: (original: string, nuevo: string) => void, articulacion?: string) {
  const clave = JSON.stringify([entradas.map((t) => t.nombre + t.original), salidas.map((t) => t.nombre + t.original), articulacion]);
  if (clave !== claveTablas && !document.activeElement?.closest('.tabla')) {
    claveTablas = clave;
    celdasHz.clear();
    celdasTam.clear();
    const nombre = (t: TopicPanel) => {
      const i = el('input', { value: t.nombre, title: t.nombre === t.original ? 'Escribe otro nombre y pulsa Intro para reasignarlo' : `Reasignado: en la simulación es ${t.original} (borra el texto para volver a ese nombre)`, className: t.nombre !== t.original ? 'remap' : '' }) as HTMLInputElement;
      i.onkeydown = (ev) => {
        if (ev.key === 'Enter') i.blur();
        if (ev.key === 'Escape') {
          i.value = t.nombre;
          i.blur();
        }
      };
      i.onchange = () => {
        const v = i.value.trim();
        if (v && !/^\/[A-Za-z0-9_/]+$/.test(v)) {
          i.value = t.nombre;
          return;
        }
        alReasignar(t.original, v || t.original);
      };
      return i;
    };
    const te = $('tabla-entradas');
    te.replaceChildren(el('tr', {}, el('th', { colSpan: 3 }, `Entran: lo que la simulación escucha (${entradas.length})`), el('th', {}, '')));
    if (!entradas.length) te.append(el('tr', {}, el('td', { colSpan: 4, className: 'nota' }, 'Esta escena no escucha nada de ROS (no tiene vehículo ni articulaciones con actuador).')));
    for (const t of entradas) {
      const ej = ejemplo(t, articulacion);
      te.append(
        el(
          'tr',
          {},
          el('td', { style: 'width:30%' }, nombre(t)),
          el('td', { className: 'mono nota', style: 'width:22%' }, t.tipo),
          el('td', {}, t.para ?? ''),
          el('td', { style: 'width:1%' }, ej ? el('button', { className: 'copiar sec', title: ej, onclick: () => void navigator.clipboard.writeText(ej) }, 'copiar ejemplo') : null),
        ),
      );
    }
    const ts = $('tabla-salidas');
    ts.replaceChildren(el('tr', {}, el('th', {}, `Salen: lo que publica (${salidas.length})`), el('th', {}, 'tipo'), el('th', {}, 'frecuencia'), el('th', {}, 'tamaño')));
    for (const t of salidas) {
      const hz = el('td', { className: 'mono' }, '');
      const tam = el('td', { className: 'mono nota' }, tamaño(t));
      celdasHz.set(t.original, hz);
      celdasTam.set(t.original, tam);
      ts.append(el('tr', {}, el('td', { style: 'width:30%' }, nombre(t)), el('td', { className: 'mono nota' }, t.tipo), hz, tam));
    }
  }
  for (const t of salidas) {
    const c = celdasHz.get(t.original);
    if (c) c.textContent = t.hz ? `${t.hz} Hz` : '—';
    const k = celdasTam.get(t.original);
    if (k) k.textContent = tamaño(t);
  }
}

// ---------------------------------------------------------------------------------------------- fallos
export type FallosAplicables = { valvulas: number; rueda: boolean; sensores: string[] } | null;

/** Muestra la pestaña de fallos solo si la escena los tiene, con sus controles. */
export function prepararFallos(f: FallosAplicables, inyectar: (texto: string) => void) {
  $('tab-fallos').hidden = !f;
  if (!f) return;
  const tipo = $<HTMLSelectElement>('fallo-tipo');
  const opciones: [string, string][] = [
    ['valvula-abierta', 'Válvula atascada abierta'],
    ['valvula-cerrada', 'Válvula atascada cerrada'],
    ['rueda', 'Rueda de reacción parada'],
    ['sesgo', 'Salto en el sesgo del giróscopo'],
    ['sensor', 'Sensor que deja de publicar'],
  ];
  tipo.replaceChildren(...opciones.map(([k, n]) => new Option(n, k)));
  const param = $('fallo-param');
  const dibujar = () => {
    param.replaceChildren();
    if (tipo.value.startsWith('valvula')) {
      const s = el('select', { id: 'fallo-valvula', style: 'width:auto' }, ...Array.from({ length: f.valvulas }, (_, i) => new Option(`válvula ${i}`, String(i))));
      param.append(s);
    } else if (tipo.value === 'sesgo') param.append(el('select', { id: 'fallo-eje', style: 'width:auto' }, ...['x', 'y', 'z'].map((e) => new Option(`eje ${e}`, e))), el('input', { id: 'fallo-valor', type: 'number', step: '0.001', value: '0.01', style: 'width:90px;display:inline-block', title: 'rad/s' }));
    else if (tipo.value === 'sensor') param.append(el('select', { id: 'fallo-sensor', style: 'width:auto' }, ...f.sensores.map((s) => new Option(s, s))));
  };
  tipo.onchange = dibujar;
  dibujar();
  const v = (id: string) => ($(id) as HTMLInputElement | null)?.value ?? '';
  $('fallo-btn').onclick = () => {
    const t = v('fallo-t').trim();
    const cuando = t ? `en ${Number(t)} ` : '';
    const que =
      tipo.value === 'valvula-abierta' ? `valvula ${v('fallo-valvula')} abierta` : tipo.value === 'valvula-cerrada' ? `valvula ${v('fallo-valvula')} cerrada` : tipo.value === 'rueda' ? 'rueda parada' : tipo.value === 'sesgo' ? `imu sesgo ${v('fallo-eje')} ${Number(v('fallo-valor'))}` : `sensor ${v('fallo-sensor')} perdido`;
    inyectar(cuando + que);
    $('fallo-nota').textContent = `programado: «${cuando + que}»${t ? '' : ' (ya)'}. Por ROS sería: ros2 topic pub --once /darsena/fallo std_msgs/msg/String "{data: '${cuando + que}'}"`;
  };
  $('fallo-limpiar').onclick = () => {
    inyectar('limpiar');
    $('fallo-nota').textContent = 'sin fallos';
  };
}
