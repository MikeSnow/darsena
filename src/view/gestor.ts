// Gestor de escenarios en la página (hito 14), con el servidor local: biblioteca por categoría, crear desde una
// plantilla, colocar modelos y sensores (con un clic en la vista 3D) y editar sus parámetros, guardar (validado),
// duplicar, ejecutar la prueba y ver su criterio de éxito. Cada cambio se aplica en caliente: la simulación
// sigue (reloj, robot, ROS) con el escenario nuevo.
import * as THREE from 'three';
import type { EscenarioV2 } from '../escenarios/escenario';
import { validarEscenario } from '../escenarios/escenario';

interface Entrada {
  archivo: string;
  nombre: string;
  categoria: string;
  descripcion?: string;
  version: number;
  exito: unknown;
}

export interface Contexto {
  /** Carga un escenario en la simulación (en caliente si ya hay una). */
  cargar: (e: EscenarioV2, caliente: boolean) => void;
  camara: THREE.Camera;
  lienzo: HTMLCanvasElement;
  /** Mallas de la escena (para colocar encima de lo que se pinche). */
  mallas: () => THREE.Object3D[];
}

const $ = <T extends HTMLElement = HTMLElement>(id: string) => document.getElementById(id) as T;
const r3 = (x: number) => Math.round(x * 1000) / 1000;
const CATEGORIAS: Record<string, string> = { terrestre: 'Terrestre', espacio: 'Espacio', mesa: 'Mesa de aire' };

/** Plantillas para un escenario nuevo. */
const PLANTILLAS: Record<string, () => EscenarioV2> = {
  terrestre: () => ({ version: 2, nombre: 'nuevo escenario terrestre', categoria: 'terrestre', mundo: { tipo: 'terrestre' }, modelos: [], sensores: [], duracion: 5 }),
  espacio: () => ({ version: 2, nombre: 'nuevo escenario en el espacio', categoria: 'espacio', mundo: { tipo: 'espacio' }, modelos: [], sensores: [], duracion: 5 }),
  brazo_mesa: () => ({
    version: 2,
    nombre: 'brazo en la mesa',
    categoria: 'terrestre',
    mundo: { tipo: 'terrestre' },
    modelos: [{ id: 'mesa_trabajo' }, { id: 'ur5e', pos: [0, 0, 0.75] }],
    sensores: [],
    duracion: 5,
    exito: { quieto: true },
  }),
};

export async function iniciarGestor(ctx: Contexto) {
  const panel = $('gestor');
  let lista: Entrada[];
  let modelos: { id: string; nombre: string; categoria: string }[];
  let sensores: { id: string; tipo: string; modelo: string }[];
  try {
    [lista, modelos, sensores] = await Promise.all(['./api/escenarios', './api/modelos', './api/sensores'].map((u) => fetch(u).then((r) => (r.ok ? r.json() : Promise.reject()))));
  } catch {
    return; // sin servidor local (p. ej. en GitHub Pages): sin gestor
  }
  panel.hidden = false;
  const sel = $<HTMLSelectElement>('esc-sel');
  const ed = $('esc-editor');
  const salida = $('esc-salida');
  let actual: EscenarioV2 | null = null;
  let archivo = '';
  /** Qué se coloca con el siguiente clic en la vista: «m3» (modelo 3) o «s0» (sensor 0). */
  let colocando: string | null = null;

  const rellenarLista = () => {
    sel.replaceChildren();
    for (const [cat, etiqueta] of Object.entries(CATEGORIAS)) {
      const g = document.createElement('optgroup');
      g.label = etiqueta;
      for (const e of lista.filter((x) => x.categoria === cat).sort((a, b) => a.nombre.localeCompare(b.nombre))) g.append(new Option(`${e.nombre}${e.version === 1 ? ' (v1)' : ''}`, e.archivo));
      if (g.children.length) sel.append(g);
    }
  };
  rellenarLista();

  const mostrar = (texto: string, error = false) => {
    salida.textContent = texto;
    salida.style.color = error ? '#f87171' : '#94a3b8';
  };

  const aplicar = () => {
    if (!actual) return;
    const errores = validarEscenario(actual, { modelos: modelos.map((m) => m.id), sensores: sensores.map((s) => s.id) });
    if (errores.length) return mostrar(errores.join('\n'), true);
    mostrar('');
    if ($<HTMLInputElement>('esc-caliente').checked) ctx.cargar(structuredClone(actual), true);
  };

  /** Campos numéricos x, y, z (o roll, pitch, yaw) de un vector del escenario. */
  const vector = (v: number[], al: (v: number[]) => void, paso = 0.05) => {
    const d = document.createElement('span');
    d.style.display = 'flex';
    d.style.gap = '3px';
    v.forEach((x) => {
      const n = document.createElement('input');
      n.type = 'number';
      n.step = String(paso);
      n.value = String(r3(x));
      n.style.padding = '3px';
      // el vector entero, de todos sus campos (no de la copia de cuando se dibujó)
      n.onchange = () => al([...d.querySelectorAll('input')].map((x) => Number(x.value)));
      d.append(n);
    });
    return d;
  };

  const fila = (titulo: string, clave: string, pos: number[], rpy: number[], alPos: (v: number[]) => void, alRpy: (v: number[]) => void, quitar: () => void) => {
    const d = document.createElement('div');
    d.style.cssText = 'border:1px solid #1e293b;border-radius:8px;padding:6px;margin:4px 0';
    const cab = document.createElement('div');
    cab.style.cssText = 'display:flex;justify-content:space-between;align-items:center';
    const t = document.createElement('strong');
    t.textContent = titulo;
    const botones = document.createElement('span');
    const pin = document.createElement('button');
    pin.textContent = colocando === clave ? 'clic en la vista…' : 'colocar';
    pin.title = 'Coloca este elemento donde pinches en la vista 3D (encima de lo que haya)';
    pin.style.cssText = 'width:auto;padding:2px 8px;margin-left:4px';
    pin.onclick = () => {
      colocando = colocando === clave ? null : clave;
      dibujar();
    };
    const x = document.createElement('button');
    x.textContent = '✕';
    x.title = 'Quitar';
    x.style.cssText = 'width:auto;padding:2px 8px;margin-left:4px;background:#334155;color:#e2e8f0';
    x.onclick = quitar;
    botones.append(pin, x);
    cab.append(t, botones);
    const lp = document.createElement('div');
    lp.className = 'nota';
    lp.textContent = 'posición [m] · giro roll, pitch, yaw [rad]';
    lp.style.cssText = 'font-size:11px;color:#64748b;margin-top:4px';
    d.append(cab, lp, vector(pos, alPos), vector(rpy, alRpy, 0.1));
    return d;
  };

  const dibujar = () => {
    if (!actual) {
      ed.hidden = true;
      return;
    }
    ed.hidden = false;
    const e = actual;
    $<HTMLInputElement>('esc-nombre').value = e.nombre;
    $<HTMLInputElement>('esc-archivo').value = archivo;
    $<HTMLSelectElement>('esc-categoria').value = e.categoria;
    $<HTMLInputElement>('esc-descripcion').value = e.descripcion ?? '';
    $<HTMLInputElement>('esc-duracion').value = String(e.duracion ?? 5);
    $<HTMLSelectElement>('esc-exito').value = e.exito ? Object.keys(e.exito)[0] : 'ninguno';
    $('esc-mundo').textContent = e.mundo.tipo === 'predefinido' ? `escena predefinida «${e.mundo.escena}»` : e.mundo.tipo === 'espacio' ? 'espacio: sin gravedad ni suelo, luz del Sol' : `terrestre: g = ${e.mundo.gravedad ?? 9.81} m/s², suelo`;
    const lm = $('esc-modelos');
    lm.replaceChildren(
      ...(e.modelos ?? []).map((m, i) =>
        fila(
          `${modelos.find((x) => x.id === m.id)?.nombre ?? m.id}${m.prefijo ? ` (${m.prefijo})` : ''}`,
          `m${i}`,
          m.pos ?? [0, 0, 0],
          m.rpy ?? [0, 0, 0],
          (v) => ((m.pos = v as [number, number, number]), aplicar()),
          (v) => ((m.rpy = v as [number, number, number]), aplicar()),
          () => (e.modelos!.splice(i, 1), dibujar(), aplicar()),
        ),
      ),
    );
    const ls = $('esc-sensores');
    ls.replaceChildren(
      ...(e.sensores ?? []).map((s, i) =>
        fila(
          sensores.find((x) => x.id === s.tipo)?.modelo ?? s.tipo,
          `s${i}`,
          s.pos,
          s.rpy ?? [0, 0, 0],
          (v) => ((s.pos = v as [number, number, number]), aplicar()),
          (v) => ((s.rpy = v as [number, number, number]), aplicar()),
          () => (e.sensores!.splice(i, 1), dibujar(), aplicar()),
        ),
      ),
    );
  };

  // ---- abrir, nuevo, duplicar
  const abrir = async (a: string) => {
    const e = await fetch(`./api/escenarios/${a}`).then((r) => r.json());
    const { aV2 } = await import('../escenarios/escenario');
    actual = aV2(e);
    archivo = a;
    colocando = null;
    dibujar();
    ctx.cargar(structuredClone(actual), false);
    mostrar(actual.exito ? `criterio de éxito: ${JSON.stringify(actual.exito)}` : 'sin criterio de éxito: basta con que corra');
  };
  $('esc-abrir').onclick = () => void abrir(sel.value);
  const plantillas = $<HTMLSelectElement>('esc-plantilla');
  for (const [k, n] of [['terrestre', 'Terrestre vacío'], ['espacio', 'Espacio vacío'], ['brazo_mesa', 'UR5e en una mesa']]) plantillas.append(new Option(n, k));
  $('esc-nuevo').onclick = () => {
    actual = PLANTILLAS[plantillas.value]();
    archivo = `escenario-${Date.now().toString(36)}`;
    colocando = null;
    dibujar();
    ctx.cargar(structuredClone(actual), false);
    mostrar('nuevo: añade modelos y sensores, colócalos y guárdalo');
  };
  $('esc-duplicar').onclick = () => {
    if (!actual) return;
    actual = { ...structuredClone(actual), nombre: `${actual.nombre} (copia)` };
    archivo = `${archivo}-copia`;
    dibujar();
    mostrar('copia: cambia el nombre del archivo y guárdala');
  };

  // ---- edición
  $<HTMLInputElement>('esc-nombre').onchange = (ev) => actual && (actual.nombre = (ev.target as HTMLInputElement).value);
  $<HTMLInputElement>('esc-archivo').onchange = (ev) => (archivo = (ev.target as HTMLInputElement).value.trim());
  $<HTMLSelectElement>('esc-categoria').onchange = (ev) => actual && (actual.categoria = (ev.target as HTMLSelectElement).value as EscenarioV2['categoria']);
  $<HTMLInputElement>('esc-descripcion').onchange = (ev) => actual && (actual.descripcion = (ev.target as HTMLInputElement).value || undefined);
  $<HTMLInputElement>('esc-duracion').onchange = (ev) => actual && (actual.duracion = Number((ev.target as HTMLInputElement).value));
  $<HTMLSelectElement>('esc-exito').onchange = (ev) => {
    if (!actual) return;
    const v = (ev.target as HTMLSelectElement).value;
    actual.exito = v === 'quieto' ? { quieto: true } : undefined;
  };
  const selModelo = $<HTMLSelectElement>('esc-modelo-sel');
  for (const m of modelos) selModelo.append(new Option(`${m.nombre} (${m.categoria})`, m.id));
  $('esc-modelo-add').onclick = () => {
    if (!actual) return;
    const ms = (actual.modelos ??= []);
    const n = ms.filter((m) => m.id === selModelo.value).length;
    ms.push({ id: selModelo.value, pos: [0, 0, 0], prefijo: n ? `${selModelo.value}${n + 1}_` : undefined });
    colocando = `m${ms.length - 1}`;
    dibujar();
    aplicar();
    mostrar('pincha en la vista dónde va (encima de lo que pinches)');
  };
  const selSensor = $<HTMLSelectElement>('esc-sensor-sel');
  for (const s of sensores.filter((x) => ['rgbd', 'imu', 'lidar3d', 'lidar2d', 'gnss'].includes(x.tipo))) selSensor.append(new Option(`${s.modelo} (${s.tipo})`, s.id));
  $('esc-sensor-add').onclick = () => {
    if (!actual) return;
    const ss = (actual.sensores ??= []);
    ss.push({ tipo: selSensor.value, pos: [1, 0, 1], rpy: [0, 0.4, Math.PI] });
    colocando = `s${ss.length - 1}`;
    dibujar();
    aplicar();
    mostrar('pincha en la vista dónde va; las cámaras miran por su +x (gíralas con yaw y pitch)');
  };

  // ---- colocar con un clic en la vista (sin arrastrar: arrastrar gira la cámara)
  let abajo: { x: number; y: number; t: number } | null = null;
  ctx.lienzo.addEventListener('pointerdown', (ev) => (abajo = { x: ev.clientX, y: ev.clientY, t: performance.now() }));
  ctx.lienzo.addEventListener('pointerup', (ev) => {
    if (!colocando || !actual || !abajo) return;
    if (Math.hypot(ev.clientX - abajo.x, ev.clientY - abajo.y) > 5 || performance.now() - abajo.t > 400) return;
    const r = ctx.lienzo.getBoundingClientRect();
    const ndc = new THREE.Vector2(((ev.clientX - r.left) / r.width) * 2 - 1, -((ev.clientY - r.top) / r.height) * 2 + 1);
    const ray = new THREE.Raycaster();
    ray.setFromCamera(ndc, ctx.camara);
    const hit = ray.intersectObjects(ctx.mallas(), false)[0];
    let p: THREE.Vector3 | null = hit?.point ?? null;
    if (!p) p = ray.ray.intersectPlane(new THREE.Plane(new THREE.Vector3(0, 0, 1), 0), new THREE.Vector3());
    if (!p) return;
    const i = Number(colocando.slice(1));
    if (colocando[0] === 'm') actual.modelos![i].pos = [r3(p.x), r3(p.y), r3(Math.max(0, p.z))];
    // los sensores, 30 cm por encima de donde se pincha (como en un soporte)
    else actual.sensores![i].pos = [r3(p.x), r3(p.y), r3(Math.max(0, p.z) + 0.3)];
    colocando = null;
    dibujar();
    aplicar();
  });

  // ---- guardar y ejecutar
  $('esc-guardar').onclick = async () => {
    if (!actual) return;
    if (!/^[a-z0-9_-]+$/.test(archivo)) return mostrar('archivo: solo minúsculas, números, - y _', true);
    const r = await fetch(`./api/escenarios/${archivo}`, { method: 'PUT', body: JSON.stringify(actual) });
    const j = await r.json();
    if (!r.ok) return mostrar(`no se guarda:\n${(j.errores ?? [j.error]).join('\n')}`, true);
    lista = await fetch('./api/escenarios').then((x) => x.json());
    rellenarLista();
    sel.value = archivo;
    mostrar(`guardado en escenarios/${archivo}.json (también lo corre npm run escenario)`);
  };
  $('esc-ejecutar').onclick = async () => {
    if (!archivo) return;
    mostrar('ejecutando sin interfaz…');
    const r = await fetch(`./api/escenarios/${archivo}/ejecutar`, { method: 'POST' });
    const j = await r.json();
    mostrar(`${j.ok ? '✓ cumple' : '✗ no cumple'}: ${j.motivo}${j.segundos ? ` · ${j.segundos.toFixed(1)} s` : ''}`, !j.ok);
  };
}
