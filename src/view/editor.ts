// Editor de escenarios (hito 17), como el de un programa 3D: árbol de la escena a la izquierda (con buscador y la
// biblioteca para añadir), propiedades del elemento seleccionado a la derecha, y en la vista: clic para seleccionar,
// manipulador para mover y girar, arrastrar desde la biblioteca o soltar ficheros de un modelo nuevo. Deshacer y
// rehacer, duplicar, borrar y atajos. Cada cambio se aplica en caliente (la simulación sigue con su reloj y ROS).
// Necesita el servidor local (guarda en escenarios/ y añade modelos a la biblioteca); sin él no aparece.
import * as THREE from 'three';
import { TransformControls } from 'three/examples/jsm/controls/TransformControls.js';
import type { EscenarioV2, Primitiva } from '../escenarios/escenario';
import { aV2, validarEscenario } from '../escenarios/escenario';

export interface ContextoEditor {
  /** Carga un escenario en la simulación (en caliente si ya hay una). */
  cargar: (e: EscenarioV2, caliente: boolean) => void;
  camara: THREE.PerspectiveCamera;
  lienzo: HTMLCanvasElement;
  /** Mallas de la escena, una por geom (en el orden de los geoms). */
  mallas: () => THREE.Mesh[];
  escena: THREE.Scene;
  /** Controles de la cámara: se paran mientras se usa el manipulador; su objetivo se centra en lo seleccionado. */
  controles: { enabled: boolean; target: THREE.Vector3; update(): void };
}

export interface Editor {
  /** La simulación ha cargado una escena: el elemento de cada geom (para seleccionar pinchando). */
  alCargar(elementos?: (string | null)[]): void;
  /** Tras colocar las mallas en cada fotograma: el arrastre en curso y el recuadro de la selección. */
  trasMallas(): void;
}

interface Entrada {
  archivo: string;
  nombre: string;
  categoria: string;
  version: number;
}
type Clave = string; // «m3», «s0», «o2»

const $ = <T extends HTMLElement = HTMLElement>(id: string) => document.getElementById(id) as T;
const r3 = (x: number) => Math.round(x * 1000) / 1000;
const GRADO = Math.PI / 180;
const CATEGORIAS: Record<string, string> = { terrestre: 'Terrestre', espacio: 'Espacio', mesa: 'Mesa de aire' };

/** Medidas por defecto (de MuJoCo: semiejes, radio, radio y semialtura) y etiquetas de cada primitiva. */
const PRIMITIVAS: Record<Primitiva['tipo'], { tamano: number[]; etiquetas: string[]; nombre: string }> = {
  box: { tamano: [0.1, 0.1, 0.1], etiquetas: ['½x', '½y', '½z'], nombre: 'Caja' },
  sphere: { tamano: [0.1], etiquetas: ['radio'], nombre: 'Esfera' },
  cylinder: { tamano: [0.1, 0.1], etiquetas: ['radio', '½alto'], nombre: 'Cilindro' },
  capsule: { tamano: [0.05, 0.1], etiquetas: ['radio', '½alto'], nombre: 'Cápsula' },
};

const PLANTILLAS: Record<string, [string, () => EscenarioV2]> = {
  terrestre: ['Terrestre vacío', () => ({ version: 2, nombre: 'nuevo escenario terrestre', categoria: 'terrestre', mundo: { tipo: 'terrestre', objetos: [] }, modelos: [], sensores: [], duracion: 5 })],
  espacio: ['Espacio vacío', () => ({ version: 2, nombre: 'nuevo escenario en el espacio', categoria: 'espacio', mundo: { tipo: 'espacio', objetos: [] }, modelos: [], sensores: [], duracion: 5 })],
  brazo_mesa: [
    'UR5e en una mesa',
    () => ({ version: 2, nombre: 'brazo en la mesa', categoria: 'terrestre', mundo: { tipo: 'terrestre', objetos: [] }, modelos: [{ id: 'mesa_trabajo' }, { id: 'ur5e', pos: [0, 0, 0.75] }], sensores: [], duracion: 5, exito: { quieto: true } }),
  ],
};

/** Ficheros de un DataTransfer (carpetas incluidas), con su ruta relativa. */
async function ficherosSoltados(dt: DataTransfer): Promise<{ raiz: string; ficheros: { ruta: string; fichero: File }[] }> {
  const out: { ruta: string; fichero: File }[] = [];
  const entradas = [...dt.items].map((i) => i.webkitGetAsEntry()).filter((e): e is FileSystemEntry => !!e);
  if (!entradas.length) {
    const fs = [...dt.files].map((f) => ({ ruta: (f as File & { webkitRelativePath?: string }).webkitRelativePath || f.name, fichero: f }));
    const principal = fs.find((f) => /\.(urdf|xacro|sdf|xml)$/i.test(f.ruta));
    return { raiz: principal?.ruta.split('/').pop() ?? fs[0]?.ruta ?? 'modelo', ficheros: fs };
  }
  const leer = async (e: FileSystemEntry, ruta: string): Promise<void> => {
    if (e.isFile) {
      out.push({ ruta, fichero: await new Promise<File>((ok, mal) => (e as FileSystemFileEntry).file(ok, mal)) });
      return;
    }
    const lector = (e as FileSystemDirectoryEntry).createReader();
    for (;;) {
      const hijos = await new Promise<FileSystemEntry[]>((ok, mal) => lector.readEntries(ok, mal));
      if (!hijos.length) break;
      for (const h of hijos) await leer(h, `${ruta}/${h.name}`);
    }
  };
  if (entradas.length === 1 && entradas[0].isDirectory) {
    const lector = (entradas[0] as FileSystemDirectoryEntry).createReader();
    for (;;) {
      const hijos = await new Promise<FileSystemEntry[]>((ok, mal) => lector.readEntries(ok, mal));
      if (!hijos.length) break;
      for (const h of hijos) await leer(h, h.name);
    }
    return { raiz: entradas[0].name, ficheros: out };
  }
  for (const e of entradas) await leer(e, e.name);
  const principal = out.find((f) => /\.(urdf|xacro|sdf|xml)$/i.test(f.ruta));
  return { raiz: principal?.ruta ?? out[0]?.ruta ?? 'modelo', ficheros: out };
}

const base64 = async (f: File) => {
  const b = new Uint8Array(await f.arrayBuffer());
  let s = '';
  for (let i = 0; i < b.length; i += 0x8000) s += String.fromCharCode(...b.subarray(i, i + 0x8000));
  return btoa(s);
};

/** Pequeño constructor de nodos: el(tag, {atributos}, hijos…). */
function el<K extends keyof HTMLElementTagNameMap>(tag: K, props: Record<string, unknown> = {}, ...hijos: (Node | string | null | undefined)[]): HTMLElementTagNameMap[K] {
  const n = document.createElement(tag);
  for (const [k, v] of Object.entries(props)) {
    if (k === 'style') n.style.cssText = String(v);
    else if (k.startsWith('on')) (n as unknown as Record<string, unknown>)[k] = v;
    else if (k === 'className') n.className = String(v);
    else (n as unknown as Record<string, unknown>)[k] = v;
  }
  for (const h of hijos) if (h !== null && h !== undefined) n.append(h);
  return n;
}

export async function iniciarEditor(ctx: ContextoEditor): Promise<Editor | null> {
  let lista: Entrada[];
  let modelos: { id: string; nombre: string; categoria: string; licencia?: string; atribucion?: string }[];
  let sensores: { id: string; tipo: string; fabricante?: string; modelo: string }[];
  try {
    [lista, modelos, sensores] = await Promise.all(['./api/escenarios', './api/modelos', './api/sensores'].map((u) => fetch(u).then((r) => (r.ok ? r.json() : Promise.reject()))));
  } catch {
    return null; // sin servidor local (p. ej. en GitHub Pages): solo la simulación
  }
  document.body.classList.add('con-editor');

  // ------------------------------------------------------------------ estado
  let actual: EscenarioV2 | null = null;
  let archivo = '';
  let sel: Clave | null = null;
  let elementos: (string | null)[] = [];
  const deshacer: string[] = [];
  const rehacer: string[] = [];
  let filtro = '';
  const plegados = new Set<string>();

  const mostrar = (texto: string, error = false) => {
    const s = $('ed-estado');
    s.textContent = texto.split('\n')[0];
    s.title = texto;
    s.style.color = error ? '#f87171' : '#94a3b8';
    if (texto.includes('\n')) $('ed-mensaje').textContent = texto;
  };

  const objetos = () => (actual && actual.mundo.tipo !== 'predefinido' ? (actual.mundo.objetos ??= []) : null);
  const tipoDe = (c: Clave) => (c[0] === 'm' ? 'modelo' : c[0] === 's' ? 'sensor' : 'objeto');
  const indice = (c: Clave) => Number(c.slice(1));
  const nombreDe = (c: Clave): string => {
    if (!actual) return c;
    const i = indice(c);
    if (c[0] === 'm') {
      const m = actual.modelos![i];
      return `${modelos.find((x) => x.id === m.id)?.nombre ?? m.id}${m.prefijo ? ` (${m.prefijo})` : ''}`;
    }
    if (c[0] === 's') {
      const s = actual.sensores![i];
      return s.nombre ?? sensores.find((x) => x.id === s.tipo)?.modelo ?? s.tipo;
    }
    return objetos()![i].nombre ?? `objeto ${i + 1}`;
  };
  const poseDe = (c: Clave): { pos: number[]; rpy: number[] } => {
    const i = indice(c);
    const x = c[0] === 'm' ? actual!.modelos![i] : c[0] === 's' ? actual!.sensores![i] : objetos()![i];
    return { pos: x.pos ?? [0, 0, 0], rpy: x.rpy ?? [0, 0, 0] };
  };
  const ponerPose = (c: Clave, pos: number[], rpy: number[]) => {
    const i = indice(c);
    const x = c[0] === 'm' ? actual!.modelos![i] : c[0] === 's' ? actual!.sensores![i] : objetos()![i];
    x.pos = pos.map(r3) as [number, number, number];
    x.rpy = rpy.map((v) => Math.round(v * 1e4) / 1e4) as [number, number, number];
  };
  const claves = (): Clave[] => (actual ? [...(actual.modelos ?? []).map((_, i) => `m${i}`), ...(actual.sensores ?? []).map((_, i) => `s${i}`), ...(objetos() ?? []).map((_, i) => `o${i}`)] : []);

  /** Antes de cada cambio: el estado para deshacerlo. */
  const historia = () => {
    if (!actual) return;
    deshacer.push(JSON.stringify(actual));
    if (deshacer.length > 200) deshacer.shift();
    rehacer.length = 0;
  };
  /** Tras cada cambio: valida, aplica en caliente y redibuja los paneles. */
  const aplicar = () => {
    if (!actual) return;
    const errores = validarEscenario(actual, { modelos: modelos.map((m) => m.id), sensores: sensores.map((s) => s.id) });
    if (errores.length) mostrar(errores.join('\n'), true);
    else if ($<HTMLInputElement>('ed-caliente').checked) ctx.cargar(structuredClone(actual), true);
    dibujar();
  };
  const cambiar = (f: () => void) => {
    historia();
    f();
    aplicar();
  };
  const deshacerUno = () => {
    if (!actual || !deshacer.length) return;
    rehacer.push(JSON.stringify(actual));
    actual = JSON.parse(deshacer.pop()!);
    if (sel && !claves().includes(sel)) seleccionar(null);
    aplicar();
    mostrar('deshecho');
  };
  const rehacerUno = () => {
    if (!actual || !rehacer.length) return;
    deshacer.push(JSON.stringify(actual));
    actual = JSON.parse(rehacer.pop()!);
    aplicar();
    mostrar('rehecho');
  };

  // ------------------------------------------------------------------ manipulador 3D
  const proxy = new THREE.Object3D();
  ctx.escena.add(proxy);
  const tc = new TransformControls(ctx.camara, ctx.lienzo);
  tc.setSize(0.8);
  ctx.escena.add(tc.getHelper());
  let inicioArrastre: THREE.Matrix4 | null = null;
  const delta = new THREE.Matrix4();
  /** Tras soltar: el desplazamiento que siguen teniendo las mallas hasta que llega la escena recargada. */
  let pendiente: { clave: Clave; delta: THREE.Matrix4 } | null = null;
  tc.addEventListener('dragging-changed', (ev) => {
    const arr = (ev as unknown as { value: boolean }).value;
    ctx.controles.enabled = !arr;
    if (arr) {
      proxy.updateMatrixWorld(true);
      inicioArrastre = proxy.matrixWorld.clone();
    } else if (inicioArrastre && sel) {
      // fin del arrastre: la pose del manipulador al elemento (las mallas se quedan ahí hasta la recarga)
      proxy.updateMatrixWorld(true);
      pendiente = { clave: sel, delta: proxy.matrixWorld.clone().multiply(inicioArrastre.clone().invert()) };
      const e = new THREE.Euler().setFromQuaternion(proxy.quaternion, 'ZYX');
      const c = sel;
      cambiar(() => ponerPose(c, [proxy.position.x, proxy.position.y, proxy.position.z], [e.x, e.y, e.z]));
      inicioArrastre = null;
    }
  });
  const colocarProxy = () => {
    if (!sel || !actual) {
      tc.detach();
      return;
    }
    const { pos, rpy } = poseDe(sel);
    proxy.position.set(pos[0], pos[1], pos[2]);
    proxy.rotation.set(rpy[0], rpy[1], rpy[2], 'ZYX');
    proxy.updateMatrixWorld(true);
    tc.attach(proxy);
  };
  const modo = (m: 'translate' | 'rotate') => {
    tc.setMode(m);
    tc.setSpace(m === 'translate' ? 'world' : 'local');
    $('ed-mover').classList.toggle('activo', m === 'translate');
    $('ed-girar').classList.toggle('activo', m === 'rotate');
  };

  // recuadro de la selección
  const caja = new THREE.Box3();
  const recuadro = new THREE.Box3Helper(caja, 0x38bdf8);
  recuadro.visible = false;
  ctx.escena.add(recuadro);

  // ------------------------------------------------------------------ paneles
  const icono = (c: Clave) => (c[0] === 'm' ? '🤖' : c[0] === 's' ? '📷' : (({ box: '■', sphere: '●', cylinder: '▮', capsule: '⬭' }) as Record<string, string>)[objetos()![indice(c)].tipo]);

  const dibujarArbol = () => {
    const arbol = $('ed-arbol');
    arbol.replaceChildren();
    if (!actual) {
      arbol.append(el('p', { className: 'nota' }, 'Abre un escenario o crea uno nuevo (barra de arriba).'));
      return;
    }
    const grupos: [string, string, Clave[]][] = [
      ['m', 'Modelos', (actual.modelos ?? []).map((_, i) => `m${i}`)],
      ['s', 'Sensores', (actual.sensores ?? []).map((_, i) => `s${i}`)],
      ['o', 'Objetos', (objetos() ?? []).map((_, i) => `o${i}`)],
    ];
    for (const [k, titulo, cs] of grupos) {
      if (k === 'o' && !objetos()) continue;
      const visibles = cs.filter((c) => !filtro || nombreDe(c).toLowerCase().includes(filtro));
      const plegado = plegados.has(k);
      arbol.append(
        el(
          'div',
          { className: 'ed-grupo', onclick: () => (plegados.has(k) ? plegados.delete(k) : plegados.add(k), dibujarArbol()) },
          el('span', {}, `${plegado ? '▸' : '▾'} ${titulo}`),
          el('span', { className: 'ed-cuenta' }, String(cs.length)),
        ),
      );
      if (plegado) continue;
      for (const c of visibles)
        arbol.append(
          el(
            'div',
            {
              className: `ed-fila${c === sel ? ' sel' : ''}`,
              title: 'Clic: seleccionar · doble clic: centrar la vista',
              onclick: () => seleccionar(c),
              ondblclick: () => centrar(c),
            },
            el('span', { className: 'ed-icono' }, icono(c)),
            el('span', { className: 'ed-nombre' }, nombreDe(c)),
            el('button', { className: 'ed-mini', title: 'Duplicar (Ctrl+D)', onclick: (ev: Event) => (ev.stopPropagation(), duplicar(c)) }, '⧉'),
            el('button', { className: 'ed-mini', title: 'Borrar (Supr)', onclick: (ev: Event) => (ev.stopPropagation(), borrar(c)) }, '✕'),
          ),
        );
      if (!visibles.length) arbol.append(el('div', { className: 'ed-vacio' }, filtro ? 'nada con ese nombre' : 'ninguno: añádelos desde la biblioteca'));
    }
  };

  /** Campos x, y, z (o los tres ángulos, en grados) de un vector. */
  const vector = (v: number[], al: (v: number[]) => void, opciones: { paso: number; grados?: boolean; etiquetas?: string[] }) => {
    const d = el('div', { className: 'ed-vector' });
    v.forEach((x, k) => {
      const n = el('input', { type: 'number', step: String(opciones.paso), value: String(opciones.grados ? Math.round((x / GRADO) * 10) / 10 : r3(x)), title: opciones.etiquetas?.[k] ?? '' }) as HTMLInputElement;
      n.onchange = () => al([...d.querySelectorAll('input')].map((i) => Number((i as HTMLInputElement).value) * (opciones.grados ? GRADO : 1)));
      d.append(el('label', {}, el('span', {}, opciones.etiquetas?.[k] ?? 'xyz'[k]), n));
    });
    return d;
  };
  const campo = (titulo: string, ...hijos: Node[]) => el('div', { className: 'ed-campo' }, el('div', { className: 'ed-etiqueta' }, titulo), ...hijos);

  const dibujarPropiedades = () => {
    const p = $('ed-props');
    p.replaceChildren();
    if (!actual) return;
    if (!sel) {
      // el escenario
      const e = actual;
      const inp = (valor: string, al: (v: string) => void, tipo = 'text') => {
        const i = el('input', { type: tipo, value: valor }) as HTMLInputElement;
        i.onchange = () => cambiar(() => al(i.value));
        return i;
      };
      const cat = el('select', {}, ...Object.entries(CATEGORIAS).map(([k, n]) => new Option(n, k))) as HTMLSelectElement;
      cat.value = e.categoria;
      cat.onchange = () => cambiar(() => (e.categoria = cat.value as EscenarioV2['categoria']));
      const exito = el('select', {}, new Option('Que corra sin errores', 'ninguno'), new Option('Que se quede quieto', 'quieto')) as HTMLSelectElement;
      const ex = e.exito ? Object.keys(e.exito)[0] : 'ninguno';
      if (!['ninguno', 'quieto'].includes(ex)) exito.append(new Option(`${ex} (en el JSON)`, ex));
      exito.value = ex;
      exito.onchange = () => cambiar(() => (e.exito = exito.value === 'quieto' ? { quieto: true } : exito.value === 'ninguno' ? undefined : e.exito));
      const arch = el('input', { value: archivo }) as HTMLInputElement;
      arch.onchange = () => (archivo = arch.value.trim());
      p.append(
        el('h3', {}, 'Escenario'),
        campo('Nombre', inp(e.nombre, (v) => (e.nombre = v))),
        campo('Archivo (escenarios/…json)', arch),
        campo('Categoría', cat),
        campo('Descripción', inp(e.descripcion ?? '', (v) => (e.descripcion = v || undefined))),
        campo('Mundo', el('div', { className: 'nota' }, e.mundo.tipo === 'predefinido' ? `escena predefinida «${e.mundo.escena}»` : e.mundo.tipo === 'espacio' ? 'espacio: sin gravedad ni suelo, luz del Sol' : `terrestre: g = ${e.mundo.gravedad ?? 9.81} m/s², suelo`)),
        campo('Duración de la prueba [s]', inp(String(e.duracion ?? 5), (v) => (e.duracion = Number(v)), 'number')),
        campo('Criterio de éxito', exito),
        el('p', { className: 'nota' }, `${(e.modelos ?? []).length} modelos · ${(e.sensores ?? []).length} sensores · ${(objetos() ?? []).length} objetos. Selecciona uno en la vista o en el árbol para editarlo.`),
      );
      return;
    }
    const c = sel;
    const i = indice(c);
    const { pos, rpy } = poseDe(c);
    p.append(el('h3', {}, `${icono(c)} ${nombreDe(c)}`), el('div', { className: 'ed-tipo' }, tipoDe(c)));
    if (c[0] === 'm') {
      const m = actual.modelos![i];
      const f = modelos.find((x) => x.id === m.id);
      const pre = el('input', { value: m.prefijo ?? '', placeholder: 'sin prefijo' }) as HTMLInputElement;
      pre.onchange = () => cambiar(() => (m.prefijo = pre.value.trim() || undefined));
      p.append(
        campo('Modelo de la biblioteca', el('div', {}, `${f?.nombre ?? m.id} (${m.id})`)),
        campo('Prefijo (cuerpos, articulaciones y espacio de nombres ROS)', pre),
        el('p', { className: 'nota' }, f?.licencia ? `Licencia: ${f.licencia}${f.atribucion ? ` · ${f.atribucion}` : ''}` : ''),
      );
    } else if (c[0] === 's') {
      const s = actual.sensores![i];
      const tipo = el('select', {}, ...sensores.filter((x) => ['rgbd', 'imu', 'lidar3d', 'lidar2d', 'gnss'].includes(x.tipo)).map((x) => new Option(`${x.modelo} (${x.tipo})`, x.id))) as HTMLSelectElement;
      tipo.value = s.tipo;
      tipo.onchange = () => cambiar(() => (s.tipo = tipo.value));
      const nom = el('input', { value: s.nombre ?? '', placeholder: 'automático' }) as HTMLInputElement;
      nom.onchange = () => cambiar(() => (s.nombre = nom.value.trim() || undefined));
      const f = sensores.find((x) => x.id === s.tipo);
      p.append(campo('Sensor del catálogo', tipo), campo('Nombre', nom), el('p', { className: 'nota' }, `${f?.fabricante ?? ''} ${f?.modelo ?? ''}: mira por su +x (gíralo con el manipulador o con los ángulos).`));
    } else {
      const o = objetos()![i];
      const nom = el('input', { value: o.nombre ?? '' }) as HTMLInputElement;
      nom.onchange = () => cambiar(() => (o.nombre = nom.value.trim() || undefined));
      const tipo = el('select', {}, ...Object.entries(PRIMITIVAS).map(([k, v]) => new Option(v.nombre, k))) as HTMLSelectElement;
      tipo.value = o.tipo;
      tipo.onchange = () =>
        cambiar(() => {
          o.tipo = tipo.value as Primitiva['tipo'];
          o.tamano = [...PRIMITIVAS[o.tipo].tamano];
        });
      const masa = el('input', { type: 'number', step: '0.1', min: '0', placeholder: 'fijo', value: o.masa ? String(o.masa) : '' }) as HTMLInputElement;
      masa.onchange = () => cambiar(() => (o.masa = Number(masa.value) > 0 ? Number(masa.value) : undefined));
      const col = el('input', { type: 'color', value: '#' + (o.color ?? [0.6, 0.6, 0.65, 1]).slice(0, 3).map((x) => Math.round(x * 255).toString(16).padStart(2, '0')).join('') }) as HTMLInputElement;
      col.onchange = () => cambiar(() => (o.color = [1, 3, 5].map((k) => parseInt(col.value.slice(k, k + 2), 16) / 255).concat([1]) as [number, number, number, number]));
      p.append(
        campo('Nombre', nom),
        campo('Forma', tipo),
        campo('Medidas [m]', vector(o.tamano, (v) => cambiar(() => (o.tamano = v)), { paso: 0.01, etiquetas: PRIMITIVAS[o.tipo].etiquetas })),
        campo('Masa [kg] (vacía: fijo)', masa),
        campo('Color', col),
      );
    }
    p.append(
      campo('Posición [m]', vector(pos, (v) => cambiar(() => ponerPose(c, v, rpy)), { paso: 0.05 })),
      campo('Giro: alabeo, cabeceo, guiñada [°]', vector(rpy, (v) => cambiar(() => ponerPose(c, pos, v)), { paso: 5, grados: true, etiquetas: ['r', 'p', 'y'] })),
      el(
        'div',
        { className: 'ed-botones' },
        el('button', { onclick: () => centrar(c), title: 'C' }, 'Centrar vista'),
        el('button', { onclick: () => duplicar(c), title: 'Ctrl+D' }, 'Duplicar'),
        el('button', { className: 'peligro', onclick: () => borrar(c), title: 'Supr' }, 'Borrar'),
      ),
    );
  };

  const dibujarBiblioteca = () => {
    const b = $('ed-biblioteca');
    b.replaceChildren();
    const item = (texto: string, sub: string, dato: object) =>
      el(
        'div',
        {
          className: 'ed-item',
          draggable: true,
          title: 'Arrástralo a la vista, o clic para ponerlo en el centro',
          ondragstart: (ev: DragEvent) => ev.dataTransfer!.setData('application/x-darsena', JSON.stringify(dato)),
          onclick: () => añadir(dato as Nuevo, null),
        },
        el('span', {}, texto),
        el('span', { className: 'ed-sub' }, sub),
      );
    const f = filtro;
    const coincide = (t: string) => !f || t.toLowerCase().includes(f);
    b.append(el('div', { className: 'ed-grupo' }, 'Objetos'));
    for (const [k, v] of Object.entries(PRIMITIVAS)) if (coincide(v.nombre)) b.append(item(v.nombre, 'primitiva', { tipo: 'objeto', forma: k }));
    b.append(el('div', { className: 'ed-grupo' }, 'Modelos'));
    for (const m of modelos.filter((x) => coincide(`${x.nombre} ${x.id} ${x.categoria}`))) b.append(item(m.nombre, m.categoria, { tipo: 'modelo', id: m.id }));
    b.append(el('div', { className: 'ed-grupo' }, 'Sensores'));
    for (const s of sensores.filter((x) => ['rgbd', 'imu', 'lidar3d', 'lidar2d', 'gnss'].includes(x.tipo) && coincide(`${x.modelo} ${x.fabricante} ${x.tipo}`))) b.append(item(s.modelo, s.tipo, { tipo: 'sensor', id: s.id }));
    b.append(el('p', { className: 'nota' }, 'Un modelo propio: suelta en la vista su carpeta o su URDF, xacro, SDF o MJCF con las mallas.'));
  };

  const dibujar = () => {
    $('ed-sin').hidden = !!actual;
    dibujarArbol();
    dibujarPropiedades();
    $<HTMLButtonElement>('ed-deshacer').disabled = !deshacer.length;
    $<HTMLButtonElement>('ed-rehacer').disabled = !rehacer.length;
  };

  // ------------------------------------------------------------------ acciones
  const seleccionar = (c: Clave | null) => {
    sel = c;
    colocarProxy();
    dibujar();
  };
  const centrar = (c: Clave) => {
    const { pos } = poseDe(c);
    const desde = ctx.camara.position.clone().sub(ctx.controles.target);
    ctx.controles.target.set(pos[0], pos[1], pos[2]);
    ctx.camara.position.copy(ctx.controles.target).add(desde.setLength(Math.min(desde.length(), 3)));
    ctx.controles.update();
  };
  /** Renumera las claves tras quitar el elemento i de su lista (la selección sigue al mismo elemento). */
  const borrar = (c: Clave) => {
    if (!actual) return;
    const i = indice(c);
    cambiar(() => {
      if (c[0] === 'm') actual!.modelos!.splice(i, 1);
      else if (c[0] === 's') actual!.sensores!.splice(i, 1);
      else objetos()!.splice(i, 1);
    });
    if (sel === c) seleccionar(null);
    mostrar(`borrado (Ctrl+Z para deshacer)`);
  };
  const nombreLibre = (base: string) => {
    const usados = new Set((objetos() ?? []).map((o) => o.nombre));
    let n = 1;
    while (usados.has(`${base}_${n}`)) n++;
    return `${base}_${n}`;
  };
  const duplicar = (c: Clave) => {
    if (!actual) return;
    const i = indice(c);
    let nueva: Clave = c;
    cambiar(() => {
      const desplazar = <T extends { pos?: [number, number, number] }>(x: T): T => ({ ...structuredClone(x), pos: [r3((x.pos?.[0] ?? 0) + 0.25), x.pos?.[1] ?? 0, x.pos?.[2] ?? 0] });
      if (c[0] === 'm') {
        const m = desplazar(actual!.modelos![i]);
        const n = actual!.modelos!.filter((x) => x.id === m.id).length;
        m.prefijo = `${m.id}${n + 1}_`;
        actual!.modelos!.push(m);
        nueva = `m${actual!.modelos!.length - 1}`;
      } else if (c[0] === 's') {
        const t = { ...structuredClone(actual!.sensores![i]), nombre: undefined };
        t.pos = [r3(t.pos[0] + 0.25), t.pos[1], t.pos[2]];
        actual!.sensores!.push(t);
        nueva = `s${actual!.sensores!.length - 1}`;
      } else {
        const o = structuredClone(objetos()![i]);
        o.pos = [r3(o.pos[0] + 0.25), o.pos[1], o.pos[2]];
        o.nombre = nombreLibre((o.nombre ?? o.tipo).replace(/_\d+$/, ''));
        objetos()!.push(o);
        nueva = `o${objetos()!.length - 1}`;
      }
    });
    seleccionar(nueva);
    mostrar('duplicado: muévelo con el manipulador');
  };

  type Nuevo = { tipo: 'objeto'; forma: Primitiva['tipo'] } | { tipo: 'modelo'; id: string } | { tipo: 'sensor'; id: string };
  /** Añade algo de la biblioteca donde se suelte (o en el centro de la vista) y lo selecciona. */
  const añadir = (n: Nuevo, donde: THREE.Vector3 | null) => {
    if (!actual) return mostrar('primero abre o crea un escenario', true);
    const p = donde ?? ctx.controles.target.clone();
    let c: Clave = '';
    cambiar(() => {
      if (n.tipo === 'objeto') {
        const os = objetos();
        if (!os) return;
        const t = [...PRIMITIVAS[n.forma].tamano];
        const alto = n.forma === 'box' ? t[2] : n.forma === 'sphere' ? t[0] : t[1] + (n.forma === 'capsule' ? t[0] : 0);
        os.push({ nombre: nombreLibre(n.forma === 'box' ? 'caja' : n.forma === 'sphere' ? 'esfera' : n.forma === 'cylinder' ? 'cilindro' : 'capsula'), tipo: n.forma, tamano: t, pos: [r3(p.x), r3(p.y), r3(Math.max(0, p.z) + alto)] });
        c = `o${os.length - 1}`;
      } else if (n.tipo === 'modelo') {
        const ms = (actual!.modelos ??= []);
        const k = ms.filter((m) => m.id === n.id).length;
        ms.push({ id: n.id, pos: [r3(p.x), r3(p.y), r3(Math.max(0, p.z))], prefijo: k ? `${n.id}${k + 1}_` : undefined });
        c = `m${ms.length - 1}`;
      } else {
        const ss = (actual!.sensores ??= []);
        ss.push({ tipo: n.id, pos: [r3(p.x), r3(p.y), r3(Math.max(0, p.z) + 0.3)], rpy: [0, 0, 0] });
        c = `s${ss.length - 1}`;
      }
    });
    if (c) seleccionar(c);
    mostrar('añadido: muévelo con el manipulador (M: mover · G: girar)');
  };

  // ------------------------------------------------------------------ vista: seleccionar, soltar
  const rayo = (cx: number, cy: number) => {
    const r = ctx.lienzo.getBoundingClientRect();
    const ray = new THREE.Raycaster();
    ray.setFromCamera(new THREE.Vector2(((cx - r.left) / r.width) * 2 - 1, -((cy - r.top) / r.height) * 2 + 1), ctx.camara);
    return ray;
  };
  const puntoBajo = (cx: number, cy: number) => {
    const ray = rayo(cx, cy);
    const hit = ray.intersectObjects(ctx.mallas(), false)[0];
    return hit?.point ?? ray.ray.intersectPlane(new THREE.Plane(new THREE.Vector3(0, 0, 1), 0), new THREE.Vector3());
  };
  let abajo: { x: number; y: number } | null = null;
  ctx.lienzo.addEventListener('pointerdown', (ev) => (abajo = ev.button === 0 ? { x: ev.clientX, y: ev.clientY } : null));
  ctx.lienzo.addEventListener('pointerup', (ev) => {
    if (!abajo || !actual) return;
    const movido = Math.hypot(ev.clientX - abajo.x, ev.clientY - abajo.y) > 5;
    abajo = null;
    if (movido || tc.dragging || (tc as unknown as { axis: string | null }).axis) return;
    // clic: el elemento de la malla pinchada (o nada: deseleccionar)
    const mallas = ctx.mallas();
    const hits = rayo(ev.clientX, ev.clientY).intersectObjects(mallas, false);
    const k = hits.map((h) => elementos[mallas.indexOf(h.object as THREE.Mesh)]).find((x) => x);
    seleccionar(k && claves().includes(k) ? k : null);
  });
  ctx.lienzo.addEventListener('dragover', (ev) => {
    if (!ev.dataTransfer) return;
    if (ev.dataTransfer.types.includes('application/x-darsena') || ev.dataTransfer.types.includes('Files')) {
      ev.preventDefault();
      ev.dataTransfer.dropEffect = 'copy';
    }
  });
  ctx.lienzo.addEventListener('drop', async (ev) => {
    if (!ev.dataTransfer) return;
    const donde = puntoBajo(ev.clientX, ev.clientY);
    const dato = ev.dataTransfer.getData('application/x-darsena');
    if (dato) {
      ev.preventDefault();
      añadir(JSON.parse(dato) as Nuevo, donde);
      return;
    }
    if (!ev.dataTransfer.types.includes('Files')) return;
    ev.preventDefault();
    // un modelo nuevo: sus ficheros al servidor (npm run modelo -- añadir, con el validador)
    const { raiz, ficheros } = await ficherosSoltados(ev.dataTransfer);
    if (!ficheros.some((f) => /\.(urdf|xacro|sdf|xml)$/i.test(f.ruta))) return mostrar('suelta la carpeta del modelo o su URDF, xacro, SDF o MJCF (con las mallas)', true);
    mostrar(`añadiendo «${raiz}» a la biblioteca (${ficheros.length} ficheros)…`);
    const cuerpo = { nombre: raiz, ficheros: await Promise.all(ficheros.map(async (f) => ({ ruta: f.ruta, datos: await base64(f.fichero) }))) };
    const r = await fetch('./api/modelos/anadir', { method: 'POST', body: JSON.stringify(cuerpo) });
    const j = await r.json();
    if (!r.ok) return mostrar(`no se añade: ${j.error}`, true);
    modelos = await fetch('./api/modelos').then((x) => x.json());
    dibujarBiblioteca();
    if (actual) añadir({ tipo: 'modelo', id: j.ficha.id }, donde);
    mostrar(`«${j.ficha.id}» en la biblioteca: ${j.articulaciones} articulaciones, ${j.actuadores} actuadores${j.ficha.avisos?.length ? `\navisos del validador:\n${j.ficha.avisos.join('\n')}` : ''}`);
  });

  // ------------------------------------------------------------------ barra: escenarios
  const selEsc = $<HTMLSelectElement>('ed-escenarios');
  const rellenarLista = () => {
    selEsc.replaceChildren(new Option('Abrir escenario…', ''));
    for (const [cat, etiqueta] of Object.entries(CATEGORIAS)) {
      const g = el('optgroup', { label: etiqueta });
      for (const e of lista.filter((x) => x.categoria === cat).sort((a, b) => a.nombre.localeCompare(b.nombre))) g.append(new Option(`${e.nombre}${e.version === 1 ? ' (v1)' : ''}`, e.archivo));
      if (g.children.length) selEsc.append(g);
    }
  };
  rellenarLista();
  const empezar = (e: EscenarioV2, a: string) => {
    actual = e;
    archivo = a;
    deshacer.length = 0;
    rehacer.length = 0;
    seleccionar(null);
    ctx.cargar(structuredClone(actual), false);
  };
  selEsc.onchange = async () => {
    if (!selEsc.value) return;
    const a = selEsc.value;
    empezar(aV2(await fetch(`./api/escenarios/${a}`).then((r) => r.json())), a);
    mostrar(actual!.exito ? `criterio de éxito: ${JSON.stringify(actual!.exito)}` : 'abierto');
  };
  const plantillas = $<HTMLSelectElement>('ed-nuevo');
  plantillas.replaceChildren(new Option('Nuevo…', ''), ...Object.entries(PLANTILLAS).map(([k, [n]]) => new Option(n, k)));
  plantillas.onchange = () => {
    if (!plantillas.value) return;
    empezar(PLANTILLAS[plantillas.value][1](), `escenario-${Date.now().toString(36)}`);
    plantillas.value = '';
    selEsc.value = '';
    mostrar('nuevo: arrastra modelos, sensores y objetos desde la biblioteca');
  };
  const guardar = async () => {
    if (!actual) return;
    if (!/^[a-z0-9_-]+$/.test(archivo)) return mostrar('archivo: solo minúsculas, números, - y _ (en las propiedades del escenario)', true);
    const r = await fetch(`./api/escenarios/${archivo}`, { method: 'PUT', body: JSON.stringify(actual) });
    const j = await r.json();
    if (!r.ok) return mostrar(`no se guarda:\n${(j.errores ?? [j.error]).join('\n')}`, true);
    lista = await fetch('./api/escenarios').then((x) => x.json());
    rellenarLista();
    selEsc.value = archivo;
    mostrar(`guardado en escenarios/${archivo}.json`);
  };
  $('ed-guardar').onclick = guardar;
  $('ed-duplicar').onclick = () => {
    if (!actual) return;
    actual = { ...structuredClone(actual), nombre: `${actual.nombre} (copia)` };
    archivo = `${archivo}-copia`;
    selEsc.value = '';
    dibujar();
    mostrar('copia: cambia el archivo en las propiedades del escenario y guárdala');
  };
  $('ed-probar').onclick = async () => {
    if (!archivo || !actual) return;
    await guardar();
    mostrar('probando sin interfaz…');
    const r = await fetch(`./api/escenarios/${archivo}/ejecutar`, { method: 'POST' });
    const j = await r.json();
    mostrar(`${j.ok ? '✓ cumple' : '✗ no cumple'}: ${j.motivo}${j.segundos ? ` · ${j.segundos.toFixed(1)} s` : ''}`, !j.ok);
  };
  $('ed-mover').onclick = () => modo('translate');
  $('ed-girar').onclick = () => modo('rotate');
  $('ed-deshacer').onclick = deshacerUno;
  $('ed-rehacer').onclick = rehacerUno;
  modo('translate');

  // pestañas de la izquierda (escena · biblioteca) y buscador
  const pestaña = (cual: 'escena' | 'biblioteca') => {
    $('ed-arbol').hidden = cual !== 'escena';
    $('ed-biblioteca').hidden = cual !== 'biblioteca';
    $('ed-tab-escena').classList.toggle('activo', cual === 'escena');
    $('ed-tab-biblioteca').classList.toggle('activo', cual === 'biblioteca');
  };
  $('ed-tab-escena').onclick = () => pestaña('escena');
  $('ed-tab-biblioteca').onclick = () => pestaña('biblioteca');
  $<HTMLInputElement>('ed-buscar').oninput = (ev) => {
    filtro = (ev.target as HTMLInputElement).value.trim().toLowerCase();
    dibujarArbol();
    dibujarBiblioteca();
  };
  dibujarBiblioteca();
  pestaña('escena');

  // ------------------------------------------------------------------ teclado
  window.addEventListener('keydown', (ev) => {
    const t = ev.target as HTMLElement;
    if (!actual || ['INPUT', 'SELECT', 'TEXTAREA'].includes(t.tagName)) return;
    const ctrl = ev.ctrlKey || ev.metaKey;
    const k = ev.key.toLowerCase();
    const hecho = () => (ev.preventDefault(), ev.stopImmediatePropagation());
    if (ctrl && k === 'z' && !ev.shiftKey) return hecho(), deshacerUno();
    if (ctrl && (k === 'y' || (k === 'z' && ev.shiftKey))) return hecho(), rehacerUno();
    if (ctrl && k === 's') return hecho(), void guardar();
    if (ctrl && k === 'd' && sel) return hecho(), duplicar(sel);
    if ((k === 'delete' || k === 'supr') && sel) return hecho(), borrar(sel);
    if (k === 'escape') return hecho(), seleccionar(null);
    if (!sel) return;
    if (k === 'm') return hecho(), modo('translate');
    if (k === 'g') return hecho(), modo('rotate');
    if (k === 'c') return hecho(), centrar(sel);
  }, true);

  dibujar();

  return {
    alCargar(el2) {
      elementos = el2 ?? [];
      pendiente = null;
    },
    trasMallas() {
      const mallas = ctx.mallas();
      // arrastre en curso: las mallas del elemento siguen al manipulador (la simulación se cambia al soltar)
      if (inicioArrastre && sel) {
        proxy.updateMatrixWorld(true);
        delta.copy(proxy.matrixWorld).multiply(inicioArrastre.clone().invert());
        mallas.forEach((m, i) => elementos[i] === sel && m.matrix.premultiply(delta));
      } else if (pendiente) {
        const p = pendiente;
        mallas.forEach((m, i) => elementos[i] === p.clave && m.matrix.premultiply(p.delta));
      }
      // recuadro de lo seleccionado
      recuadro.visible = false;
      if (!sel) return;
      caja.makeEmpty();
      mallas.forEach((m, i) => {
        if (elementos[i] !== sel || !m.geometry) return;
        m.geometry.computeBoundingBox();
        if (m.geometry.boundingBox) caja.union(m.geometry.boundingBox.clone().applyMatrix4(m.matrix));
      });
      recuadro.visible = !caja.isEmpty();
    },
  };
}
