// Editor de escenarios, como el de un programa 3D: árbol de la escena a la izquierda (con buscador y lo que se puede
// añadir), propiedades del elemento seleccionado a la derecha, y en la vista: clic para seleccionar, manipulador para
// mover y girar, arrastrar desde «Añadir» o soltar ficheros de un modelo nuevo. Todo lo que se abre (un ejemplo, un
// escenario guardado o uno nuevo) es un escenario editable.
//   - mover y girar no recompila: la simulación en marcha se cambia en sitio (src/escenarios/mover.ts), así el
//     elemento sigue al manipulador sin retardo; el resto de cambios se aplican en caliente (sin cortar ROS ni el reloj);
//   - las articulaciones de un modelo se mueven con deslizadores y la postura se puede guardar como la inicial;
//   - deshacer y rehacer, duplicar, borrar, atajos; exportar el escenario o el modelo de MuJoCo.
// Necesita el servidor local (guarda en escenarios/ y añade modelos a la biblioteca); sin él, solo los ejemplos.
import * as THREE from 'three';
import { TransformControls } from 'three/examples/jsm/controls/TransformControls.js';
import type { EscenarioV2, Primitiva } from '../escenarios/escenario';
import { aV2, validarEscenario } from '../escenarios/escenario';
import type { Articulacion } from '../escenarios/mover';

export interface ContextoEditor {
  /** Carga un escenario en la simulación (en caliente si ya hay una). */
  cargar: (e: EscenarioV2, caliente: boolean) => void;
  /** Mueve un elemento en la simulación en marcha (sin recompilar). */
  mover: (clave: string, pos: number[], rpy: number[]) => void;
  /** Pone una articulación en un valor en la simulación en marcha. */
  articulacion: (nombre: string, valor: number) => void;
  /** Reasignación de topics, en la simulación en marcha. */
  remap: (mapa: Record<string, string>) => void;
  /** Se ha abierto un escenario (para encuadrar la vista). */
  alAbrir: (e: EscenarioV2) => void;
  /** Ejemplos (escenas predefinidas): clave → nombre. */
  ejemplos: [string, string][];
  camara: THREE.PerspectiveCamera;
  lienzo: HTMLCanvasElement;
  /** Mallas de la escena, una por geom (en el orden de los geoms). */
  mallas: () => THREE.Mesh[];
  escena: THREE.Scene;
  /** Controles de la cámara: se paran mientras se usa el manipulador; su objetivo se centra en lo seleccionado. */
  controles: { enabled: boolean; target: THREE.Vector3; update(): void };
}

export interface Editor {
  /** Abre «diferencial» (un ejemplo), «escenario:<archivo>», «modelo:<id>» o «nuevo:<plantilla>». */
  abrir(que: string): Promise<void>;
  /** Vuelve al instante 0 (recarga sin traspaso). */
  reiniciar(): void;
  /** El escenario abierto. */
  readonly actual: EscenarioV2 | null;
  /** La simulación ha cargado una escena: el elemento de cada geom y las articulaciones. */
  alCargar(elementos: (string | null)[] | undefined, articulaciones: Articulacion[]): void;
  /** Valores actuales de las articulaciones (unas veces por segundo). */
  alArticulaciones(valores: { nombre: string; q: number }[]): void;
  /** Cambia el nombre de un topic (se guarda en el escenario: ros.remap). */
  reasignar(original: string, nuevo: string): void;
  /** Tras colocar las mallas en cada fotograma: el recuadro de la selección. */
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
  terrestre: ['Terrestre vacío (10 × 10 m)', () => ({ version: 2, nombre: 'nuevo escenario terrestre', categoria: 'terrestre', mundo: { tipo: 'terrestre', objetos: [] }, modelos: [], sensores: [], duracion: 5 })],
  grande: ['Terrestre grande (100 × 100 m)', () => ({ version: 2, nombre: 'nuevo escenario grande', categoria: 'terrestre', mundo: { tipo: 'terrestre', suelo: { tamano: [100, 100] }, objetos: [] }, modelos: [], sensores: [], duracion: 5 })],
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
export function el<K extends keyof HTMLElementTagNameMap>(tag: K, props: Record<string, unknown> = {}, ...hijos: (Node | string | null | undefined)[]): HTMLElementTagNameMap[K] {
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
  let articulaciones: Articulacion[] = [];
  const deshacer: string[] = [];
  const rehacer: string[] = [];
  let filtro = '';
  const plegados = new Set<string>();

  const mostrar = (texto: string, error = false) => {
    const s = $('ed-estado');
    s.textContent = texto.split('\n')[0];
    s.title = texto;
    s.style.color = error ? '#f87171' : '#94a3b8';
    $('ed-mensaje').textContent = texto.includes('\n') ? texto : '';
  };

  const objetos = () => (actual ? (actual.mundo.objetos ??= []) : null);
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
  const elemento = (c: Clave) => {
    const i = indice(c);
    return c[0] === 'm' ? actual!.modelos![i] : c[0] === 's' ? actual!.sensores![i] : objetos()![i];
  };
  const poseDe = (c: Clave): { pos: number[]; rpy: number[] } => {
    const x = elemento(c);
    return { pos: x.pos ?? [0, 0, 0], rpy: x.rpy ?? [0, 0, 0] };
  };
  const ponerPose = (c: Clave, pos: number[], rpy: number[]) => {
    const x = elemento(c);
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
    else ctx.cargar(structuredClone(actual), true);
    dibujar();
  };
  const cambiar = (f: () => void) => {
    historia();
    f();
    aplicar();
  };
  /** Cambio de pose: en la simulación en marcha, sin recompilar. */
  const cambiarPose = (c: Clave, pos: number[], rpy: number[]) => {
    historia();
    ponerPose(c, pos, rpy);
    const p = poseDe(c);
    ctx.mover(c, p.pos, p.rpy);
    colocarProxy();
    dibujar();
  };
  const deshacerUno = () => {
    if (!actual || !deshacer.length) return;
    rehacer.push(JSON.stringify(actual));
    actual = JSON.parse(deshacer.pop()!);
    if (sel && !claves().includes(sel)) sel = null;
    aplicar();
    colocarProxy();
    mostrar('deshecho');
  };
  const rehacerUno = () => {
    if (!actual || !rehacer.length) return;
    deshacer.push(JSON.stringify(actual));
    actual = JSON.parse(rehacer.pop()!);
    aplicar();
    colocarProxy();
    mostrar('rehecho');
  };

  // ------------------------------------------------------------------ manipulador 3D
  const proxy = new THREE.Object3D();
  ctx.escena.add(proxy);
  const tc = new TransformControls(ctx.camara, ctx.lienzo);
  tc.setSize(0.8);
  ctx.escena.add(tc.getHelper());
  let arrastrando = false;
  const poseProxy = () => {
    const e = new THREE.Euler().setFromQuaternion(proxy.quaternion, 'ZYX');
    return { pos: [proxy.position.x, proxy.position.y, proxy.position.z], rpy: [e.x, e.y, e.z] };
  };
  tc.addEventListener('dragging-changed', (ev) => {
    arrastrando = (ev as unknown as { value: boolean }).value;
    ctx.controles.enabled = !arrastrando;
    if (!arrastrando && sel) {
      // fin del arrastre: la pose al escenario (la simulación ya está ahí)
      const { pos, rpy } = poseProxy();
      cambiarPose(sel, pos, rpy);
    }
  });
  // durante el arrastre, la simulación sigue al manipulador (sin recompilar: sin retardo)
  let ultimoEnvio = 0;
  tc.addEventListener('objectChange', () => {
    if (!arrastrando || !sel) return;
    const ahora = performance.now();
    if (ahora - ultimoEnvio < 15) return;
    ultimoEnvio = ahora;
    const { pos, rpy } = poseProxy();
    ctx.mover(sel, pos, rpy);
  });
  const colocarProxy = () => {
    if (!sel || !actual || !claves().includes(sel)) {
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
      arbol.append(el('p', { className: 'nota', style: 'padding:0 8px' }, 'Abre un ejemplo o un escenario, o crea uno nuevo, con «Abrir» (arriba).'));
      return;
    }
    arbol.append(
      el(
        'div',
        { className: `ed-fila${sel === null ? ' sel' : ''}`, title: 'El mundo y el escenario: suelo, gravedad, criterio de éxito…', onclick: () => seleccionar(null) },
        el('span', { className: 'ed-icono' }, '🌍'),
        el('span', { className: 'ed-nombre' }, actual.mundo.tipo === 'predefinido' ? `${actual.nombre} (ejemplo)` : actual.nombre),
      ),
    );
    const grupos: [string, string, Clave[]][] = [
      ['m', 'Modelos', (actual.modelos ?? []).map((_, i) => `m${i}`)],
      ['s', 'Sensores', (actual.sensores ?? []).map((_, i) => `s${i}`)],
      ['o', 'Objetos', (objetos() ?? []).map((_, i) => `o${i}`)],
    ];
    for (const [k, titulo, cs] of grupos) {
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
      if (!visibles.length) arbol.append(el('div', { className: 'ed-vacio' }, filtro ? 'nada con ese nombre' : 'ninguno: añádelos desde «Añadir»'));
    }
    if (actual.mundo.tipo === 'predefinido') arbol.append(el('p', { className: 'nota', style: 'padding:6px 8px' }, 'En un ejemplo, el robot y la sala vienen con la escena: lo que añadas (objetos, modelos, sensores) se puede mover, girar y borrar.'));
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
  const campo = (titulo: string, ...hijos: (Node | null)[]) => el('div', { className: 'ed-campo' }, el('div', { className: 'ed-etiqueta' }, titulo), ...hijos);

  /** Deslizadores de las articulaciones de un modelo (la simulación las sigue al instante). */
  const deslizadores = new Map<string, { rango: HTMLInputElement; num: HTMLInputElement; giro: boolean }>();
  const panelArticulaciones = (c: Clave): Node[] => {
    const js = articulaciones.filter((a) => a.clave === c);
    deslizadores.clear();
    if (!js.length) return [];
    const m = actual!.modelos![indice(c)];
    const pre = m.prefijo ?? '';
    const sinPrefijo = (n: string) => (pre && n.startsWith(pre) ? n.slice(pre.length) : n);
    const caja = el('div', { className: 'art' });
    for (const a of js) {
      const giro = a.tipo === 'giro';
      const f = giro ? 1 / GRADO : 1;
      const rango = el('input', { type: 'range', min: String(a.min * f), max: String(a.max * f), step: giro ? '0.5' : '0.001', value: String(a.q * f) }) as HTMLInputElement;
      const num = el('input', { type: 'number', step: giro ? '1' : '0.01', value: String(Math.round(a.q * f * 10) / 10) }) as HTMLInputElement;
      const poner = (v: number) => {
        rango.value = String(v);
        num.value = String(Math.round(v * 10) / 10);
        ctx.articulacion(a.nombre, v / f);
      };
      rango.oninput = () => poner(Number(rango.value));
      num.onchange = () => poner(Number(num.value));
      deslizadores.set(a.nombre, { rango, num, giro });
      caja.append(el('div', { className: 'ed-etiqueta', title: a.nombre }, `${sinPrefijo(a.nombre)} ${giro ? '[°]' : '[m]'}`), rango, num);
    }
    const guardarPostura = () =>
      cambiar(() => {
        m.postura = Object.fromEntries(
          js.map((a) => {
            const d = deslizadores.get(a.nombre)!;
            return [sinPrefijo(a.nombre), Math.round((Number(d.rango.value) * (d.giro ? GRADO : 1)) * 1e4) / 1e4];
          }),
        );
      });
    return [
      campo(
        `Articulaciones (${js.length})`,
        caja,
        el(
          'div',
          { className: 'ed-botones' },
          el('button', { onclick: () => (guardarPostura(), mostrar('postura guardada como la inicial (⟲ para empezar desde ella)')), title: 'Al reiniciar (⟲) o al abrir el escenario, el modelo empieza en esta postura' }, 'Guardar como postura inicial'),
          m.postura ? el('button', { className: 'sec', onclick: () => cambiar(() => (m.postura = undefined)), title: 'Volver a la postura de la ficha del modelo' }, 'Quitar') : null,
        ),
        el('p', { className: 'nota' }, 'Mueve los deslizadores (mejor en pausa: ⏸). La simulación las pone ahí al instante; los servos de posición se quedan con esa consigna.'),
      ),
    ];
  };

  const dibujarPropiedades = () => {
    const p = $('ed-props');
    p.replaceChildren();
    deslizadores.clear();
    if (!actual) return;
    if (!sel) {
      // el escenario y su mundo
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
      const m = e.mundo;
      const mundo: Node[] = [];
      if (m.tipo === 'predefinido') mundo.push(campo('Mundo', el('div', { className: 'nota' }, `escena de ejemplo «${m.escena}»: su sala y su robot vienen con ella. Puedes añadirle objetos, modelos y sensores; para un mundo de otro tamaño, crea uno nuevo (Abrir → Nuevo).`)));
      else if (m.tipo === 'terrestre') {
        const tam = m.suelo?.tamano ?? [10, 10];
        mundo.push(
          campo(
            'Suelo [m]',
            vector(tam, (v) => cambiar(() => (m.suelo = { ...(m.suelo ?? {}), tamano: [Math.max(1, v[0]), Math.max(1, v[1])] })), { paso: 5, etiquetas: ['x', 'y'] }),
            el('div', { className: 'ed-botones' }, ...[10, 50, 200].map((n) => el('button', { className: 'sec', onclick: () => cambiar(() => (m.suelo = { ...(m.suelo ?? {}), tamano: [n, n] })) }, `${n} × ${n}`))),
          ),
          campo('Gravedad [m/s²]', inp(String(m.gravedad ?? 9.81), (v) => (m.gravedad = Number(v)), 'number')),
        );
      } else mundo.push(campo('Mundo', el('div', { className: 'nota' }, 'espacio: sin gravedad ni suelo, luz del Sol; el tamaño no tiene límite.')));
      p.append(
        el('h3', {}, 'Escenario'),
        campo('Nombre', inp(e.nombre, (v) => (e.nombre = v))),
        campo('Archivo (escenarios/…json)', arch),
        campo('Categoría', cat),
        campo('Descripción', inp(e.descripcion ?? '', (v) => (e.descripcion = v || undefined))),
        ...mundo,
        campo('Duración de la prueba [s]', inp(String(e.duracion ?? 5), (v) => (e.duracion = Number(v)), 'number')),
        campo('Criterio de éxito', exito),
        el(
          'div',
          { className: 'ed-botones' },
          el('button', { className: 'sec', onclick: () => void probar(), title: 'Guardar y correrlo sin interfaz hasta su duración, con su criterio de éxito' }, '▶ Probar'),
          el('button', { className: 'sec', onclick: copia, title: 'Seguir editando una copia (con otro archivo)' }, 'Hacer una copia'),
        ),
      );
      if (e.tarea) p.append(el('p', { className: 'nota' }, `Tarea de demostración: ${e.tarea.tipo === 'recoger' ? `el brazo mueve ${e.tarea.movimientos.length} piezas` : `drones en cola por una ruta de ${e.tarea.ruta.length} puntos`} (corre sola al abrir o al reiniciar con ⟲).`));
      p.append(el('p', { className: 'nota' }, `${(e.modelos ?? []).length} modelos · ${(e.sensores ?? []).length} sensores · ${(objetos() ?? []).length} objetos. Pincha uno en la vista o en el árbol para editarlo.`));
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
      p.append(campo('Modelo de la biblioteca', el('div', {}, `${f?.nombre ?? m.id} (${m.id})`)), campo('Prefijo (cuerpos, articulaciones y espacio de nombres ROS)', pre));
      p.append(...panelArticulaciones(c));
      if (f?.licencia) p.append(el('p', { className: 'nota' }, `Licencia: ${f.licencia}${f.atribucion ? ` · ${f.atribucion}` : ''}`));
    } else if (c[0] === 's') {
      const s = actual.sensores![i];
      const tipo = el('select', {}, ...sensores.filter((x) => ['rgbd', 'imu', 'lidar3d', 'lidar2d', 'gnss'].includes(x.tipo)).map((x) => new Option(`${x.modelo} (${x.tipo})`, x.id))) as HTMLSelectElement;
      tipo.value = s.tipo;
      tipo.onchange = () => cambiar(() => (s.tipo = tipo.value));
      const nom = el('input', { value: s.nombre ?? '', placeholder: 'automático' }) as HTMLInputElement;
      nom.onchange = () => cambiar(() => (s.nombre = nom.value.trim() || undefined));
      const f = sensores.find((x) => x.id === s.tipo);
      p.append(campo('Sensor del catálogo', tipo), campo('Nombre', nom), el('p', { className: 'nota' }, `${f?.fabricante ?? ''} ${f?.modelo ?? ''}: mira por su +x (gíralo con el manipulador o con los ángulos). Lo que mide sale en el panel «Sensores» de abajo y sus topics en «ROS 2 · topics».`));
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
      p.append(campo('Nombre', nom), campo('Forma', tipo), campo('Medidas [m]', vector(o.tamano, (v) => cambiar(() => (o.tamano = v)), { paso: 0.01, etiquetas: PRIMITIVAS[o.tipo].etiquetas })), campo('Masa [kg] (vacía: fijo)', masa), campo('Color', col));
    }
    p.append(
      campo('Posición [m]', vector(pos, (v) => cambiarPose(c, v, rpy), { paso: 0.05 })),
      campo('Giro: alabeo, cabeceo, guiñada [°]', vector(rpy, (v) => cambiarPose(c, pos, v), { paso: 5, grados: true, etiquetas: ['r', 'p', 'y'] })),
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
    b.append(el('div', { className: 'ed-grupo' }, 'Un robot propio'));
    const topic = el('input', { value: '/robot_description', title: 'Topic con el URDF (std_msgs/String, como el de robot_state_publisher)' }) as HTMLInputElement;
    b.append(
      el('p', { className: 'nota', style: 'margin:2px 6px' }, 'Suelta en la vista su carpeta o su URDF, xacro, SDF o MJCF con las mallas. O tómalo de ROS (con robot_state_publisher en marcha y el puente arrancado):'),
      el('div', { style: 'display:flex;gap:4px;padding:0 6px' }, topic, el('button', { style: 'width:auto', onclick: () => void desdeTopic(topic.value.trim()) }, 'Cargar')),
    );
  };

  const dibujar = () => {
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
  const borrar = (c: Clave) => {
    if (!actual) return;
    const i = indice(c);
    if (sel === c) sel = null;
    cambiar(() => {
      if (c[0] === 'm') actual!.modelos!.splice(i, 1);
      else if (c[0] === 's') actual!.sensores!.splice(i, 1);
      else objetos()!.splice(i, 1);
    });
    colocarProxy();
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
    if (!actual) return mostrar('primero abre o crea un escenario (Abrir, arriba)', true);
    const p = donde ?? ctx.controles.target.clone();
    let c: Clave = '';
    cambiar(() => {
      if (n.tipo === 'objeto') {
        const os = objetos()!;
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

  /** Modelo nuevo en la biblioteca (ficheros soltados o del topic): se añade a la escena donde se pidió. */
  const modeloAñadido = async (j: { ficha: { id: string; avisos?: string[] }; articulaciones: number; actuadores: number }, donde: THREE.Vector3 | null) => {
    modelos = await fetch('./api/modelos').then((x) => x.json());
    dibujarBiblioteca();
    if (actual) añadir({ tipo: 'modelo', id: j.ficha.id }, donde);
    mostrar(`«${j.ficha.id}» en la biblioteca: ${j.articulaciones} articulaciones, ${j.actuadores} actuadores${j.ficha.avisos?.length ? `\navisos del validador:\n${j.ficha.avisos.join('\n')}` : ''}`);
  };
  const desdeTopic = async (topic: string) => {
    if (!/^\/[A-Za-z0-9_/]+$/.test(topic)) return mostrar('topic: un nombre como /robot_description', true);
    mostrar(`esperando el URDF de ${topic} (ROS en WSL)…`);
    const r = await fetch('./api/modelos/desde-topic', { method: 'POST', body: JSON.stringify({ topic }) });
    const j = await r.json();
    if (!r.ok) return mostrar(`no se añade: ${j.error}`, true);
    await modeloAñadido(j, null);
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
    // clic: el elemento de la malla pinchada (o nada: el escenario)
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
    // un escenario exportado (JSON): se abre
    const fs = [...ev.dataTransfer.files];
    if (fs.length === 1 && /\.json$/i.test(fs[0].name)) {
      try {
        const e = aV2(JSON.parse(await fs[0].text()));
        const errores = validarEscenario(e, { modelos: modelos.map((m) => m.id), sensores: sensores.map((s) => s.id) });
        if (errores.length) return mostrar(`ese JSON no es un escenario válido:\n${errores.join('\n')}`, true);
        empezar(e, fs[0].name.replace(/\.json$/i, '').toLowerCase().replace(/[^a-z0-9_-]/g, '-'));
        return mostrar('escenario abierto: guárdalo para tenerlo en escenarios/');
      } catch (err) {
        return mostrar(`no se lee: ${(err as Error).message}`, true);
      }
    }
    // un modelo nuevo: sus ficheros al servidor (npm run modelo -- añadir, con el validador)
    const { raiz, ficheros } = await ficherosSoltados(ev.dataTransfer);
    if (!ficheros.some((f) => /\.(urdf|xacro|sdf|xml)$/i.test(f.ruta))) return mostrar('suelta la carpeta del modelo o su URDF, xacro, SDF o MJCF (con las mallas), o un escenario .json', true);
    mostrar(`añadiendo «${raiz}» a la biblioteca (${ficheros.length} ficheros)…`);
    const cuerpo = { nombre: raiz, ficheros: await Promise.all(ficheros.map(async (f) => ({ ruta: f.ruta, datos: await base64(f.fichero) }))) };
    const r = await fetch('./api/modelos/anadir', { method: 'POST', body: JSON.stringify(cuerpo) });
    const j = await r.json();
    if (!r.ok) return mostrar(`no se añade: ${j.error}`, true);
    await modeloAñadido(j, donde);
  });

  // ------------------------------------------------------------------ barra: abrir, guardar
  const selAbrir = $<HTMLSelectElement>('abrir');
  const rellenarAbrir = () => {
    selAbrir.replaceChildren(new Option('Abrir…', ''));
    selAbrir.append(el('optgroup', { label: 'Nuevo' }, ...Object.entries(PLANTILLAS).map(([k, [n]]) => new Option(n, `nuevo:${k}`))));
    selAbrir.append(el('optgroup', { label: 'Ejemplos' }, ...ctx.ejemplos.map(([k, n]) => new Option(n, k))));
    for (const [cat, etiqueta] of Object.entries(CATEGORIAS)) {
      const g = el('optgroup', { label: `Escenarios · ${etiqueta}` });
      for (const e of lista.filter((x) => x.categoria === cat).sort((a, b) => a.nombre.localeCompare(b.nombre))) g.append(new Option(`${e.nombre}${e.version === 1 ? ' (v1)' : ''}`, `escenario:${e.archivo}`));
      if (g.children.length) selAbrir.append(g);
    }
  };
  rellenarAbrir();
  const empezar = (e: EscenarioV2, a: string) => {
    actual = e;
    archivo = a;
    deshacer.length = 0;
    rehacer.length = 0;
    sel = null;
    colocarProxy();
    dibujar();
    ctx.alAbrir(e);
    ctx.cargar(structuredClone(actual), false);
  };
  const abrir = async (que: string) => {
    if (!que) return;
    if (que.startsWith('nuevo:')) {
      empezar(PLANTILLAS[que.slice(6)][1](), `escenario-${Date.now().toString(36)}`);
      mostrar('nuevo: arrastra modelos, sensores y objetos desde «Añadir»');
    } else if (que.startsWith('escenario:')) {
      const a = que.slice(10);
      empezar(aV2(await fetch(`./api/escenarios/${a}`).then((r) => r.json())), a);
      mostrar(actual!.exito ? `criterio de éxito: ${JSON.stringify(actual!.exito)}` : 'abierto');
    } else if (que.startsWith('modelo:')) {
      const id = que.slice(7);
      empezar({ version: 2, nombre: modelos.find((m) => m.id === id)?.nombre ?? id, categoria: 'terrestre', mundo: { tipo: 'terrestre', objetos: [] }, modelos: [{ id }], sensores: [] }, `${id}-${Date.now().toString(36)}`);
    } else {
      const n = ctx.ejemplos.find(([k]) => k === que)?.[1] ?? que;
      empezar({ version: 2, nombre: n, categoria: /^orbita/.test(que) ? 'espacio' : que === 'mesa_rpo' ? 'mesa' : 'terrestre', mundo: { tipo: 'predefinido', escena: que } }, `mi-${que.replace(/_/g, '-')}`);
      mostrar('ejemplo abierto: puedes añadirle cosas y guardarlo como escenario tuyo');
    }
    selAbrir.value = [...selAbrir.options].some((o) => o.value === que) ? que : '';
  };
  selAbrir.onchange = () => void abrir(selAbrir.value);

  const guardar = async () => {
    if (!actual) return;
    if (!/^[a-z0-9_-]+$/.test(archivo)) return mostrar('archivo: solo minúsculas, números, - y _ (en las propiedades del escenario: 🌍 en el árbol)', true);
    const r = await fetch(`./api/escenarios/${archivo}`, { method: 'PUT', body: JSON.stringify(actual) });
    const j = await r.json();
    if (!r.ok) return mostrar(`no se guarda:\n${(j.errores ?? [j.error]).join('\n')}`, true);
    lista = await fetch('./api/escenarios').then((x) => x.json());
    rellenarAbrir();
    selAbrir.value = `escenario:${archivo}`;
    mostrar(`guardado en escenarios/${archivo}.json`);
  };
  const copia = () => {
    if (!actual) return;
    actual = { ...structuredClone(actual), nombre: `${actual.nombre} (copia)` };
    archivo = `${archivo}-copia`;
    selAbrir.value = '';
    dibujar();
    mostrar('copia: cambia el archivo si quieres y guárdala');
  };
  const probar = async () => {
    if (!archivo || !actual) return;
    await guardar();
    mostrar('probando sin interfaz…');
    const r = await fetch(`./api/escenarios/${archivo}/ejecutar`, { method: 'POST' });
    const j = await r.json();
    mostrar(`${j.ok ? '✓ cumple' : '✗ no cumple'}: ${j.motivo}${j.segundos ? ` · ${j.segundos.toFixed(1)} s` : ''}`, !j.ok);
  };
  $('ed-guardar').onclick = () => void guardar();
  $('ed-mover').onclick = () => modo('translate');
  $('ed-girar').onclick = () => modo('rotate');
  $('ed-deshacer').onclick = deshacerUno;
  $('ed-rehacer').onclick = rehacerUno;
  modo('translate');

  // pestañas de la izquierda (escena · añadir) y buscador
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
  window.addEventListener(
    'keydown',
    (ev) => {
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
    },
    true,
  );

  dibujar();

  return {
    abrir,
    reiniciar() {
      if (actual) ctx.cargar(structuredClone(actual), false);
    },
    get actual() {
      return actual;
    },
    alCargar(el2, arts) {
      elementos = el2 ?? [];
      articulaciones = arts;
      if (sel && !claves().includes(sel)) sel = null;
      colocarProxy();
      // los deslizadores de las articulaciones dependen de lo cargado
      if (sel?.[0] === 'm' && !document.activeElement?.closest('#ed-props')) dibujarPropiedades();
    },
    alArticulaciones(valores) {
      for (const v of valores) {
        const d = deslizadores.get(v.nombre);
        if (!d || document.activeElement === d.rango || document.activeElement === d.num) continue;
        const x = v.q * (d.giro ? 1 / GRADO : 1);
        d.rango.value = String(x);
        d.num.value = String(Math.round(x * 10) / 10);
      }
    },
    reasignar(original, nuevo) {
      if (!actual) return;
      historia();
      const mapa = { ...(actual.ros?.remap ?? {}) };
      if (!nuevo || nuevo === original) delete mapa[original];
      else mapa[original] = nuevo;
      if (Object.keys(mapa).length) actual.ros = { ...(actual.ros ?? {}), remap: mapa };
      else delete actual.ros;
      ctx.remap(mapa);
      mostrar(nuevo && nuevo !== original ? `${original} → ${nuevo} (guarda el escenario para conservarlo)` : `${original}: con su nombre original`);
      dibujar();
    },
    trasMallas() {
      const mallas = ctx.mallas();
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
