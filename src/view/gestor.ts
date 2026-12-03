// Gestor de escenarios en la página (hito 14), con el servidor local: biblioteca por categoría, crear desde una
// plantilla, colocar modelos, sensores y objetos del mundo (con un clic o arrastrándolos en la vista 3D) y editar sus
// parámetros, guardar (validado), duplicar, ejecutar la prueba y ver su criterio de éxito. Cada cambio se aplica en
// caliente: la simulación sigue (reloj, robot, ROS) con el escenario nuevo.
// Hito 17: arrastrar para colocar (Mayúsculas + arrastrar mueve lo más cercano), objetos del mundo editables y
// modelos nuevos soltando su carpeta o su URDF/xacro/SDF/MJCF en la vista (se añaden a la biblioteca).
import * as THREE from 'three';
import type { EscenarioV2, Primitiva } from '../escenarios/escenario';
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
  /** Escena 3D (para el marcador al arrastrar) y controles de la cámara (se paran mientras se arrastra). */
  escena: THREE.Scene;
  controles: { enabled: boolean };
}

/** Medidas por defecto (de MuJoCo: semiejes, radio, radio y semialtura) y etiquetas de cada primitiva. */
const PRIMITIVAS: Record<Primitiva['tipo'], { tamano: number[]; etiquetas: string[] }> = {
  box: { tamano: [0.1, 0.1, 0.1], etiquetas: ['½x', '½y', '½z'] },
  sphere: { tamano: [0.1], etiquetas: ['radio'] },
  cylinder: { tamano: [0.1, 0.1], etiquetas: ['radio', '½alto'] },
  capsule: { tamano: [0.05, 0.1], etiquetas: ['radio', '½alto'] },
};

/** Ficheros de un DataTransfer (carpetas incluidas), con su ruta relativa. */
async function ficherosSoltados(dt: DataTransfer): Promise<{ raiz: string; ficheros: { ruta: string; fichero: File }[] }> {
  const out: { ruta: string; fichero: File }[] = [];
  const entradas = [...dt.items].map((i) => i.webkitGetAsEntry()).filter((e): e is FileSystemEntry => !!e);
  // sin entradas (otros navegadores o un DataTransfer creado a mano): los ficheros sueltos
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
  // una carpeta: sus ficheros, relativos a ella; ficheros sueltos: tal cual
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
    const lo = $('esc-objetos');
    const objs = e.mundo.tipo !== 'predefinido' ? (e.mundo.objetos ?? []) : [];
    lo.replaceChildren(...objs.map((o, i) => filaObjeto(o, i)));
    $('esc-objetos-bloque').hidden = e.mundo.tipo === 'predefinido';
  };

  /** Fila de un objeto del mundo: tipo, medidas, masa (vacía: fijo) y pose. */
  const filaObjeto = (o: Primitiva, i: number) => {
    const d = fila(
      o.nombre ?? `objeto ${i + 1}`,
      `o${i}`,
      o.pos,
      o.rpy ?? [0, 0, 0],
      (v) => ((o.pos = v as [number, number, number]), aplicar()),
      (v) => ((o.rpy = v as [number, number, number]), aplicar()),
      () => (mundoObjetos()!.splice(i, 1), dibujar(), aplicar()),
    );
    const linea = document.createElement('div');
    linea.style.cssText = 'display:flex;gap:3px;align-items:center;margin-top:4px;font-size:11px;color:#64748b';
    const tipo = document.createElement('select');
    for (const t of Object.keys(PRIMITIVAS)) tipo.append(new Option(t, t));
    tipo.value = o.tipo;
    tipo.style.padding = '2px';
    tipo.onchange = () => {
      o.tipo = tipo.value as Primitiva['tipo'];
      o.tamano = [...PRIMITIVAS[o.tipo].tamano];
      dibujar();
      aplicar();
    };
    linea.append(tipo);
    PRIMITIVAS[o.tipo].etiquetas.forEach((et, k) => {
      const n = document.createElement('input');
      n.type = 'number';
      n.step = '0.01';
      n.min = '0.001';
      n.value = String(r3(o.tamano[k] ?? PRIMITIVAS[o.tipo].tamano[k]));
      n.title = `${et} [m]`;
      n.style.padding = '3px';
      n.onchange = () => ((o.tamano[k] = Number(n.value)), aplicar());
      linea.append(n);
    });
    const masa = document.createElement('input');
    masa.type = 'number';
    masa.step = '0.1';
    masa.min = '0';
    masa.placeholder = 'fijo';
    masa.title = 'masa [kg]; vacío: fijo';
    masa.value = o.masa ? String(o.masa) : '';
    masa.style.padding = '3px';
    masa.onchange = () => ((o.masa = Number(masa.value) > 0 ? Number(masa.value) : undefined), aplicar());
    linea.append('kg', masa);
    d.append(linea);
    return d;
  };
  const mundoObjetos = () => (actual && actual.mundo.tipo !== 'predefinido' ? (actual.mundo.objetos ??= []) : null);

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

  for (const [boton, tipo] of [['esc-objeto-caja', 'box'], ['esc-objeto-esfera', 'sphere'], ['esc-objeto-cilindro', 'cylinder']] as const)
    $(boton).onclick = () => {
      const os = mundoObjetos();
      if (!os) return;
      os.push({ nombre: `${tipo}_${os.length + 1}`, tipo, tamano: [...PRIMITIVAS[tipo].tamano], pos: [0, 0, PRIMITIVAS[tipo].tamano.at(-1)!] });
      colocando = `o${os.length - 1}`;
      dibujar();
      aplicar();
      mostrar('pincha o arrastra en la vista dónde va (se apoya encima de lo que haya)');
    };

  // ---- colocar en la vista: un clic, o arrastrar (la cámara se queda quieta mientras se arrastra)
  /** Punto de la escena bajo el puntero (encima de lo que haya, o en el suelo z = 0). */
  const puntoBajo = (cx: number, cy: number): THREE.Vector3 | null => {
    const r = ctx.lienzo.getBoundingClientRect();
    const ndc = new THREE.Vector2(((cx - r.left) / r.width) * 2 - 1, -((cy - r.top) / r.height) * 2 + 1);
    const ray = new THREE.Raycaster();
    ray.setFromCamera(ndc, ctx.camara);
    // al arrastrar, en el plano horizontal de la base del elemento (conserva su altura; si no, el rayo choca con el
    // propio elemento y lo sube encima de sí mismo)
    if (planoArrastre !== null) return ray.ray.intersectPlane(new THREE.Plane(new THREE.Vector3(0, 0, 1), -planoArrastre), new THREE.Vector3());
    const hit = ray.intersectObjects(ctx.mallas(), false)[0];
    return hit?.point ?? ray.ray.intersectPlane(new THREE.Plane(new THREE.Vector3(0, 0, 1), 0), new THREE.Vector3());
  };
  /** Altura del plano en que se arrastra (la base del elemento), o null: encima de lo que haya. */
  let planoArrastre: number | null = null;
  /** Posición del elemento que se coloca (m3, s0, o2), y su «altura» sobre lo que pisa. */
  const posDe = (clave: string): number[] | undefined => {
    const i = Number(clave.slice(1));
    return clave[0] === 'm' ? (actual?.modelos?.[i]?.pos ?? [0, 0, 0]) : clave[0] === 's' ? actual?.sensores?.[i]?.pos : mundoObjetos()?.[i]?.pos;
  };
  const altura = (clave: string) => {
    if (clave[0] === 's') return 0.3; // los sensores, 30 cm por encima (como en un soporte)
    if (clave[0] === 'o') {
      const o = mundoObjetos()![Number(clave.slice(1))];
      return o.tipo === 'box' ? o.tamano[2] : o.tipo === 'sphere' ? o.tamano[0] : o.tamano[1] + (o.tipo === 'capsule' ? o.tamano[0] : 0);
    }
    return 0;
  };
  const poner = (clave: string, p: THREE.Vector3) => {
    const i = Number(clave.slice(1));
    const v: [number, number, number] = [r3(p.x), r3(p.y), r3(Math.max(0, p.z) + altura(clave))];
    if (clave[0] === 'm') actual!.modelos![i].pos = v;
    else if (clave[0] === 's') actual!.sensores![i].pos = v;
    else mundoObjetos()![i].pos = v;
  };
  // marcador del arrastre: un aro en el suelo bajo el puntero
  const marcador = new THREE.Mesh(new THREE.RingGeometry(0.06, 0.09, 32), new THREE.MeshBasicMaterial({ color: 0x38bdf8, transparent: true, opacity: 0.9, depthTest: false, side: THREE.DoubleSide }));
  marcador.renderOrder = 20;
  marcador.visible = false;
  ctx.escena.add(marcador);

  let arrastre: { clave: string; x: number; y: number; t: number; movido: boolean } | null = null;
  let base = 0;
  ctx.lienzo.addEventListener('pointerdown', (ev) => {
    if (!actual || ev.button !== 0) return;
    let clave = colocando;
    // Mayúsculas + arrastrar: lo más cercano en 3D a donde se pincha (modelo, sensor u objeto), a menos de 80 cm;
    // en 3D para distinguir un brazo de la mesa en que está (los dos en el mismo x, y)
    if (!clave && ev.shiftKey) {
      const p = puntoBajo(ev.clientX, ev.clientY);
      if (!p) return;
      const candidatos = [
        ...(actual.modelos ?? []).map((m, i) => [`m${i}`, m.pos ?? [0, 0, 0]] as const),
        ...(actual.sensores ?? []).map((s, i) => [`s${i}`, s.pos] as const),
        ...(mundoObjetos() ?? []).map((o, i) => [`o${i}`, o.pos] as const),
      ];
      let mejor: [string, number] | null = null;
      for (const [k, q] of candidatos) {
        const d = Math.hypot(q[0] - p.x, q[1] - p.y, q[2] - p.z);
        if (d < 0.8 && (!mejor || d < mejor[1])) mejor = [k, d];
      }
      if (!mejor) return;
      clave = mejor[0];
    }
    if (!clave) return;
    const q = posDe(clave);
    base = q ? Math.max(0, q[2] - altura(clave)) : 0;
    arrastre = { clave, x: ev.clientX, y: ev.clientY, t: performance.now(), movido: false };
    ctx.controles.enabled = false;
    ctx.lienzo.setPointerCapture(ev.pointerId);
  });
  ctx.lienzo.addEventListener('pointermove', (ev) => {
    if (!arrastre) return;
    if (Math.hypot(ev.clientX - arrastre.x, ev.clientY - arrastre.y) > 5) arrastre.movido = true;
    if (!arrastre.movido) return;
    planoArrastre = base;
    const p = puntoBajo(ev.clientX, ev.clientY);
    if (!p) return;
    marcador.position.set(p.x, p.y, Math.max(0, p.z) + 0.003);
    marcador.visible = true;
    mostrar(`${arrastre.clave[0] === 'm' ? 'modelo' : arrastre.clave[0] === 's' ? 'sensor' : 'objeto'} a (${r3(p.x)}, ${r3(p.y)}, ${r3(Math.max(0, p.z) + altura(arrastre.clave))}) m: suelta para dejarlo`);
  });
  const terminar = (ev: PointerEvent) => {
    if (!arrastre) return;
    const a = arrastre;
    arrastre = null;
    marcador.visible = false;
    ctx.controles.enabled = true;
    // un clic (sin moverse): encima de lo que se pinche; el final de un arrastre: en el plano de su base
    const p = puntoBajo(ev.clientX, ev.clientY);
    planoArrastre = null;
    if (!p || (!a.movido && (performance.now() - a.t > 600 || a.clave !== colocando))) return;
    poner(a.clave, p);
    colocando = null;
    dibujar();
    aplicar();
  };
  ctx.lienzo.addEventListener('pointerup', terminar);
  ctx.lienzo.addEventListener('pointercancel', () => {
    arrastre = null;
    planoArrastre = null;
    marcador.visible = false;
    ctx.controles.enabled = true;
  });

  // ---- soltar un modelo nuevo (su carpeta o su URDF, xacro, SDF o MJCF con las mallas) en la vista
  ctx.lienzo.addEventListener('dragover', (ev) => {
    if (!ev.dataTransfer?.types.includes('Files')) return;
    ev.preventDefault();
    ev.dataTransfer.dropEffect = 'copy';
  });
  ctx.lienzo.addEventListener('drop', async (ev) => {
    if (!ev.dataTransfer?.types.includes('Files')) return;
    ev.preventDefault();
    const donde = puntoBajo(ev.clientX, ev.clientY);
    const { raiz, ficheros } = await ficherosSoltados(ev.dataTransfer);
    if (!ficheros.some((f) => /\.(urdf|xacro|sdf|xml)$/i.test(f.ruta))) return mostrar('suelta la carpeta del modelo o su URDF, xacro, SDF o MJCF (con las mallas)', true);
    mostrar(`añadiendo «${raiz}» a la biblioteca (${ficheros.length} ficheros)…`);
    const cuerpo = { nombre: raiz, ficheros: await Promise.all(ficheros.map(async (f) => ({ ruta: f.ruta, datos: await base64(f.fichero) }))) };
    const r = await fetch('./api/modelos/anadir', { method: 'POST', body: JSON.stringify(cuerpo) });
    const j = await r.json();
    if (!r.ok) return mostrar(`no se añade: ${j.error}`, true);
    modelos = await fetch('./api/modelos').then((x) => x.json());
    selModelo.replaceChildren(...modelos.map((m) => new Option(`${m.nombre} (${m.categoria})`, m.id)));
    selModelo.value = j.ficha.id;
    const avisos = j.ficha.avisos?.length ? `\navisos del validador:\n${j.ficha.avisos.join('\n')}` : '';
    if (actual && donde) {
      const ms = (actual.modelos ??= []);
      ms.push({ id: j.ficha.id, pos: [r3(donde.x), r3(donde.y), r3(Math.max(0, donde.z))] });
      dibujar();
      aplicar();
    }
    mostrar(`«${j.ficha.id}» en la biblioteca (modelos/${j.ficha.id}): ${j.articulaciones} articulaciones, ${j.actuadores} actuadores${actual ? '; colocado donde se soltó' : ''}${avisos}`);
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
