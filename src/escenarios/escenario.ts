// Escenarios v2 (hito 14): un mundo (terrestre, espacio o una escena predefinida), modelos de la biblioteca con su
// pose, sensores del catálogo, controlador, fallos programados y criterio de éxito, todo en un JSON de escenarios/.
// Los crea y edita el gestor de la página (o a mano); los ejecutan la página, `npm run headless -- --escenario`,
// `npm run escenario` y `npm test`.
//
// {
//   "version": 2, "nombre": "UR5e en la mesa", "categoria": "terrestre",
//   "mundo": { "tipo": "terrestre", "gravedad": 9.81, "suelo": { "tamano": [10, 10] } },
//   "modelos": [{ "id": "mesa_trabajo" }, { "id": "ur5e", "pos": [0, 0, 0.75] }],
//   "sensores": [{ "tipo": "d435", "pos": [1, 0, 1.4], "rpy": [0, 0.6, 3.1416] }],
//   "duracion": 5, "exito": { "quieto": true }
// }
import { SCENES } from '../core/escenas';
import { escenaConModelos, lector, rpyAQuat, type Colocacion, type Ficha, type Lector } from '../modelos/biblioteca';
import { leerSensor } from '../sensores/catalogo';
import { sensoresMjcf, type Montaje } from '../sensores/montaje';
import type { Escenario, Exito } from '../control/escenario';
import type { Imperfecciones } from '../core/imperfecciones';

export type Categoria = 'terrestre' | 'espacio' | 'mesa';

export interface Primitiva {
  nombre?: string;
  tipo: 'box' | 'sphere' | 'cylinder' | 'capsule';
  /** Medidas de MuJoCo (semiejes de la caja, radio, radio y semialtura) [m]. */
  tamano: number[];
  pos: [number, number, number];
  rpy?: [number, number, number];
  color?: [number, number, number, number];
  /** Con masa se mueve (cuerpo libre); sin ella, fija. */
  masa?: number;
}

export type Mundo =
  /** Una escena generada por código (src/core/escenas.ts), tal cual. */
  | { tipo: 'predefinido'; escena: string; objetos?: Primitiva[] }
  | { tipo: 'terrestre'; gravedad?: number; suelo?: { tamano?: [number, number]; color?: [number, number, number, number] }; objetos?: Primitiva[]; paso?: number; integrador?: Integrador }
  /** Sin gravedad local ni suelo; luz del Sol (dirección en el mundo). */
  | { tipo: 'espacio'; sol?: [number, number, number]; objetos?: Primitiva[]; paso?: number; integrador?: Integrador };

/**
 * Integrador de MuJoCo: implicitfast (por defecto: estable con contactos y amortiguamiento) o RK4 (más preciso
 * en vuelo libre: conserva mejor el momento de un sistema sin fuerzas exteriores).
 */
export type Integrador = 'implicitfast' | 'RK4' | 'Euler' | 'implicit';

export interface Zona {
  nombre: string;
  prefijo: string;
  min: [number, number, number];
  max: [number, number, number];
}

export interface SensorExtra {
  /** id del catálogo (sensores/<id>.json). */
  tipo: string;
  nombre?: string;
  /**
   * Fijo en el mundo, en esta pose: posición [m] y roll, pitch, yaw [rad] como en URDF (ejes fijos x, y, z).
   * El sensor mira por su +x: con pitch positivo, hacia abajo.
   */
  pos: [number, number, number];
  rpy?: [number, number, number];
}

export interface EscenarioV2 {
  version: 2;
  nombre: string;
  descripcion?: string;
  categoria: Categoria;
  mundo: Mundo;
  modelos?: Colocacion[];
  sensores?: SensorExtra[];
  /**
   * Zonas que se vigilan: cuántos cuerpos cuyo nombre empieza por `prefijo` tienen su centro dentro de la caja
   * [min, max] (p. ej. piezas en su caja). Se publica en /darsena/zona/<nombre> (std_msgs/UInt16) y vale de
   * criterio de éxito («enZona»).
   */
  zonas?: Zona[];
  /** Puntos de paso para el controlador «puntos» (dron): posición [m] y guiñada [rad]. */
  puntosDePaso?: { p: [number, number, number]; yaw?: number }[];
  /** Imperfecciones del hardware real en los mandos que llegan de ROS (hito 16): latencia, pérdidas, holgura… */
  imperfecciones?: Imperfecciones;
  /** Velocidades iniciales de cuerpos libres: lineal en el mundo [m/s] y angular en el cuerpo [rad/s]. */
  inicial?: { cuerpo: string; v?: [number, number, number]; w?: [number, number, number] }[];
  semilla?: number;
  aleatorizar?: boolean;
  controlador?: 'acople' | 'cubesat' | 'cubesat-sol' | 'captura' | 'puntos' | 'inspeccion' | 'ninguno';
  mandos?: Escenario['mandos'];
  fallos?: string[];
  duracion?: number;
  /** Sin criterio: basta con que corra sin errores ni valores no finitos. */
  exito?: Exito;
  /**
   * ROS: reasignación de topics (como el remapping de ROS: «/cmd_vel» → «/robot1/cmd_vel»). Vale para lo que la
   * simulación publica y para lo que escucha.
   */
  ros?: { remap?: Record<string, string> };
  /** Tarea de demostración que corre dentro de la simulación (también en la página): ver src/core/tareas.ts. */
  tarea?: Tarea;
  /** Vista inicial de la cámara de la página: desde dónde y hacia dónde mira [m]. */
  vista?: { desde: [number, number, number]; hacia: [number, number, number] };
}

/** Tareas de demostración (src/core/tareas.ts). */
export type Tarea =
  /** Un brazo con pinza mueve piezas: cada movimiento, de un punto a otro (centro de la pieza, en el mundo). */
  | { tipo: 'recoger'; movimientos: { de: [number, number, number]; a: [number, number, number] }[]; alturaPaso?: number; velocidad?: number; pinzaAbierta?: number }
  /** Drones en cola: recorren la misma ruta cerrada uno detrás de otro, separados `separacion` segundos. */
  | { tipo: 'cola'; ruta: [number, number, number][]; velocidad?: number; separacion?: number; vueltas?: number };

/** Escenario v1 (hito 10: «escena» por nombre) → v2. */
export function aV2(e: Escenario | EscenarioV2): EscenarioV2 {
  if ((e as EscenarioV2).version === 2) return e as EscenarioV2;
  const v = e as Escenario;
  const modelo = v.escena.startsWith('modelo:') ? v.escena.slice(7) : null;
  const espacio = /^orbita/.test(v.escena);
  return {
    version: 2,
    nombre: v.nombre,
    categoria: modelo ? 'terrestre' : v.escena === 'mesa_rpo' ? 'mesa' : espacio ? 'espacio' : 'terrestre',
    mundo: modelo ? { tipo: 'terrestre' } : { tipo: 'predefinido', escena: v.escena },
    modelos: modelo ? [{ id: modelo }] : undefined,
    semilla: v.semilla,
    aleatorizar: v.aleatorizar,
    controlador: v.controlador,
    mandos: v.mandos,
    fallos: v.fallos,
    duracion: v.duracion,
    exito: v.exito,
  };
}

// ---------------------------------------------------------------- validación
const esNum = (x: unknown) => typeof x === 'number' && Number.isFinite(x);
const esVec = (x: unknown, n: number) => Array.isArray(x) && x.length === n && x.every(esNum);

/** Comprueba un escenario (v1 o v2) y devuelve los errores con su ruta («modelos[1].pos: …»). */
export function validarEscenario(x: unknown, opciones: { modelos?: string[]; sensores?: string[] } = {}): string[] {
  const err: string[] = [];
  if (!x || typeof x !== 'object') return ['el escenario tiene que ser un objeto JSON'];
  const o = x as Record<string, unknown>;
  if (typeof o.nombre !== 'string' || !o.nombre.trim()) err.push('nombre: falta (un texto)');
  if (o.version !== 2) {
    // v1
    if (typeof o.escena !== 'string') err.push('escena: falta (o usa "version": 2 con "mundo")');
    else if (!SCENES[o.escena] && !o.escena.startsWith('modelo:')) err.push(`escena: «${o.escena}» no existe (hay: ${Object.keys(SCENES).join(', ')})`);
    if (!esNum(o.duracion)) err.push('duracion: falta (segundos)');
    if (!o.exito) err.push('exito: falta el criterio de éxito');
    return err;
  }
  if (!['terrestre', 'espacio', 'mesa'].includes(o.categoria as string)) err.push('categoria: terrestre, espacio o mesa');
  const m = o.mundo as Record<string, unknown> | undefined;
  if (!m || typeof m !== 'object') err.push('mundo: falta ({ "tipo": "terrestre" }, { "tipo": "espacio" } o { "tipo": "predefinido", "escena": … })');
  else if (m.tipo === 'predefinido') {
    if (!SCENES[m.escena as string]) err.push(`mundo.escena: «${String(m.escena)}» no existe (hay: ${Object.keys(SCENES).join(', ')})`);
    validarObjetos(m.objetos, err);
  } else if (m.tipo === 'terrestre' || m.tipo === 'espacio') {
    if (m.gravedad !== undefined && !esNum(m.gravedad)) err.push('mundo.gravedad: un número (m/s²)');
    if (m.integrador !== undefined && !['implicitfast', 'RK4', 'Euler', 'implicit'].includes(m.integrador as string)) err.push('mundo.integrador: implicitfast, RK4, Euler o implicit');
    // en el espacio, sin contactos, se puede ir con pasos más largos (actitud de un satélite: 20 ms)
    const pasoMax = m.tipo === 'espacio' ? 0.05 : 0.01;
    if (m.paso !== undefined && !(esNum(m.paso) && (m.paso as number) > 0 && (m.paso as number) <= pasoMax)) err.push(`mundo.paso: entre 0 y ${String(pasoMax).replace('.', ',')} s`);
    validarObjetos(m.objetos, err);
    const su = m.suelo as { tamano?: unknown } | undefined;
    if (su?.tamano !== undefined && !(esVec(su.tamano, 2) && (su.tamano as number[]).every((v) => v > 0))) err.push('mundo.suelo.tamano: dos números positivos [x, y] (m)');
  } else err.push(`mundo.tipo: «${String(m.tipo)}» no vale (terrestre, espacio o predefinido)`);
  ((o.modelos as unknown[]) ?? []).forEach((p, i) => {
    const q = p as Record<string, unknown>;
    if (typeof q.id !== 'string') err.push(`modelos[${i}].id: falta`);
    else if (opciones.modelos && !opciones.modelos.includes(q.id)) err.push(`modelos[${i}].id: «${q.id}» no está en la biblioteca`);
    if (q.pos !== undefined && !esVec(q.pos, 3)) err.push(`modelos[${i}].pos: tres números [x, y, z]`);
    if (q.rpy !== undefined && !esVec(q.rpy, 3)) err.push(`modelos[${i}].rpy: tres ángulos [rad]`);
    if (q.postura !== undefined && !(q.postura && typeof q.postura === 'object' && Object.values(q.postura).every(esNum))) err.push(`modelos[${i}].postura: articulación → valor (rad o m)`);
  });
  const claves = ((o.modelos as Colocacion[]) ?? []).map((q) => `${q.id}|${q.prefijo ?? ''}`);
  if (new Set(claves).size < claves.length) err.push('modelos: dos ejemplares del mismo modelo necesitan prefijos distintos («prefijo»: "a_")');
  ((o.sensores as unknown[]) ?? []).forEach((p, i) => {
    const q = p as Record<string, unknown>;
    if (typeof q.tipo !== 'string') err.push(`sensores[${i}].tipo: falta (id del catálogo)`);
    else if (opciones.sensores && !opciones.sensores.includes(q.tipo)) err.push(`sensores[${i}].tipo: «${q.tipo}» no está en el catálogo`);
    if (!esVec(q.pos, 3)) err.push(`sensores[${i}].pos: tres números [x, y, z]`);
    if (q.rpy !== undefined && !esVec(q.rpy, 3)) err.push(`sensores[${i}].rpy: tres ángulos [rad]`);
  });
  if (o.duracion !== undefined && !(esNum(o.duracion) && (o.duracion as number) > 0)) err.push('duracion: segundos (> 0)');
  if (o.controlador !== undefined && !['acople', 'cubesat', 'cubesat-sol', 'captura', 'puntos', 'inspeccion', 'ninguno'].includes(o.controlador as string)) err.push('controlador: acople, cubesat, cubesat-sol, captura, puntos, inspeccion o ninguno');
  if (o.controlador === 'puntos' && !((o.puntosDePaso as unknown[]) ?? []).length) err.push('puntosDePaso: el controlador «puntos» los necesita');
  ((o.puntosDePaso as unknown[]) ?? []).forEach((p, i) => {
    if (!esVec((p as Record<string, unknown>).p, 3)) err.push(`puntosDePaso[${i}].p: tres números [x, y, z]`);
  });
  ((o.inicial as unknown[]) ?? []).forEach((p, i) => {
    const q = p as Record<string, unknown>;
    if (typeof q.cuerpo !== 'string') err.push(`inicial[${i}].cuerpo: falta`);
    if (q.v !== undefined && !esVec(q.v, 3)) err.push(`inicial[${i}].v: tres números [m/s]`);
    if (q.w !== undefined && !esVec(q.w, 3)) err.push(`inicial[${i}].w: tres números [rad/s]`);
  });
  if (o.exito !== undefined) {
    const e = o.exito as Record<string, unknown>;
    if (!['acoplado', 'posicion', 'huella', 'quieto', 'giroMax', 'apuntadoSol', 'captura', 'enZona', 'puntosDePaso', 'inspeccion'].some((k) => k in e)) err.push('exito: acoplado, posicion, huella, quieto, giroMax, apuntadoSol, captura, enZona, puntosDePaso o inspeccion');
  }
  if (o.imperfecciones !== undefined) {
    const im = o.imperfecciones as Record<string, unknown>;
    for (const k of Object.keys(im)) {
      if (!['latencia', 'jitter', 'perdida', 'velocidadMax', 'zonaMuerta', 'holgura'].includes(k)) err.push(`imperfecciones.${k}: no existe (latencia, jitter, perdida, velocidadMax, zonaMuerta, holgura)`);
      else if (!(esNum(im[k]) && (im[k] as number) >= 0)) err.push(`imperfecciones.${k}: un número ≥ 0`);
    }
    if (esNum(im.perdida) && (im.perdida as number) >= 1) err.push('imperfecciones.perdida: probabilidad < 1');
  }
  ((o.zonas as unknown[]) ?? []).forEach((p, i) => {
    const q = p as Record<string, unknown>;
    if (typeof q.nombre !== 'string' || !/^[a-z0-9_]+$/.test(q.nombre)) err.push(`zonas[${i}].nombre: minúsculas, números y _ (va en el topic)`);
    if (typeof q.prefijo !== 'string') err.push(`zonas[${i}].prefijo: falta`);
    if (!esVec(q.min, 3) || !esVec(q.max, 3)) err.push(`zonas[${i}]: min y max, tres números cada uno`);
  });
  const ros = o.ros as { remap?: Record<string, unknown> } | undefined;
  for (const [k, v] of Object.entries(ros?.remap ?? {})) if (!/^\/[A-Za-z0-9_/]+$/.test(k) || typeof v !== 'string' || !/^\/[A-Za-z0-9_/]+$/.test(v)) err.push(`ros.remap: «${k}» → «${String(v)}»: nombres de topic que empiecen por /`);
  if (o.tarea !== undefined) {
    const t = o.tarea as Record<string, unknown>;
    if (t.tipo === 'recoger') {
      if (!Array.isArray(t.movimientos) || !t.movimientos.length || !t.movimientos.every((x: Record<string, unknown>) => esVec(x?.de, 3) && esVec(x?.a, 3))) err.push('tarea.movimientos: lista de { de: [x, y, z], a: [x, y, z] }');
    } else if (t.tipo === 'cola') {
      if (!Array.isArray(t.ruta) || t.ruta.length < 2 || !t.ruta.every((x: unknown) => esVec(x, 3))) err.push('tarea.ruta: al menos dos puntos [x, y, z]');
    } else err.push('tarea.tipo: recoger o cola');
  }
  if (o.exito !== undefined && 'enZona' in (o.exito as object)) {
    const z = (o.exito as { enZona: { zona: string } }).enZona;
    if (!((o.zonas as Zona[]) ?? []).some((x) => x.nombre === z.zona)) err.push(`exito.enZona.zona: «${z.zona}» no está en zonas`);
  }
  return err;
}

function validarObjetos(objetos: unknown, err: string[]) {
  ((objetos as unknown[]) ?? []).forEach((p, i) => {
    const q = p as Record<string, unknown>;
    if (!['box', 'sphere', 'cylinder', 'capsule'].includes(q.tipo as string)) err.push(`mundo.objetos[${i}].tipo: box, sphere, cylinder o capsule`);
    if (!Array.isArray(q.tamano) || !q.tamano.every(esNum) || !q.tamano.every((v: number) => v > 0)) err.push(`mundo.objetos[${i}].tamano: números positivos`);
    if (!esVec(q.pos, 3)) err.push(`mundo.objetos[${i}].pos: tres números [x, y, z]`);
  });
}

// ---------------------------------------------------------------- construcción
const f6 = (x: number) => +x.toFixed(6);
const v3 = (v: number[] | undefined, def = [0, 0, 0]) => (v ?? def).map(f6).join(' ');

function primitivas(objetos: Primitiva[] = []): string {
  return objetos
    .map((p, i) => {
      const n = p.nombre ?? `objeto_${i}`;
      const g = `<geom name="${n}" type="${p.tipo}" size="${p.tamano.map(f6).join(' ')}" rgba="${(p.color ?? [0.6, 0.6, 0.65, 1]).join(' ')}"${p.masa ? ` mass="${p.masa}"` : ''}/>`;
      return p.masa
        ? `<body name="${n}_cuerpo" pos="${v3(p.pos)}" quat="${rpyAQuat(p.rpy)}"><freejoint/>${g}</body>`
        : g.replace('/>', ` pos="${v3(p.pos)}" quat="${rpyAQuat(p.rpy)}"/>`);
    })
    .join('\n    ');
}

/** Lo que necesita el runner para crear la simulación. */
export interface EscenaConstruida {
  xml: string;
  archivos?: Map<string, Uint8Array>;
  montajes: Montaje[];
  /** Escena predefinida de la que parte (para los laboratorios RPO, la aleatorización…), o null. */
  base: string | null;
  /** Aplicar el primer keyframe (postura «home» de los modelos de Menagerie). */
  keyframe: boolean;
  /** Hay modelos de la biblioteca (sus articulaciones van en /joint_states). */
  conModelos: boolean;
  inicial?: EscenarioV2['inicial'];
  zonas?: Zona[];
  /** Robot móvil diferencial de la biblioteca (el primero) y su cuerpo base. */
  diferencial?: NonNullable<NonNullable<Ficha['movil']>['diferencial']> & { base: string };
  imperfecciones?: Imperfecciones;
  /** Ajustes de contacto de los modelos (Ficha.contactos), con el prefijo de cada ejemplar. */
  contactos?: Partial<Record<'agarre' | 'ruedas' | 'patas', string[]>>;
  /** Posturas iniciales de los modelos (Ficha.postura). */
  posturas?: Record<string, number>;
  /** Política entrenada de la marcha (ruta en la biblioteca), si algún modelo la tiene. */
  politica?: string;
  /** Cuerpo raíz de cada modelo colocado (prefijo + raíz de su ficha), en el orden del escenario: para el editor. */
  raices?: string[];
  /** Tarea de demostración del escenario (EscenarioV2.tarea). */
  tarea?: Tarea;
  /** Postura inicial dada en el escenario para cada ejemplar (articulación con prefijo → valor): tras el keyframe. */
  posturasColocadas?: Record<string, number>;
  /** Articulaciones con el nombre del driver real (fichas de los modelos, ver Ficha.alias). */
  alias?: NonNullable<Ficha['alias']>;
}

/** Sensores extra fijos en el mundo: un soporte con un site por sensor (la primera RGB-D se llama «rgbd»). */
async function sensoresExtra(sensores: SensorExtra[], l: Lector): Promise<{ cuerpos: string; montajes: Montaje[] }> {
  const montajes: Montaje[] = [];
  const cuerpos: string[] = [];
  let hayRgbd = false;
  for (const [i, s] of sensores.entries()) {
    const ficha = await leerSensor(s.tipo, l);
    const site = ficha.tipo === 'rgbd' && !hayRgbd ? 'rgbd' : `sensor_${s.nombre ?? `${s.tipo}_${i}`}`;
    if (ficha.tipo === 'rgbd') hayRgbd = true;
    cuerpos.push(`<body name="soporte_${site}" pos="${v3(s.pos)}" quat="${rpyAQuat(s.rpy)}"><site name="${site}"/><geom type="box" size="0.012 0.045 0.012" rgba="0.15 0.15 0.17 1" contype="0" conaffinity="0"/></body>`);
    montajes.push({ ficha, site, ns: '', nombre: s.nombre ?? `${s.tipo}_${i}` });
  }
  return { cuerpos: cuerpos.join('\n    '), montajes };
}

/** De un escenario (o un nombre de escena, «modelo:<id>» o «escenario:<nombre>») al MJCF de la simulación. */
export async function construirEscena(def: string | EscenarioV2, l: Lector = lector()): Promise<EscenaConstruida> {
  let e: EscenarioV2;
  if (typeof def === 'string') {
    if (def.startsWith('escenario:')) e = aV2(JSON.parse(new TextDecoder().decode(await l(`escenarios/${def.slice(10)}.json`))));
    else if (def.startsWith('modelo:')) e = { version: 2, nombre: def, categoria: 'terrestre', mundo: { tipo: 'terrestre' }, modelos: [{ id: def.slice(7) }] };
    else {
      if (!SCENES[def]) throw new Error(`escena desconocida: ${def}`);
      return { xml: SCENES[def](), montajes: [], base: def, keyframe: false, conModelos: false };
    }
  } else e = aV2(def);
  const errores = validarEscenario(e);
  if (errores.length) throw new Error(`escenario «${e.nombre}» no válido:\n  ${errores.join('\n  ')}`);
  const modelos = e.modelos ?? [];
  const extra = await sensoresExtra(e.sensores ?? [], l);
  const m = e.mundo;
  if (m.tipo === 'predefinido') {
    // la escena del código tal cual (misma huella) y, si hay, los modelos y sensores encima
    let xml = SCENES[m.escena]();
    if (m.objetos?.length) xml = xml.replace(/<\/worldbody>/, `    ${primitivas(m.objetos)}\n  </worldbody>`);
    if (!modelos.length && !extra.montajes.length) return { xml, montajes: [], base: m.escena, keyframe: false, conModelos: false, inicial: e.inicial, zonas: e.zonas, imperfecciones: e.imperfecciones };
    const c = modelos.length ? await escenaConModelos(modelos, '', '', l) : null;
    const assets = c ? /<asset>([\s\S]*?)<\/asset>/.exec(c.xml)![1] : '';
    const frames = c ? /<worldbody>([\s\S]*?)<\/worldbody>/.exec(c.xml)![1] : '';
    const montajes = [...(c?.montajes ?? []), ...extra.montajes];
    const sensores = sensoresMjcf(montajes);
    xml = xml.replace(/<\/worldbody>/, `${frames}\n    ${extra.cuerpos}\n  </worldbody>`);
    xml = /<asset>/.test(xml) ? xml.replace(/<asset>/, `<asset>${assets}`) : xml.replace(/<worldbody>/, `<asset>${assets}</asset>\n  <worldbody>`);
    if (sensores) xml = /<sensor>/.test(xml) ? xml.replace(/<sensor>/, `<sensor>${sensores}`) : xml.replace(/<\/mujoco>\s*$/, `<sensor>${sensores}</sensor>\n</mujoco>`);
    const alias = Object.assign({}, ...(c?.modelos ?? []).map((x) => x.ficha.alias ?? {}));
    const posturas = Object.assign({}, ...(c?.modelos ?? []).map((x) => x.ficha.postura ?? {}));
    const contactos = c ? unirContactos(c.modelos, modelos) : undefined;
    const posturasColocadas = posturasDe(modelos);
    const raices = modelos.map((x) => (x.prefijo ?? '') + (c?.modelos.find((y) => y.ficha.id === x.id)?.raiz ?? ''));
    return { xml, archivos: c?.archivos, montajes, base: m.escena, keyframe: modelos.length > 0, conModelos: modelos.length > 0, inicial: e.inicial, alias, zonas: e.zonas, posturas, imperfecciones: e.imperfecciones, contactos, raices, posturasColocadas, tarea: e.tarea };
  }
  const espacio = m.tipo === 'espacio';
  const g = espacio ? 0 : (m.gravedad ?? 9.81);
  const sol = espacio ? (m.sol ?? [1, 0.3, -0.4]) : [0, 0, -1];
  const tam = !espacio ? (m.suelo?.tamano ?? [10, 10]) : null;
  const mundo = [
    `<light pos="0 0 4" dir="${sol.map(f6).join(' ')}" directional="true"/>`,
    tam ? `<geom name="suelo" type="plane" size="${tam[0] / 2} ${tam[1] / 2} 0.1" rgba="${((m.tipo === 'terrestre' && m.suelo?.color) || [0.2, 0.22, 0.26, 1]).join(' ')}"/>` : '',
    primitivas(m.objetos),
    extra.cuerpos,
  ]
    .filter(Boolean)
    .join('\n    ');
  const opciones = `<option timestep="${m.paso ?? 0.002}" integrator="${m.integrador ?? 'implicitfast'}" gravity="0 0 ${-g}"/>`;
  const c = await escenaConModelos(modelos, mundo, opciones, l);
  const montajes = [...c.montajes, ...extra.montajes];
  // sensores de los modelos (ya en c.xml) y los extra
  let xml = c.xml;
  const sx = sensoresMjcf(extra.montajes);
  if (sx) xml = /<sensor>/.test(xml) ? xml.replace(/<sensor>/, `<sensor>${sx}`) : xml.replace(/<\/mujoco>\s*$/, `<sensor>${sx}</sensor>\n</mujoco>`);
  const alias = Object.assign({}, ...c.modelos.map((x) => x.ficha.alias ?? {}));
  const posturas = Object.assign({}, ...c.modelos.map((x) => x.ficha.postura ?? {}));
  const contactos = unirContactos(c.modelos, modelos);
  const movil = c.modelos.find((x) => x.ficha.movil?.diferencial);
  const diferencial = movil ? { ...movil.ficha.movil!.diferencial!, base: movil.ficha.ros?.marcoBase ?? movil.raiz } : undefined;
  const raices = modelos.map((x) => (x.prefijo ?? '') + (c.modelos.find((y) => y.ficha.id === x.id)?.raiz ?? ''));
  const conPolitica = c.modelos.find((x) => x.ficha.politica);
  const politica = conPolitica ? `modelos/${conPolitica.ficha.id}/${conPolitica.ficha.politica}` : undefined;
  return { xml, archivos: c.archivos, montajes, base: null, keyframe: modelos.length > 0, conModelos: modelos.length > 0, inicial: e.inicial, alias, zonas: e.zonas, posturas, diferencial, imperfecciones: e.imperfecciones, contactos, raices, politica, posturasColocadas: posturasDe(modelos), tarea: e.tarea };
}

/** Posturas iniciales dadas en el escenario (Colocacion.postura), con el prefijo de cada ejemplar. */
function posturasDe(modelos: Colocacion[]): Record<string, number> {
  const out: Record<string, number> = {};
  for (const m of modelos) for (const [j, q] of Object.entries(m.postura ?? {})) out[(m.prefijo ?? '') + j] = q;
  return out;
}

/** Ajustes de contacto de las fichas, por tipo (los patrones son trozos del nombre del cuerpo: valen con prefijo). */
function unirContactos(cargados: { ficha: Ficha }[], _colocados: Colocacion[]): EscenaConstruida['contactos'] {
  const out: NonNullable<EscenaConstruida['contactos']> = {};
  for (const m of cargados)
    for (const [tipo, patrones] of Object.entries(m.ficha.contactos ?? {}) as ['agarre' | 'ruedas' | 'patas', string[]][]) (out[tipo] ??= []).push(...patrones);
  return out;
}
