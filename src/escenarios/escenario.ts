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
import { escenaConModelos, lector, rpyAQuat, type Colocacion, type Lector } from '../modelos/biblioteca';
import { leerSensor } from '../sensores/catalogo';
import { sensoresMjcf, type Montaje } from '../sensores/montaje';
import type { Escenario, Exito } from '../control/escenario';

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
  | { tipo: 'predefinido'; escena: string }
  | { tipo: 'terrestre'; gravedad?: number; suelo?: { tamano?: [number, number]; color?: [number, number, number, number] }; objetos?: Primitiva[]; paso?: number }
  /** Sin gravedad local ni suelo; luz del Sol (dirección en el mundo). */
  | { tipo: 'espacio'; sol?: [number, number, number]; objetos?: Primitiva[]; paso?: number };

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
  semilla?: number;
  aleatorizar?: boolean;
  controlador?: 'acople' | 'ninguno';
  mandos?: Escenario['mandos'];
  fallos?: string[];
  duracion?: number;
  /** Sin criterio: basta con que corra sin errores ni valores no finitos. */
  exito?: Exito;
}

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
  } else if (m.tipo === 'terrestre' || m.tipo === 'espacio') {
    if (m.gravedad !== undefined && !esNum(m.gravedad)) err.push('mundo.gravedad: un número (m/s²)');
    if (m.paso !== undefined && !(esNum(m.paso) && (m.paso as number) > 0 && (m.paso as number) <= 0.01)) err.push('mundo.paso: entre 0 y 0,01 s');
    ((m.objetos as unknown[]) ?? []).forEach((p, i) => {
      const q = p as Record<string, unknown>;
      if (!['box', 'sphere', 'cylinder', 'capsule'].includes(q.tipo as string)) err.push(`mundo.objetos[${i}].tipo: box, sphere, cylinder o capsule`);
      if (!Array.isArray(q.tamano) || !q.tamano.every(esNum) || !q.tamano.every((v: number) => v > 0)) err.push(`mundo.objetos[${i}].tamano: números positivos`);
      if (!esVec(q.pos, 3)) err.push(`mundo.objetos[${i}].pos: tres números [x, y, z]`);
    });
  } else err.push(`mundo.tipo: «${String(m.tipo)}» no vale (terrestre, espacio o predefinido)`);
  ((o.modelos as unknown[]) ?? []).forEach((p, i) => {
    const q = p as Record<string, unknown>;
    if (typeof q.id !== 'string') err.push(`modelos[${i}].id: falta`);
    else if (opciones.modelos && !opciones.modelos.includes(q.id)) err.push(`modelos[${i}].id: «${q.id}» no está en la biblioteca`);
    if (q.pos !== undefined && !esVec(q.pos, 3)) err.push(`modelos[${i}].pos: tres números [x, y, z]`);
    if (q.rpy !== undefined && !esVec(q.rpy, 3)) err.push(`modelos[${i}].rpy: tres ángulos [rad]`);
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
  if (o.controlador !== undefined && !['acople', 'ninguno'].includes(o.controlador as string)) err.push('controlador: acople o ninguno');
  if (o.exito !== undefined) {
    const e = o.exito as Record<string, unknown>;
    if (!('acoplado' in e || 'posicion' in e || 'huella' in e || 'quieto' in e)) err.push('exito: acoplado, posicion, huella o quieto');
  }
  return err;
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
    if (!modelos.length && !extra.montajes.length) return { xml, montajes: [], base: m.escena, keyframe: false, conModelos: false };
    const c = modelos.length ? await escenaConModelos(modelos, '', '', l) : null;
    const assets = c ? /<asset>([\s\S]*?)<\/asset>/.exec(c.xml)![1] : '';
    const frames = c ? /<worldbody>([\s\S]*?)<\/worldbody>/.exec(c.xml)![1] : '';
    const montajes = [...(c?.montajes ?? []), ...extra.montajes];
    const sensores = sensoresMjcf(montajes);
    xml = xml.replace(/<\/worldbody>/, `${frames}\n    ${extra.cuerpos}\n  </worldbody>`);
    xml = /<asset>/.test(xml) ? xml.replace(/<asset>/, `<asset>${assets}`) : xml.replace(/<worldbody>/, `<asset>${assets}</asset>\n  <worldbody>`);
    if (sensores) xml = /<sensor>/.test(xml) ? xml.replace(/<sensor>/, `<sensor>${sensores}`) : xml.replace(/<\/mujoco>\s*$/, `<sensor>${sensores}</sensor>\n</mujoco>`);
    return { xml, archivos: c?.archivos, montajes, base: m.escena, keyframe: modelos.length > 0, conModelos: modelos.length > 0 };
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
  const opciones = `<option timestep="${m.paso ?? 0.002}" integrator="implicitfast" gravity="0 0 ${-g}"/>`;
  const c = await escenaConModelos(modelos, mundo, opciones, l);
  const montajes = [...c.montajes, ...extra.montajes];
  // sensores de los modelos (ya en c.xml) y los extra
  let xml = c.xml;
  const sx = sensoresMjcf(extra.montajes);
  if (sx) xml = /<sensor>/.test(xml) ? xml.replace(/<sensor>/, `<sensor>${sx}`) : xml.replace(/<\/mujoco>\s*$/, `<sensor>${sx}</sensor>\n</mujoco>`);
  return { xml, archivos: c.archivos, montajes, base: null, keyframe: modelos.length > 0, conModelos: modelos.length > 0 };
}
