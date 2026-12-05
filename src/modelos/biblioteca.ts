// Biblioteca de modelos (hito 12). Cada modelo tiene una ficha (modelos/<id>/modelo.json) con su origen, su
// licencia, su formato y su interfaz ROS; sus ficheros están en el repo si son propios (modelos/<id>/archivos/) o
// en una caché local si son de terceros (modelos/.cache/<id>/, se descargan con `npm run modelo -- descargar`).
//
// Las escenas se componen con <attach> de MuJoCo: cada modelo entra como un <model> con sus ficheros en el sistema
// de ficheros virtual (en una carpeta propia, así no se pisan) y se coloca con un <frame> y un prefijo. Los MJCF
// (p. ej. de MuJoCo Menagerie) entran tal cual; URDF y xacro se convierten antes (urdf.ts), SDF con sdf.ts.
import { parseUrdf, urdfToMjcf } from '../core/urdf';
import { escribirStl, leerMalla, leerObj, Malla } from '../core/mallas';
import { sdfAMjcf } from '../core/sdf';
import { validarUrdf } from './validar';
import { leerSensor } from '../sensores/catalogo';
import { sensoresMjcf, type Montaje } from '../sensores/montaje';

export type Categoria = 'brazo' | 'pinza' | 'movil' | 'cuadrupedo' | 'aereo' | 'espacio' | 'mesa' | 'objeto';

export interface Ficha {
  id: string;
  nombre: string;
  categoria: Categoria;
  descripcion?: string;
  /** De dónde sale: MuJoCo Menagerie (fijado a un commit), un paquete ROS (xacro) o propio (en el repo). */
  origen:
    | { tipo: 'menagerie'; carpeta: string; commit: string }
    /** Un repositorio de GitHub fijado a un commit; `solo`: los ficheros que hacen falta (sin mallas visuales…). */
    | { tipo: 'github'; repo: string; carpeta: string; commit: string; solo?: string[] }
    | { tipo: 'propio' }
    | { tipo: 'url'; base: string };
  /**
   * Robot móvil (URDF): base libre y sin compensación de gravedad. `diferencial`: las ruedas, su radio y la vía;
   * llevan actuadores de velocidad y Dársena las mueve con /cmd_vel y publica su odometría, como el driver real.
   */
  /** Política entrenada de su marcha (hito 17), relativa a modelos/<id>/: los pesos de src/core/politica.ts. */
  politica?: string;
  movil?: { diferencial?: { izquierda: string; derecha: string; radio: number; via: number; velMax: number; parMax: number } };
  licencia: string;
  atribucion: string;
  formato: 'mjcf' | 'urdf' | 'sdf';
  /** Fichero principal, relativo a la carpeta de ficheros del modelo. */
  entrada: string;
  /** Todos los ficheros del modelo (relativos a su carpeta): los rellena la descarga o `modelo añadir`. */
  ficheros: string[];
  /** Cuerpo raíz para <attach> (por defecto, el primero del MJCF). */
  raiz?: string;
  /**
   * El modelo es una escena con varios cuerpos raíz (p. ej. un satélite de servicio y su cliente, unidos por una
   * restricción): entra con <include> de MuJoCo, tal cual y en su sitio (sin pose ni prefijo), en vez de <attach>.
   */
  incluir?: boolean;
  /**
   * Modelo compuesto: una herramienta (p. ej. una pinza) montada en un site de otro modelo (p. ej. un brazo), con
   * <attach> de MuJoCo dentro del cuerpo del site. Sin ficheros propios: los de los dos modelos.
   */
  compuesto?: { base: string; herramienta: string; site: string; prefijo?: string };
  /**
   * Articulaciones con otro nombre en ROS (el del driver real): «robotiq_85_left_knuckle_joint» es, en Dársena, el
   * actuador de la pinza (consigna = posición × escala) y la articulación que se lee para su estado.
   */
  alias?: Record<string, { actuador: string; articulacion: string; escala: number }>;
  /**
   * Correcciones de texto al MJCF de terceros, cada una con su motivo (p. ej. un límite de actuador que no es el
   * del robot real). Se aplican al cargar; el fichero descargado no se toca.
   */
  parches?: { buscar: string; poner: string; motivo: string; /** Sobre el URDF (por defecto) o el MJCF que sale de él. */ en?: 'mjcf' }[];
  /**
   * Ajustes de contacto por tipo (hito 17, src/core/contactos.ts): textos que contienen los nombres de los cuerpos
   * de cada tipo (p. ej. «pad» en las almohadillas de una pinza).
   */
  contactos?: Partial<Record<'agarre' | 'ruedas' | 'patas', string[]>>;
  /** Postura inicial (articulación → posición), si no la da un keyframe del modelo. */
  postura?: Record<string, number>;
  /** Pose de la base sobre el suelo [m, rad] cuando se pone solo en una escena. */
  base?: { pos?: [number, number, number]; rpy?: [number, number, number] };
  /** Interfaz ROS: articulaciones (en el orden del driver real), efector (site), marco base. */
  ros?: { articulaciones?: string[]; efector?: string; marcoBase?: string };
  /** Sensores montados (hito 15): id del catálogo (sensores/<id>.json) y site donde va. */
  sensores?: { tipo: string; site: string; nombre?: string }[];
  /** Avisos del validador al añadirlo. */
  avisos?: string[];
}

/** Lee un fichero de la biblioteca (ruta relativa a la raíz del repo): disco en Node, fetch en el navegador. */
export type Lector = (ruta: string) => Promise<Uint8Array>;

let lectorRegistrado: Lector | null = null;
/** Node registra su lector de disco (lectorNode.ts); en el navegador se usa fetch al servidor local. */
export function registrarLector(l: Lector) {
  lectorRegistrado = l;
}
export function lector(): Lector {
  if (lectorRegistrado) return lectorRegistrado;
  return async (ruta) => {
    // desde la raíz del servidor (en un Worker, «./» sería la carpeta del script)
    const r = await fetch(`${globalThis.location?.origin ?? ''}/${ruta}`);
    if (!r.ok) throw new Error(`no se puede leer ${ruta} (${r.status}): ¿está descargado el modelo? (npm run modelo -- descargar)`);
    return new Uint8Array(await r.arrayBuffer());
  };
}

const texto = (b: Uint8Array) => new TextDecoder().decode(b);

export const carpetaModelo = (f: Pick<Ficha, 'id' | 'origen'>) => (f.origen.tipo === 'propio' ? `modelos/${f.id}/archivos` : `modelos/.cache/${f.id}`);

export async function leerFicha(id: string, l: Lector = lector()): Promise<Ficha> {
  return JSON.parse(texto(await l(`modelos/${id}/modelo.json`))) as Ficha;
}

/** Un modelo listo para adjuntar: su MJCF (ruta en el VFS), sus ficheros y el cuerpo raíz. */
export interface ModeloCargado {
  ficha: Ficha;
  /** Ruta del MJCF en el VFS (dentro de la carpeta del modelo). */
  mjcf: string;
  raiz: string;
  archivos: Map<string, Uint8Array>;
}

const MALLA = /\.(stl|obj|glb)$/i;

export async function cargarModelo(id: string, l: Lector = lector()): Promise<ModeloCargado> {
  const ficha = await leerFicha(id, l);
  if (ficha.compuesto) return cargarCompuesto(ficha, l);
  const dir = carpetaModelo(ficha);
  const archivos = new Map<string, Uint8Array>();
  for (const f of ficha.ficheros) archivos.set(`${id}/${f}`, await l(`${dir}/${f}`));
  if (ficha.formato === 'mjcf') {
    let xml = texto(archivos.get(`${id}/${ficha.entrada}`)!);
    // brazos: compensación de gravedad en todos sus cuerpos, como hacen los controladores reales (UR, Franka…); sin
    // ella un servo de posición se queda unas centésimas por debajo de la consigna. Tiene que ir en el MJCF: MuJoCo
    // decide al compilar si la calcula.
    if (ficha.categoria === 'brazo') xml = xml.replace(/<body\b(?![^>]*gravcomp)/g, '<body gravcomp="1"');
    for (const p of ficha.parches ?? []) {
      if (!xml.includes(p.buscar)) throw new Error(`${id}: el parche «${p.motivo}» no encuentra «${p.buscar}»`);
      xml = xml.split(p.buscar).join(p.poner);
    }
    // OBJ → STL en memoria: MuJoCo duplica los vértices del OBJ por cada coordenada de textura (el UR5e pasa de 64 000
    // a 358 000) y la compilación tarda 6 veces más; los modelos colorean por material, no usan texturas
    if (!/<texture\b/.test(xml))
      for (const f of ficha.ficheros.filter((x) => /\.obj$/i.test(x))) {
        const stl = f.replace(/\.obj$/i, '.stl');
        archivos.set(`${id}/${stl}`, escribirStl(leerObj(archivos.get(`${id}/${f}`)!)));
        archivos.delete(`${id}/${f}`);
        const nombre = f.split('/').pop()!;
        xml = xml.split(`"${nombre}"`).join(`"${nombre.replace(/\.obj$/i, '.stl')}"`);
      }
    archivos.set(`${id}/${ficha.entrada}`, new TextEncoder().encode(xml));
    const raiz = ficha.raiz ?? /<worldbody>[\s\S]*?<body[^>]*name="([^"]+)"/.exec(xml)?.[1];
    if (!raiz) throw new Error(`${id}: no se encuentra el cuerpo raíz (pon «raiz» en la ficha)`);
    return { ficha, mjcf: `${id}/${ficha.entrada}`, raiz, archivos };
  }
  // URDF (ya expandido si venía de xacro) o SDF: a MJCF, con las mallas en línea
  const mallas: Record<string, Malla> = {};
  for (const f of ficha.ficheros) if (MALLA.test(f)) mallas[f] = leerMalla(f, archivos.get(`${id}/${f}`)!);
  let fuente = texto(archivos.get(`${id}/${ficha.entrada}`)!);
  const parchear = (t: string, en?: 'mjcf') => {
    for (const p of (ficha.parches ?? []).filter((x) => x.en === en)) {
      if (!t.includes(p.buscar)) throw new Error(`${id}: el parche «${p.motivo}» no encuentra «${p.buscar}»`);
      t = t.split(p.buscar).join(p.poner);
    }
    return t;
  };
  fuente = parchear(fuente);
  let xml: string;
  let raiz: string;
  if (ficha.formato === 'urdf') {
    const v = validarUrdf(fuente);
    const r = parseUrdf(v.urdf);
    const movil = !!ficha.movil;
    const m = urdfToMjcf(r, { mallas, gravComp: !movil, freeBase: movil, sitios: true });
    let actuadores = m.actuators;
    // ruedas de un diferencial: actuadores de velocidad (como los motores de un robot móvil), no servos de posición
    const d = ficha.movil?.diferencial;
    if (d)
      for (const rueda of [d.izquierda, d.derecha])
        actuadores = actuadores.replace(new RegExp(`<position name="${rueda}"[^>]*/>`), `<velocity name="${rueda}" joint="${rueda}" kv="${d.parMax}" ctrlrange="${-d.velMax} ${d.velMax}" forcerange="${-d.parMax} ${d.parMax}"/>`);
    xml = `<mujoco model="${id}">
  <compiler angle="radian"/>
  ${m.assets ? `<asset>${m.assets}</asset>` : ''}
  <worldbody>
${m.bodies}
  </worldbody>
  <actuator>${actuadores}</actuator>
  ${m.equality ? `<equality>${m.equality}</equality>` : ''}
  ${m.sensors ? `<sensor>${m.sensors}</sensor>` : ''}
</mujoco>`;
    xml = parchear(xml, 'mjcf');
    raiz = r.root;
  } else {
    const m = sdfAMjcf(fuente, mallas);
    xml = `<mujoco model="${id}">${m.assets ? `<asset>${m.assets}</asset>` : ''}<worldbody><body name="${id}">${m.worldbody}</body></worldbody></mujoco>`;
    raiz = id;
  }
  const ruta = `${id}/${id}.mjcf.xml`;
  archivos.set(ruta, new TextEncoder().encode(xml));
  return { ficha, mjcf: ruta, raiz, archivos };
}

/** Herramienta montada en un site de un modelo base (ver Ficha.compuesto). */
async function cargarCompuesto(ficha: Ficha, l: Lector): Promise<ModeloCargado> {
  const c = ficha.compuesto!;
  const base = await cargarModelo(c.base, l);
  const herr = await cargarModelo(c.herramienta, l);
  const id = ficha.id;
  const archivos = new Map<string, Uint8Array>();
  // los ficheros de la base, en la carpeta del compuesto; los de la herramienta, en una subcarpeta junto al MJCF
  // de la base (MuJoCo resuelve el <model file> relativo a él)
  for (const [k, v] of base.archivos) archivos.set(`${id}/${k.slice(c.base.length + 1)}`, v);
  const dirBase = base.mjcf.slice(c.base.length + 1).replace(/[^/]*$/, '');
  for (const [k, v] of herr.archivos) {
    // la herramienta también lleva compensación de gravedad si el compuesto es un brazo (si no, la pinza tira de él)
    const x = k === herr.mjcf && ficha.categoria === 'brazo' ? new TextEncoder().encode(texto(v).replace(/<body\b(?![^>]*gravcomp)/g, '<body gravcomp="1"')) : v;
    archivos.set(`${id}/${dirBase}${k}`, x);
  }
  const ruta = `${id}/${base.mjcf.slice(c.base.length + 1)}`;
  let xml = texto(archivos.get(ruta)!);
  xml = xml.replace(/<asset>/, `<asset>
    <model name="m_herramienta" file="${herr.mjcf}"/>`);
  const site = new RegExp(`<site[^>]*name="${c.site}"[^>]*/>`).exec(xml);
  if (!site) throw new Error(`${id}: ${c.base} no tiene el site «${c.site}»`);
  const atr = (n: string) => new RegExp(`${n}="([^"]+)"`).exec(site[0])?.[1];
  const marco = `<frame${atr('pos') ? ` pos="${atr('pos')}"` : ''}${atr('quat') ? ` quat="${atr('quat')}"` : ''}${atr('euler') ? ` euler="${atr('euler')}"` : ''}><attach model="m_herramienta" body="${herr.raiz}" prefix="${c.prefijo ?? ''}"/></frame>`;
  xml = xml.replace(site[0], `${site[0]}
${marco}`);
  // el keyframe de la base no cuenta las articulaciones de la herramienta: fuera (la postura inicial la pone la
  // ficha del compuesto o el escenario)
  xml = xml.replace(/<keyframe>[\s\S]*?<\/keyframe>/, '');
  archivos.set(ruta, new TextEncoder().encode(xml));
  return { ficha: { ...base.ficha, ...ficha }, mjcf: ruta, raiz: base.raiz, archivos };
}

export interface Colocacion {
  id: string;
  pos?: [number, number, number];
  rpy?: [number, number, number];
  /** Prefijo de los nombres de este ejemplar ('' para el primero si solo hay uno). */
  prefijo?: string;
  /** Postura inicial: articulación (sin el prefijo) → posición [rad o m]; también su consigna. */
  postura?: Record<string, number>;
}

const f6 = (x: number) => +x.toFixed(6);

/**
 * Cuaternión de MuJoCo («w x y z») de unos ángulos roll, pitch, yaw como los de URDF y ROS: giros sobre los ejes
 * fijos x, y, z en ese orden (R = Rz·Ry·Rx). No se usa «euler» de MuJoCo: por defecto es intrínseco (xyz) y un
 * pitch positivo con yaw = π levanta la vista en vez de bajarla.
 */
export function rpyAQuat(rpy: ArrayLike<number> = [0, 0, 0]): string {
  const [r, p, y] = [rpy[0] / 2, rpy[1] / 2, rpy[2] / 2];
  const [cr, sr, cp, sp, cy, sy] = [Math.cos(r), Math.sin(r), Math.cos(p), Math.sin(p), Math.cos(y), Math.sin(y)];
  return [cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy].map(f6).join(' ');
}

/**
 * Escena con modelos de la biblioteca colocados. `mundo` es el MJCF del entorno (suelo, luces, objetos) que va
 * dentro de <worldbody>; `opciones`, el <option> (gravedad, integrador, paso).
 */
export async function escenaConModelos(
  colocados: Colocacion[],
  mundo: string,
  opciones = '<option timestep="0.002" integrator="implicitfast"/>',
  l: Lector = lector(),
): Promise<{ xml: string; archivos: Map<string, Uint8Array>; modelos: ModeloCargado[]; montajes: Montaje[] }> {
  const archivos = new Map<string, Uint8Array>();
  const cargados = new Map<string, ModeloCargado>();
  for (const c of colocados)
    if (!cargados.has(c.id)) {
      const m = await cargarModelo(c.id, l);
      cargados.set(c.id, m);
      for (const [k, v] of m.archivos) archivos.set(k, v);
    }
  const assets = [...cargados.values()].filter((m) => !m.ficha.incluir).map((m) => `<model name="m_${m.ficha.id}" file="${m.mjcf}"/>`).join('\n    ');
  // los que son una escena entera (varios cuerpos raíz): con <include>, tal cual
  const incluidos = [...cargados.values()].filter((m) => m.ficha.incluir).map((m) => `<include file="${m.mjcf}"/>`).join('\n  ');
  const frames = colocados
    .filter((c) => !cargados.get(c.id)!.ficha.incluir)
    .map((c) => {
      const m = cargados.get(c.id)!;
      const pos = c.pos ?? m.ficha.base?.pos ?? [0, 0, 0];
      const rpy = c.rpy ?? m.ficha.base?.rpy ?? [0, 0, 0];
      return `<frame pos="${pos.map(f6).join(' ')}" quat="${rpyAQuat(rpy)}"><attach model="m_${c.id}" body="${m.raiz}" prefix="${c.prefijo ?? ''}"/></frame>`;
    })
    .join('\n    ');
  // sensores del catálogo que llevan los modelos (hito 15), con el prefijo y el espacio de nombres de cada ejemplar
  const montajes: Montaje[] = [];
  for (const c of colocados)
    for (const s of cargados.get(c.id)!.ficha.sensores ?? []) {
      const pre = c.prefijo ?? '';
      montajes.push({ ficha: await leerSensor(s.tipo, l), site: `${pre}${s.site}`, ns: pre ? `/${pre.replace(/[/_]$/, '')}` : '', nombre: `${pre}${s.nombre ?? s.tipo}` });
    }
  const sensores = sensoresMjcf(montajes);
  const xml = `<mujoco model="escena">
  <compiler angle="radian"/>
  ${opciones}
  ${incluidos}
  <asset>
    ${assets}
  </asset>
  <worldbody>
    ${mundo}
    ${frames}
  </worldbody>
  ${sensores ? `<sensor>${sensores}</sensor>` : ''}
</mujoco>`;
  return { xml, archivos, modelos: [...cargados.values()], montajes };
}

/** Suelo e iluminación de una escena terrestre básica (para probar un modelo solo). */
export const MUNDO_TERRESTRE = `<light pos="0 0 4" dir="0 0 -1" directional="true"/>
    <geom name="suelo" type="plane" size="10 10 0.1" rgba="0.2 0.22 0.26 1"/>`;
