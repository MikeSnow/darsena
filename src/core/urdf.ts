// URDF → MJCF: el mismo fichero que usan MoveIt y RViz describe el robot en Dársena.
// Soporta eslabones con inercia, articulaciones revolute/continuous/prismatic/fixed con límites y amortiguamiento,
// colisiones primitivas (box, cylinder, sphere), colores de los visuales y articulaciones «mimic».
import { Malla, mallaMjcf } from './mallas';
import { XMLParser } from 'fast-xml-parser';

type V3 = [number, number, number];
const num3 = (s: string | undefined, def: V3 = [0, 0, 0]): V3 => (s ? (s.trim().split(/\s+/).map(Number) as V3) : def);
const f = (x: number) => (Math.abs(x) < 1e-12 ? '0' : Number(x.toPrecision(10)).toString());
const v = (a: number[]) => a.map(f).join(' ');

/** rpy (URDF: ejes fijos X, luego Y, luego Z) → cuaternión w, x, y, z. */
export function rpyToQuat([r, p, y]: V3): [number, number, number, number] {
  const [cr, sr, cp, sp, cy, sy] = [Math.cos(r / 2), Math.sin(r / 2), Math.cos(p / 2), Math.sin(p / 2), Math.cos(y / 2), Math.sin(y / 2)];
  return [cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy];
}

/** Cuaternión w, x, y, z → matriz de rotación 3×3. */
function quatToMat([w, x, y, z]: [number, number, number, number]): number[][] {
  return [
    [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
    [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
    [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
  ];
}

interface UJoint {
  name: string;
  type: string;
  parent: string;
  child: string;
  xyz: V3;
  rpy: V3;
  axis: V3;
  lower?: number;
  upper?: number;
  effort?: number;
  damping: number;
  friction: number;
  mimic?: { joint: string; multiplier: number; offset: number };
}

export interface UrdfRobot {
  name: string;
  root: string;
  links: Map<string, Record<string, unknown>>;
  joints: UJoint[];
  /** Articulaciones que llevan actuador (las móviles que no son mimic), en orden del árbol. */
  actuated: string[];
}

const arr = <T>(x: T | T[] | undefined): T[] => (x === undefined ? [] : Array.isArray(x) ? x : [x]);

export function parseUrdf(xml: string): UrdfRobot {
  const p = new XMLParser({ ignoreAttributes: false, attributeNamePrefix: '' });
  const robot = p.parse(xml).robot;
  if (!robot) throw new Error('no es un URDF (falta <robot>)');
  const links = new Map<string, Record<string, unknown>>();
  for (const l of arr<Record<string, unknown>>(robot.link)) links.set(String(l.name), l);
  const joints: UJoint[] = arr<Record<string, any>>(robot.joint).map((j) => ({
    name: String(j.name),
    type: String(j.type),
    parent: String(j.parent.link),
    child: String(j.child.link),
    xyz: num3(j.origin?.xyz),
    rpy: num3(j.origin?.rpy),
    axis: num3(j.axis?.xyz, [1, 0, 0]),
    lower: j.limit?.lower !== undefined ? Number(j.limit.lower) : undefined,
    upper: j.limit?.upper !== undefined ? Number(j.limit.upper) : undefined,
    effort: j.limit?.effort !== undefined ? Number(j.limit.effort) : undefined,
    damping: Number(j.dynamics?.damping ?? 0),
    friction: Number(j.dynamics?.friction ?? 0),
    mimic: j.mimic ? { joint: String(j.mimic.joint), multiplier: Number(j.mimic.multiplier ?? 1), offset: Number(j.mimic.offset ?? 0) } : undefined,
  }));
  const children = new Set(joints.map((j) => j.child));
  const roots = [...links.keys()].filter((l) => !children.has(l));
  if (roots.length !== 1) throw new Error(`el URDF debe tener una sola raíz (tiene: ${roots.join(', ')})`);
  // orden del árbol (en profundidad) para los actuadores
  const actuated: string[] = [];
  const walk = (link: string) => {
    for (const j of joints.filter((x) => x.parent === link)) {
      if (j.type !== 'fixed' && !j.mimic) actuated.push(j.name);
      walk(j.child);
    }
  };
  walk(roots[0]);
  return { name: String(robot.name), root: roots[0], links, joints, actuated };
}

export interface MjcfOptions {
  /** Posición y orientación (rpy) de la raíz en el mundo. */
  basePos?: V3;
  baseRpy?: V3;
  /** Raíz libre (robot móvil) o fija al mundo (brazo). */
  freeBase?: boolean;
  /** Rigidez y amortiguamiento de los servos de posición (por defecto, a partir del esfuerzo máximo). */
  kp?: number;
  kv?: number;
  /** Rigidez de las articulaciones prismáticas (pinzas). */
  kpPrismatic?: number;
  /** Fricción de los dedos (para agarrar). */
  fingerFriction?: string;
  /** Compensación de gravedad de los eslabones (como el controlador de un brazo real). Por defecto sí. */
  gravComp?: boolean;
  /** Un site en el origen de cada eslabón, con su nombre (para montar sensores del catálogo). */
  sitios?: boolean;
  /** Colisiones del robot consigo mismo (por defecto no: solo con el entorno, como en la mayoría de simuladores). */
  selfCollide?: boolean;
  /**
   * Mallas de las colisiones (<mesh filename="…">), ya leídas: por la ruta tal como aparece en el URDF o por el
   * nombre del fichero (sin carpetas ni package://). STL o GLB (ver mallas.ts).
   */
  mallas?: Record<string, Malla>;
}

/** Fragmentos MJCF (cuerpos, actuadores, igualdades, sensores y mallas) para insertar en una escena. */
export function urdfToMjcf(r: UrdfRobot, o: MjcfOptions = {}) {
  const assets: string[] = [];
  const buscarMalla = (ruta: string) => o.mallas?.[ruta] ?? o.mallas?.[ruta.split(/[\\/]/).pop()!];
  const kp = o.kp ?? 400;
  const kv = o.kv ?? 40;
  const kpP = o.kpPrismatic ?? 2000;
  const geoms = (link: Record<string, any>) => {
    const visualColor = (() => {
      const vis = arr<Record<string, any>>(link.visual)[0];
      const c = vis?.material?.color?.rgba;
      return c ? String(c) : '0.7 0.7 0.75 1';
    })();
    return arr<Record<string, any>>(link.collision)
      .map((c) => {
        const xyz = num3(c.origin?.xyz);
        const q = rpyToQuat(num3(c.origin?.rpy));
        const g = c.geometry ?? {};
        const isFinger = /finger|dedo/i.test(String(link.name));
        const fr = isFinger && o.fingerFriction ? ` friction="${o.fingerFriction}" condim="4"` : '';
        // contype 2 / conaffinity 1: choca con el entorno (contype 1 por defecto) pero no consigo mismo
        const mask = o.selfCollide ? '' : ' contype="2" conaffinity="1"';
        const common = `pos="${v(xyz)}" quat="${v(q)}" rgba="${visualColor}"${fr}${mask}`;
        if (g.box) return `<geom type="box" size="${v(num3(g.box.size).map((s) => s / 2))}" ${common}/>`;
        if (g.cylinder) return `<geom type="cylinder" size="${f(Number(g.cylinder.radius))} ${f(Number(g.cylinder.length) / 2)}" ${common}/>`;
        if (g.sphere) return `<geom type="sphere" size="${f(Number(g.sphere.radius))}" ${common}/>`;
        if (g.mesh) {
          const ruta = String(g.mesh.filename ?? '');
          const malla = buscarMalla(ruta);
          if (!malla) throw new Error(`falta la malla ${ruta} (pásala en opciones.mallas)`);
          const nombre = `malla_${assets.length}`;
          assets.push(mallaMjcf(nombre, malla, g.mesh.scale ? num3(g.mesh.scale) : [1, 1, 1]));
          return `<geom type="mesh" mesh="${nombre}" ${common}/>`;
        }
        return '';
      })
      .join('');
  };
  const inertial = (link: Record<string, any>) => {
    const i = link.inertial;
    if (!i) return '<inertial pos="0 0 0" mass="0.001" diaginertia="1e-6 1e-6 1e-6"/>';
    const I = i.inertia ?? {};
    const n = (k: string) => Number(I[k] ?? 0);
    const T = [
      [n('ixx'), n('ixy'), n('ixz')],
      [n('ixy'), n('iyy'), n('iyz')],
      [n('ixz'), n('iyz'), n('izz')],
    ];
    // MuJoCo no admite quat junto a fullinertia: se gira el tensor al marco del cuerpo (R·I·Rᵀ)
    const R = quatToMat(rpyToQuat(num3(i.origin?.rpy)));
    const RI = R.map((row) => [0, 1, 2].map((c) => row[0] * T[0][c] + row[1] * T[1][c] + row[2] * T[2][c]));
    const B = RI.map((row) => [0, 1, 2].map((c) => row[0] * R[c][0] + row[1] * R[c][1] + row[2] * R[c][2]));
    return `<inertial pos="${v(num3(i.origin?.xyz))}" mass="${f(Number(i.mass?.value ?? 0.001))}" fullinertia="${v([B[0][0], B[1][1], B[2][2], B[0][1], B[0][2], B[1][2]])}"/>`;
  };
  const body = (link: string, j: UJoint | null, indent: string): string => {
    const L = r.links.get(link)!;
    const pos = j ? j.xyz : (o.basePos ?? [0, 0, 0]);
    const quat = rpyToQuat(j ? j.rpy : (o.baseRpy ?? [0, 0, 0]));
    let jointXml = '';
    if (!j) jointXml = o.freeBase ? '<freejoint name="base"/>' : '';
    else if (j.type !== 'fixed') {
      const type = j.type === 'prismatic' ? 'slide' : 'hinge';
      const limited = j.type !== 'continuous' && j.lower !== undefined && j.upper !== undefined;
      jointXml = `<joint name="${j.name}" type="${type}" axis="${v(j.axis)}"${limited ? ` range="${f(j.lower!)} ${f(j.upper!)}"` : ''} damping="${f(Math.max(j.damping, 0.05))}" frictionloss="${f(j.friction)}" armature="0.01"/>`;
    }
    const kids = r.joints.filter((x) => x.parent === link).map((x) => body(x.child, x, indent + '  ')).join('\n');
    const gc = o.gravComp === false ? '' : ' gravcomp="1"';
    const sitio = o.sitios ? `<site name="${link}"/>` : '';
    return `${indent}<body name="${link}" pos="${v(pos)}" quat="${v(quat)}"${gc}>${jointXml}${inertial(L)}${geoms(L)}${sitio}\n${kids}\n${indent}</body>`;
  };
  const actuators = r.actuated
    .map((name) => {
      const j = r.joints.find((x) => x.name === name)!;
      const prism = j.type === 'prismatic';
      const range = j.lower !== undefined && j.upper !== undefined ? ` ctrlrange="${f(j.lower)} ${f(j.upper)}"` : '';
      const force = j.effort ? ` forcerange="${f(-j.effort)} ${f(j.effort)}"` : '';
      return `<position name="${name}" joint="${name}" kp="${prism ? kpP : kp}" kv="${prism ? kpP / 20 : kv}"${range}${force}/>`;
    })
    .join('\n    ');
  const equality = r.joints
    .filter((j) => j.mimic)
    .map((j) => `<joint joint1="${j.name}" joint2="${j.mimic!.joint}" polycoef="${f(j.mimic!.offset)} ${f(j.mimic!.multiplier)} 0 0 0"/>`)
    .join('\n    ');
  const sensors = r.actuated.map((n) => `<jointpos name="pos_${n}" joint="${n}"/><jointvel name="vel_${n}" joint="${n}"/>`).join('');
  const bodies = body(r.root, null, '    ');
  return { bodies, actuators, equality, sensors, assets: assets.join('\n    ') };
}
