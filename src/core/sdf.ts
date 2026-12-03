// Importación de mundos SDF sencillos (hito 10), el formato de Gazebo: modelos (estáticos o sueltos) con
// eslabones y colisiones de caja, cilindro, esfera, plano o malla, y sus poses. Sale un fragmento MJCF para la
// escena: lo estático, como geoms del mundo; lo suelto, como cuerpos con articulación libre. No se importan
// articulaciones entre eslabones, plugins, sensores ni luces (para robots, mejor URDF: src/core/urdf.ts).
import { XMLParser } from 'fast-xml-parser';
import { Malla, mallaMjcf } from './mallas';
import { rpyToQuat } from './urdf';

type V3 = [number, number, number];
const arr = <T>(x: T | T[] | undefined): T[] => (x === undefined ? [] : Array.isArray(x) ? x : [x]);
const nums = (s: unknown, n: number): number[] => {
  const v = String(s ?? '').trim().split(/\s+/).filter(Boolean).map(Number);
  return Array.from({ length: n }, (_, i) => v[i] ?? 0);
};
const f = (x: number) => +x.toFixed(6);

/** Pose SDF «x y z r p y» → posición y cuaternión (w, x, y, z). */
function pose(p: unknown): { p: V3; q: [number, number, number, number] } {
  const v = nums(typeof p === 'object' && p !== null ? (p as Record<string, unknown>)['#text'] : p, 6);
  return { p: [v[0], v[1], v[2]], q: rpyToQuat([v[3], v[4], v[5]]) };
}

/** Compone dos poses (la de dentro relativa a la de fuera). */
function componer(a: { p: V3; q: number[] }, b: { p: V3; q: number[] }) {
  const [w, x, y, z] = a.q;
  const rot = (v: V3): V3 => {
    const t = [2 * (y * v[2] - z * v[1]), 2 * (z * v[0] - x * v[2]), 2 * (x * v[1] - y * v[0])];
    return [v[0] + w * t[0] + (y * t[2] - z * t[1]), v[1] + w * t[1] + (z * t[0] - x * t[2]), v[2] + w * t[2] + (x * t[1] - y * t[0])];
  };
  const r = rot(b.p);
  const [w2, x2, y2, z2] = b.q;
  return {
    p: [a.p[0] + r[0], a.p[1] + r[1], a.p[2] + r[2]] as V3,
    q: [w * w2 - x * x2 - y * y2 - z * z2, w * x2 + x * w2 + y * z2 - z * y2, w * y2 - x * z2 + y * w2 + z * x2, w * z2 + x * y2 - y * x2 + z * w2],
  };
}

export interface MundoSdf {
  /** Geoms y cuerpos para dentro de <worldbody>. */
  worldbody: string;
  /** Mallas para dentro de <asset> ('' si no hay). */
  assets: string;
  /** Nombres de los modelos importados (para comprobar). */
  modelos: string[];
}

/**
 * Convierte un mundo SDF (o un solo <model>). `mallas`: por URI tal como aparece (model://…, file://…) o por nombre
 * de fichero, ya leídas con mallas.ts.
 */
export function sdfAMjcf(sdf: string, mallas: Record<string, Malla> = {}): MundoSdf {
  const doc = new XMLParser({ ignoreAttributes: false, attributeNamePrefix: '' }).parse(sdf);
  const raiz = doc.sdf ?? doc;
  const mundo = raiz.world ?? raiz;
  const modelos = arr<Record<string, any>>(mundo.model);
  const assets: string[] = [];
  const partes: string[] = [];
  const nombresModelo: string[] = [];
  const color = (c: Record<string, any>) => {
    const d = c.material?.diffuse ?? c.material?.ambient;
    return d ? nums(d, 4).map((x, i) => (i === 3 && !x ? 1 : x)).join(' ') : '0.7 0.7 0.72 1';
  };
  const geom = (nombre: string, col: Record<string, any>, vis: Record<string, any> | undefined, rel: { p: V3; q: number[] }) => {
    const g = col.geometry ?? {};
    const pq = `pos="${rel.p.map(f).join(' ')}" quat="${rel.q.map(f).join(' ')}" rgba="${vis ? color(vis) : '0.7 0.7 0.72 1'}"`;
    if (g.box) return `<geom name="${nombre}" type="box" size="${nums(g.box.size, 3).map((s) => f(s / 2)).join(' ')}" ${pq}/>`;
    if (g.cylinder) return `<geom name="${nombre}" type="cylinder" size="${f(Number(g.cylinder.radius))} ${f(Number(g.cylinder.length) / 2)}" ${pq}/>`;
    if (g.sphere) return `<geom name="${nombre}" type="sphere" size="${f(Number(g.sphere.radius))}" ${pq}/>`;
    if (g.plane) {
      const s = nums(g.plane.size, 2);
      return `<geom name="${nombre}" type="plane" size="${f((s[0] || 100) / 2)} ${f((s[1] || 100) / 2)} 0.1" ${pq}/>`;
    }
    if (g.mesh) {
      const uri = String(g.mesh.uri ?? '');
      const m = mallas[uri] ?? mallas[uri.split(/[\\/]/).pop()!];
      if (!m) throw new Error(`falta la malla ${uri}`);
      const id = `malla_sdf_${assets.length}`;
      assets.push(mallaMjcf(id, m, g.mesh.scale ? (nums(g.mesh.scale, 3) as V3) : [1, 1, 1]));
      return `<geom name="${nombre}" type="mesh" mesh="${id}" ${pq}/>`;
    }
    return '';
  };
  for (const mod of modelos) {
    const nm = String(mod.name);
    nombresModelo.push(nm);
    const pm = pose(mod.pose);
    const estatico = String(mod.static ?? 'false').trim() === 'true' || String(mod.static).trim() === '1';
    for (const link of arr<Record<string, any>>(mod.link)) {
      const nl = `${nm}_${link.name}`;
      const pl = componer(pm, pose(link.pose));
      const visuales = arr<Record<string, any>>(link.visual);
      const geoms = arr<Record<string, any>>(link.collision)
        .map((c, i) => geom(`${nl}_${c.name ?? i}`, c, visuales[i] ?? visuales[0], estatico ? componer(pl, pose(c.pose)) : pose(c.pose)))
        .join('');
      if (estatico) partes.push(geoms);
      else {
        const masa = Number(link.inertial?.mass ?? 1);
        partes.push(`<body name="${nl}" pos="${pl.p.map(f).join(' ')}" quat="${pl.q.map(f).join(' ')}"><freejoint/><inertial pos="0 0 0" mass="${f(masa)}" diaginertia="${[0, 1, 2].map(() => f(masa * 0.01)).join(' ')}"/>${geoms}</body>`);
      }
    }
  }
  return { worldbody: partes.join('\n    '), assets: assets.join('\n    '), modelos: nombresModelo };
}

/** Escena MJCF completa con un mundo SDF (y suelo si el mundo no trae). */
export function escenaSdf(sdf: string, mallas: Record<string, Malla> = {}, dt = 0.002): string {
  const m = sdfAMjcf(sdf, mallas);
  const suelo = /type="plane"/.test(m.worldbody) ? '' : '<geom name="suelo" type="plane" size="10 10 0.1" rgba="0.2 0.22 0.26 1"/>';
  return `<mujoco model="sdf">
  <option timestep="${dt}" integrator="implicitfast"/>
  ${m.assets ? `<asset>\n    ${m.assets}\n  </asset>` : ''}
  <worldbody>
    <light pos="0 0 4" dir="0 0 -1"/>
    ${suelo}
    ${m.worldbody}
  </worldbody>
</mujoco>`;
}
