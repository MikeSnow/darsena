// Elementos del escenario (hito 17, editor de la página): qué modelo, sensor u objeto es cada geom de la simulación.
import type { SimRunner } from '../core/runner';
import type { EscenarioV2 } from './escenario';

export /**
 * Elemento del escenario de cada geom, para seleccionar pinchando en la vista (el editor): «m3» (modelo 3), «s0»
 * (sensor 0) u «o2» (objeto 2), o null (el suelo, lo de la escena predefinida). Se sube por el árbol de cuerpos hasta
 * el hijo del mundo y se busca por su nombre: la raíz de un modelo, el soporte de un sensor o el cuerpo de un objeto
 * con masa; los objetos fijos son geoms del mundo con su nombre.
 */
function elementosDeGeoms(r: SimRunner, e: EscenarioV2): (string | null)[] {
  const m = r.sim.model as unknown as { ngeom: number; nbody: number; geom_bodyid: Int32Array; body_parentid: Int32Array; name_geomadr: Int32Array; names: Uint8Array };
  const nombreCuerpo: string[] = new Array(m.nbody).fill('');
  for (const [n, i] of r.sim.bodies) nombreCuerpo[i] = n;
  const clave = new Map<string, string>();
  (r.construida.raices ?? []).forEach((n, i) => n && clave.set(n, `m${i}`));
  r.construida.montajes.filter((x) => x.site.startsWith('sensor_') || x.site === 'rgbd').forEach((x, i) => clave.set(`soporte_${x.site}`, `s${i}`));
  const objetos = e.mundo.tipo !== 'predefinido' ? (e.mundo.objetos ?? []) : [];
  objetos.forEach((o, i) => clave.set(`${o.nombre ?? `objeto_${i}`}_cuerpo`, `o${i}`));
  const porNombreGeom = new Map(objetos.map((o, i) => [o.nombre ?? `objeto_${i}`, `o${i}`]));
  const prefijos = (e.modelos ?? []).map((x, i) => [x.prefijo, `m${i}`] as const).filter(([p]) => !!p) as [string, string][];
  const out: (string | null)[] = [];
  for (let g = 0; g < m.ngeom; g++) {
    let b = m.geom_bodyid[g];
    if (b === 0) {
      out.push(porNombreGeom.get(r.sim.nombreGeom(g)) ?? null);
      continue;
    }
    while (m.body_parentid[b] !== 0) b = m.body_parentid[b];
    const n = nombreCuerpo[b];
    out.push(clave.get(n) ?? prefijos.find(([p]) => n.startsWith(p))?.[1] ?? null);
  }
  return out;
}

