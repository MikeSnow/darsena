// Ajustes de contacto por tipo (hito 17): lo que en Gazebo hay que afinar a mano para que una pinza no tiemble ni
// atraviese la pieza, una rueda no patine o una pata no se hunda. Se aplican al modelo compilado (geom_solref,
// geom_solimp, geom_friction, geom_condim, geom_priority) a los geoms de los cuerpos que diga la ficha del modelo.
//   agarre: rígido (constante de tiempo de 2 pasos, la mínima estable; impedancia 0,95–0,99), fricción de goma
//           (μ = 1) con torsional y de rodadura (condim 6), y prioridad sobre lo que coge (manda su contacto)
//   ruedas: fricción alta en el avance, algo de torsión (condim 4), algo más blando (absorbe el suelo)
//   patas:  rígido y con fricción de rodadura (condim 6), como un pie de goma
import type { Sim } from './sim';

export type TipoContacto = 'agarre' | 'ruedas' | 'patas';

const PERFILES: Record<TipoContacto, (dt: number) => { solref: number[]; solimp: number[]; friccion?: number[]; condim: number; prioridad: number }> = {
  // con prioridad manda la fricción de la pinza (no el máximo de las dos): la de una almohadilla de goma, μ = 1
  agarre: (dt) => ({ solref: [2 * dt, 1], solimp: [0.95, 0.99, 0.0005, 0.5, 2], friccion: [1.0, 0.01, 0.0002], condim: 6, prioridad: 2 }),
  ruedas: (dt) => ({ solref: [4 * dt, 1], solimp: [0.9, 0.95, 0.001, 0.5, 2], friccion: [1.2, 0.02, 0.001], condim: 4, prioridad: 1 }),
  patas: (dt) => ({ solref: [2 * dt, 1], solimp: [0.95, 0.99, 0.001, 0.5, 2], friccion: [1.0, 0.02, 0.01], condim: 6, prioridad: 1 }),
};

/** Aplica los perfiles a los geoms de los cuerpos cuyo nombre contiene alguno de los textos de cada tipo. Devuelve cuántos geoms. */
export function ajustarContactos(sim: Sim, contactos: Partial<Record<TipoContacto, string[]>>): number {
  const m = sim.model as unknown as {
    ngeom: number;
    geom_bodyid: Int32Array;
    geom_solref: Float64Array;
    geom_solimp: Float64Array;
    geom_friction: Float64Array;
    geom_condim: Int32Array;
    geom_priority: Int32Array;
  };
  const nombres = new Map<number, string>();
  for (const [n, i] of sim.bodies) nombres.set(i, n);
  let n = 0;
  for (const [tipo, patrones] of Object.entries(contactos) as [TipoContacto, string[]][]) {
    const p = PERFILES[tipo](sim.dt);
    for (let g = 0; g < m.ngeom; g++) {
      const cuerpo = nombres.get(m.geom_bodyid[g]) ?? '';
      if (!patrones.some((x) => cuerpo.includes(x))) continue;
      m.geom_solref.set(p.solref, 2 * g);
      m.geom_solimp.set(p.solimp, 5 * g);
      if (p.friccion) m.geom_friction.set(p.friccion, 3 * g);
      m.geom_condim[g] = p.condim;
      m.geom_priority[g] = p.prioridad;
      n++;
    }
  }
  return n;
}
