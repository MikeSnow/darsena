// Editar la simulación en marcha sin recompilarla (la página): mover un elemento del escenario (modelo, sensor u
// objeto) a otra pose y poner una articulación en un valor. Así arrastrar con el manipulador no espera a que se
// compile el modelo: la simulación se cambia en sitio y la vista lo ve en el siguiente fotograma.
//   - cuerpos raíz con articulación libre: su qpos (y velocidad cero);
//   - cuerpos raíz fijos (o con otras articulaciones): body_pos y body_quat del modelo;
//   - objetos fijos (geoms del mundo): geom_pos y geom_quat.
// Todo relativo a la pose con la que se cargó: la nueva pose del elemento compone su desplazamiento con la de cada
// cuerpo (la pose del elemento es la del escenario: pos y rpy).
import type { Sim } from '../core/sim';
import type { EscenarioV2 } from './escenario';

type Q = [number, number, number, number]; // w x y z
type V = [number, number, number];

const qMul = (a: Q, b: Q): Q => [
  a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
  a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
  a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
  a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0],
];
const qConj = (q: Q): Q => [q[0], -q[1], -q[2], -q[3]];
const qRot = (q: Q, v: V): V => {
  const r = qMul(qMul(q, [0, v[0], v[1], v[2]]), qConj(q));
  return [r[1], r[2], r[3]];
};
const qNorm = (q: Q): Q => {
  const n = Math.hypot(...q) || 1;
  return [q[0] / n, q[1] / n, q[2] / n, q[3] / n];
};

/** Cuaternión (w x y z) de roll, pitch, yaw como en URDF: R = Rz·Ry·Rx (ejes fijos). */
export function rpyQ(rpy: ArrayLike<number> = [0, 0, 0]): Q {
  const h = (a: number) => [Math.cos(a / 2), Math.sin(a / 2)];
  const [cr, sr] = h(rpy[0]);
  const [cp, sp] = h(rpy[1]);
  const [cy, sy] = h(rpy[2]);
  return qMul(qMul([cy, 0, 0, sy], [cp, 0, sp, 0]), [cr, sr, 0, 0]);
}

interface Pieza {
  /** Cuerpo raíz (≥ 1) o geom del mundo (g). */
  cuerpo?: number;
  geom?: number;
  /** Direcciones en qpos y qvel si el cuerpo tiene articulación libre (si no, −1). */
  qadr: number;
  dadr: number;
  p0: V;
  q0: Q;
}

export interface Articulacion {
  nombre: string;
  /** Elemento del escenario («m0»…) al que pertenece, o null. */
  clave: string | null;
  tipo: 'giro' | 'desliza';
  min: number;
  max: number;
  q: number;
}

type ModeloMj = {
  ngeom: number;
  njnt: number;
  geom_bodyid: Int32Array;
  body_parentid: Int32Array;
  body_jntadr: Int32Array;
  body_pos: Float64Array;
  body_quat: Float64Array;
  geom_pos: Float64Array;
  geom_quat: Float64Array;
  jnt_type: Int32Array;
  jnt_qposadr: Int32Array;
  jnt_dofadr: Int32Array;
  jnt_bodyid: Int32Array;
  jnt_range: Float64Array;
  jnt_limited: Uint8Array;
  actuator_biastype: Int32Array;
};

export class Recolocador {
  private readonly piezas = new Map<string, { p0: V; q0: Q; piezas: Pieza[] }>();
  private readonly claveDeCuerpo = new Map<number, string>();

  constructor(
    private readonly sim: Sim,
    elementos: (string | null)[],
    escenario: EscenarioV2,
  ) {
    const m = sim.model as unknown as ModeloMj;
    const vistos = new Set<string>();
    const pose = (c: string): { pos: V; rpy: V } => {
      const i = Number(c.slice(1));
      const x = c[0] === 'm' ? escenario.modelos?.[i] : c[0] === 's' ? escenario.sensores?.[i] : (escenario.mundo as { objetos?: { pos: V; rpy?: V }[] }).objetos?.[i];
      return { pos: (x?.pos ?? [0, 0, 0]) as V, rpy: (x?.rpy ?? [0, 0, 0]) as V };
    };
    for (let g = 0; g < m.ngeom; g++) {
      const c = elementos[g];
      if (!c) continue;
      let e = this.piezas.get(c);
      if (!e) {
        const { pos, rpy } = pose(c);
        this.piezas.set(c, (e = { p0: [...pos] as V, q0: rpyQ(rpy), piezas: [] }));
      }
      let b = m.geom_bodyid[g];
      if (b === 0) {
        e.piezas.push({ geom: g, qadr: -1, dadr: -1, p0: Array.from(m.geom_pos.subarray(3 * g, 3 * g + 3)) as V, q0: Array.from(m.geom_quat.subarray(4 * g, 4 * g + 4)) as Q });
        continue;
      }
      while (m.body_parentid[b] !== 0) b = m.body_parentid[b];
      this.claveDeCuerpo.set(b, c);
      if (vistos.has(`b${b}`)) continue;
      vistos.add(`b${b}`);
      const j = m.body_jntadr[b];
      if (j >= 0 && m.jnt_type[j] === 0) {
        const a = m.jnt_qposadr[j];
        e.piezas.push({ cuerpo: b, qadr: a, dadr: m.jnt_dofadr[j], p0: Array.from(sim.qpos.subarray(a, a + 3)) as V, q0: Array.from(sim.qpos.subarray(a + 3, a + 7)) as Q });
      } else e.piezas.push({ cuerpo: b, qadr: -1, dadr: -1, p0: Array.from(m.body_pos.subarray(3 * b, 3 * b + 3)) as V, q0: Array.from(m.body_quat.subarray(4 * b, 4 * b + 4)) as Q });
    }
  }

  /** Pone el elemento `clave` en la pose (pos, rpy) moviendo sus cuerpos y geoms en la simulación. */
  mover(clave: string, pos: ArrayLike<number>, rpy: ArrayLike<number>): boolean {
    const e = this.piezas.get(clave);
    if (!e) return false;
    const m = this.sim.model as unknown as ModeloMj;
    const q1 = rpyQ(rpy);
    const qd = qMul(q1, qConj(e.q0));
    const r0 = qRot(qd, e.p0);
    const pd: V = [pos[0] - r0[0], pos[1] - r0[1], pos[2] - r0[2]];
    for (const x of e.piezas) {
      const rp = qRot(qd, x.p0);
      const p: V = [rp[0] + pd[0], rp[1] + pd[1], rp[2] + pd[2]];
      const q = qNorm(qMul(qd, x.q0));
      if (x.geom !== undefined) {
        m.geom_pos.set(p, 3 * x.geom);
        m.geom_quat.set(q, 4 * x.geom);
      } else if (x.qadr >= 0) {
        this.sim.qpos.set(p, x.qadr);
        this.sim.qpos.set(q, x.qadr + 3);
        this.sim.qvel.fill(0, x.dadr, x.dadr + 6);
      } else {
        m.body_pos.set(p, 3 * x.cuerpo!);
        m.body_quat.set(q, 4 * x.cuerpo!);
      }
    }
    this.sim.forward();
    return true;
  }

  /** Articulaciones de giro y deslizamiento con nombre, con su elemento, límites y valor actual. */
  articulaciones(): Articulacion[] {
    const m = this.sim.model as unknown as ModeloMj;
    const out: Articulacion[] = [];
    // id de cada articulación por su dirección en qpos (las que no tienen nombre no están en sim.joints)
    const idDe = new Map<number, number>();
    for (let i = 0; i < m.njnt; i++) idDe.set(m.jnt_qposadr[i], i);
    for (const [nombre, j] of this.sim.joints) {
      if (j.type !== 2 && j.type !== 3) continue;
      const id = idDe.get(j.qpos)!;
      let b = m.jnt_bodyid[id];
      while (b && m.body_parentid[b] !== 0) b = m.body_parentid[b];
      const limitada = !!m.jnt_limited[id];
      const giro = j.type === 3;
      out.push({ nombre, clave: this.claveDeCuerpo.get(b) ?? null, tipo: giro ? 'giro' : 'desliza', min: limitada ? m.jnt_range[2 * id] : giro ? -Math.PI : -1, max: limitada ? m.jnt_range[2 * id + 1] : giro ? Math.PI : 1, q: this.sim.qpos[j.qpos] });
    }
    return out;
  }

  /** Pone una articulación en `valor` (quieta) y, si su actuador es un servo de posición, también su consigna. */
  fijarArticulacion(nombre: string, valor: number): boolean {
    const s = this.sim;
    const j = s.joints.get(nombre);
    if (!j) return false;
    s.qpos[j.qpos] = valor;
    s.qvel[j.dof] = 0;
    const a = s.actuadorDe.get(nombre) ?? (s.actuators.has(nombre) ? nombre : null);
    const m = s.model as unknown as ModeloMj;
    // biastype 1 (afín): servo de posición (los de Menagerie); a un motor de par no se le pone la posición de consigna
    if (a && m.actuator_biastype[s.actuators.get(a)!] === 1) s.setCtrl(a, valor);
    s.forward();
    return true;
  }
}
