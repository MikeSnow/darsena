// Software de vuelo de ejemplo del CubeSat (hito 13), el mismo que ejemplos/cubesat/control.py en ROS 2:
//   sesgo del giróscopo: el de encendido de un MEMS (±0,5°/s en el ICM-42688) es mayor que el giro que se quiere
//     dejar (0,1°/s), así que se estima: actitud por TRIAD (Sol medido y campo medido frente a sus referencias a
//     bordo), velocidad angular de la actitud en ventanas de 5 s y sesgo = giróscopo − esa velocidad, filtrado. En
//     eclipse no se actualiza.
//   detumbling solo con magnetopares, ley «B-cross» con el giróscopo corregido: m = k·(ω × B)/|B|². Su par m × B =
//     −k·ω⊥ frena la parte del giro perpendicular al campo; como el campo gira a lo largo de la órbita, todas. A
//     diferencia del B-dot puro (que deja el satélite girando a ~2 veces la velocidad orbital, ~0,13°/s en LEO),
//     lleva el giro a cero en el marco inercial.
//   apuntado al Sol con las ruedas: par = Kp·(ẑ × ŝ) − Kd·ω (ŝ, el Sol medido en el cuerpo; ẑ, la normal de los
//     paneles desplegados).
import { cross, dot, unit, type V3 } from '../core/espacio/vec';
import { DIPOLO_MAX } from '../core/espacio/cubesat';

export interface MedidasCubesat {
  /** Giróscopo [rad/s] y campo magnético [T], en el cuerpo; Sol en el cuerpo (unitario) o null si no se ve. */
  w: ArrayLike<number>;
  b: ArrayLike<number>;
  sol: ArrayLike<number> | null;
  /** Sol grueso (todo el cielo, de las corrientes de las caras), para cuando el fino no lo ve. */
  solGrueso?: ArrayLike<number> | null;
  /** Referencias a bordo en ECI (Sol y campo), para la actitud por TRIAD. */
  ref?: { sol: ArrayLike<number>; campo: ArrayLike<number> };
}

type M3 = number[];
/** Matriz cuerpo → inercial por TRIAD (el Sol, más preciso, de vector principal). */
export function triad(sb: ArrayLike<number>, bb: ArrayLike<number>, si: ArrayLike<number>, bi: ArrayLike<number>): M3 {
  const base = (s: ArrayLike<number>, b: ArrayLike<number>) => {
    const t1 = unit(s);
    const t2 = unit(cross(t1, b));
    return [t1, t2, cross(t1, t2)];
  };
  const [b1, b2, b3] = base(sb, bb);
  const [i1, i2, i3] = base(si, bi);
  const R: M3 = new Array(9).fill(0);
  for (let r = 0; r < 3; r++) for (let c = 0; c < 3; c++) R[3 * r + c] = i1[r] * b1[c] + i2[r] * b2[c] + i3[r] * b3[c];
  return R;
}

/** Velocidad angular media en el cuerpo entre dos actitudes separadas T segundos: log(R0ᵀ·R1)/T. */
export function velocidadEntre(R0: M3, R1: M3, T: number): V3 {
  const M = new Array(9).fill(0);
  for (let r = 0; r < 3; r++) for (let c = 0; c < 3; c++) for (let k = 0; k < 3; k++) M[3 * r + c] += R0[3 * k + r] * R1[3 * k + c];
  const th = Math.acos(Math.max(-1, Math.min(1, (M[0] + M[4] + M[8] - 1) / 2)));
  const v: V3 = [M[7] - M[5], M[2] - M[6], M[3] - M[1]];
  const f = th < 1e-6 ? 0.5 : th / (2 * Math.sin(th));
  return v.map((x) => (x * f) / T) as V3;
}

export class ControlCubesat {
  /** Ganancia del detumbling [N·m·s] (constante de tiempo ≈ I/k: unos 1000 s con I ≈ 0,05 kg·m²). */
  k = 5e-5;
  /** Apuntado: Kp [N·m] y Kd [N·m·s]. */
  kp = 4e-4;
  kd = 6e-3;
  modo: 'detumbling' | 'sol' = 'detumbling';
  /** Pasar solo al apuntado al Sol cuando el giro (corregido) baje de 0,05°/s con el sesgo ya estimado. */
  constructor(readonly apuntarAlSol = false) {}
  /** Sesgo estimado del giróscopo [rad/s] y cuántas estimaciones lleva. */
  sesgo: V3 = [0, 0, 0];
  estimaciones = 0;
  /** Ventana de la estimación (pasos de 1 s): actitudes y giróscopo. */
  private ventana: { R: M3 | null; w: V3 }[] = [];
  readonly N = 5;

  /** Un paso de 1 s. */
  paso(m: MedidasCubesat): { magnetopar: V3; ruedas: V3 } {
    this.estimarSesgo(m);
    const w = [0, 1, 2].map((i) => m.w[i] - this.sesgo[i]) as V3;
    if (this.apuntarAlSol && this.modo === 'detumbling' && this.estimaciones > 100 && Math.hypot(...w) < (0.05 * Math.PI) / 180) this.modo = 'sol';
    if (this.modo === 'detumbling') {
      const b2 = dot(m.b, m.b);
      const c = cross(w, m.b);
      const magnetopar = c.map((x) => Math.max(-DIPOLO_MAX, Math.min(DIPOLO_MAX, (this.k * x) / b2))) as V3;
      return { magnetopar, ruedas: [0, 0, 0] };
    }
    // apuntado al Sol: con el fino si lo ve; si no, con el grueso (todo el cielo); en eclipse, solo amortiguar
    const sol = m.sol ?? m.solGrueso ?? null;
    let e: number[] = sol ? cross([0, 0, 1], sol) : [0, 0, 0];
    // Sol justo detrás (z × s ≈ 0 con s ≈ −z): girar alrededor de x para salir de ahí
    if (sol && sol[2] < -0.9 && Math.hypot(...e) < 0.3) e = [1, 0, 0];
    const par = [0, 1, 2].map((i) => this.kp * e[i] - this.kd * w[i]);
    // el par sobre el cuerpo es el contrario del que se aplica a las ruedas
    return { magnetopar: [0, 0, 0], ruedas: par.map((x) => -Math.max(-0.002, Math.min(0.002, x))) as V3 };
  }

  private estimarSesgo(m: MedidasCubesat) {
    const R = m.sol && m.ref ? triad(m.sol, m.b, m.ref.sol, m.ref.campo) : null;
    this.ventana.push({ R, w: [m.w[0], m.w[1], m.w[2]] });
    if (this.ventana.length > this.N + 1) this.ventana.shift();
    if (this.ventana.length < this.N + 1) return;
    const a = this.ventana[0];
    const b = this.ventana[this.N];
    // toda la ventana al Sol (en eclipse o en la penumbra no hay actitud)
    if (!a.R || !b.R || this.ventana.some((x) => !x.R)) return;
    const wAtt = velocidadEntre(a.R, b.R, this.N);
    // giróscopo medio en la ventana (regla del trapecio en los extremos)
    const wG = [0, 1, 2].map((i) => (this.ventana.slice(1, -1).reduce((s, x) => s + x.w[i], 0) + (a.w[i] + b.w[i]) / 2) / this.N);
    // filtro: rápido al principio, luego media larga (el ruido de la actitud baja como 1/√n)
    this.estimaciones++;
    const alfa = Math.max(1 / this.estimaciones, 0.01);
    for (let i = 0; i < 3; i++) this.sesgo[i] += alfa * (wG[i] - wAtt[i] - this.sesgo[i]);
  }
}
