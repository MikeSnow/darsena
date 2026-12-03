// Movimiento relativo en el marco LVLH (Hill) del objetivo, sin linealizar (hito 7).
//
// Marco LVLH como en el resto de Dársena: x radial hacia fuera, z normal a la órbita (según el momento
// angular), y = z × x (a lo largo de la órbita, en el sentido del movimiento si la órbita es casi circular).
//
// La aceleración relativa exacta del caza en LVLH es
//   a_rel = R·(a_caza − a_obj) − ω̇×p − 2ω×v − ω×(ω×p)
// con R la rotación ECI→LVLH, ω la velocidad angular del marco (expresada en LVLH) y ω̇ su derivada. Con la
// gravedad de dos cuerpos y la órbita circular se reduce a Clohessy-Wiltshire al linealizar; aquí entran además
// J2, el arrastre y la radiación de cada uno (con sus propias masas y áreas: arrastre diferencial).
import { aceleracion, Estado, ModeloFuerzas, pasoRK4, Satelite } from './orbita';
import { cross, dot, esc, M3, mtv, mv, norma, res, sum, unit, V3 } from './vec';

/** Rotación ECI→LVLH (filas = ejes x, y, z del LVLH en ECI). */
export function matrizLvlh(x: Estado): M3 {
  const ex = unit(x.r);
  const ez = unit(cross(x.r, x.v));
  const ey = cross(ez, ex);
  return [...ex, ...ey, ...ez] as M3;
}

/** Velocidad angular del LVLH respecto a ECI, en componentes LVLH. a = aceleración del objetivo. */
export function omegaLvlh(x: Estado, a: ArrayLike<number>): V3 {
  const rn = norma(x.r);
  const h = cross(x.r, x.v);
  const hn = norma(h);
  // ω_z: giro en el plano; ω_x: giro del plano de la órbita por la aceleración fuera de él (J2, sobre todo)
  return [(rn * dot(a, esc(h, 1 / hn))) / hn, 0, hn / (rn * rn)];
}

/** Estado del caza (ECI) → posición y velocidad relativas en el LVLH del objetivo. */
export function aLvlh(obj: Estado, caza: Estado, w: ArrayLike<number>, R = matrizLvlh(obj)): { p: V3; v: V3 } {
  const p = mv(R, res(caza.r, obj.r));
  const v = res(mv(R, res(caza.v, obj.v)), cross(w, p));
  return { p, v };
}

/** Posición y velocidad relativas en LVLH → estado del caza en ECI. */
export function deLvlh(obj: Estado, p: ArrayLike<number>, v: ArrayLike<number>, w: ArrayLike<number>, R = matrizLvlh(obj)): Estado {
  return { r: sum(obj.r, mtv(R, p)), v: sum(obj.v, mtv(R, sum(v, cross(w, p)))) };
}

export interface MarcoLvlh {
  t: number;
  obj: Estado;
  R: M3;
  w: V3;
  wp: V3;
  aObj: V3;
}

/**
 * Órbita del objetivo propagada con paso fijo, con el marco LVLH en cada instante. Es el «mundo» de la escena
 * orbital: MuJoCo integra el caza en LVLH y aquí se calcula la aceleración que hay que aplicarle.
 */
export class OrbitaObjetivo {
  t = 0;
  x: Estado;
  private prev: Estado;
  private next: Estado;
  private marco!: MarcoLvlh;

  constructor(
    x0: Estado,
    readonly h: number,
    readonly fuerzas: ModeloFuerzas,
    readonly obj: Satelite,
  ) {
    this.x = x0;
    // estados vecinos para derivar ω por diferencias centradas (O(h²))
    this.prev = pasoRK4(x0, 0, -h, this.f);
    this.next = pasoRK4(x0, 0, h, this.f);
    this.actualizar();
  }

  private f = (x: Estado, t: number) => aceleracion(x, t, this.fuerzas, this.obj);

  private actualizar() {
    const omega = (x: Estado, t: number) => omegaLvlh(x, this.f(x, t));
    const w = omega(this.x, this.t);
    const wp = esc(res(omega(this.next, this.t + this.h), omega(this.prev, this.t - this.h)), 1 / (2 * this.h));
    this.marco = { t: this.t, obj: this.x, R: matrizLvlh(this.x), w, wp, aObj: this.f(this.x, this.t) };
  }

  /** Avanza el objetivo un paso h. */
  avanzar() {
    this.prev = this.x;
    this.x = this.next;
    this.t += this.h;
    this.next = pasoRK4(this.x, this.t, this.h, this.f);
    this.actualizar();
  }

  get actual(): MarcoLvlh {
    return this.marco;
  }

  /**
   * Aceleración relativa exacta del caza (en LVLH) con posición p y velocidad v relativas. `caza` son sus
   * propiedades (para el arrastre y la radiación).
   */
  aceleracionRelativa(p: ArrayLike<number>, v: ArrayLike<number>, caza: Satelite): V3 {
    const m = this.marco;
    const xc = deLvlh(m.obj, p, v, m.w, m.R);
    const aC = aceleracion(xc, m.t, this.fuerzas, caza);
    const dif = mv(m.R, res(aC, m.aObj));
    const cor = cross(m.w, v);
    const cen = cross(m.w, cross(m.w, p));
    return res(res(res(dif, cross(m.wp, p)), esc(cor, 2)), cen);
  }
}
