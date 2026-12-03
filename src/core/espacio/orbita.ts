// Mecánica orbital (hito 7): fuerzas sobre un satélite en órbita terrestre, integrador RK4 de paso fijo y
// conversiones de Kepler. Marco inercial ECI (≈ J2000), unidades SI. Todo es determinista: el tiempo es el de la
// simulación más una época fija; nada lee el reloj.
//
// Modelo de fuerzas, de más a menos importante en LEO a 400 km (aceleraciones aproximadas):
//   dos cuerpos 8,7 m/s² · J2 ~10⁻² m/s² · arrastre ~10⁻⁶–10⁻⁷ · presión de radiación ~10⁻⁸ (cuerpo de 1 m²/100 kg)
import { cross, dot, esc, norma, res, sum, unit, V3 } from './vec';

export const MU = 3.986004418e14; // m³/s² (WGS-84 / EGM-96)
export const RE = 6378137; // m, radio ecuatorial
export const J2 = 1.08262668e-3;
export const OMEGA_TIERRA = 7.292115e-5; // rad/s
export const UA = 1.495978707e11; // m
export const R_SOL = 6.957e8; // m
export const P_SOL = 4.56e-6; // N/m² a 1 UA (presión de radiación solar)
export const G0 = 9.80665;
/** Época de la simulación: 2026-03-20 12:00 TT (equinoccio, JD 2461120,0). t = 0 es esta fecha. */
export const EPOCA_JD = 2461120.0;

export interface Estado {
  r: V3;
  v: V3;
}

/** Propiedades del satélite para las fuerzas no gravitatorias. */
export interface Satelite {
  masa: number;
  /** Área frontal para el arrastre y área iluminada para la radiación [m²]. */
  area: number;
  cd: number;
  cr: number;
}

export interface ModeloFuerzas {
  j2: boolean;
  arrastre: boolean;
  radiacion: boolean;
  /** Sombra de la Tierra para la radiación: cilíndrica o cónica (con penumbra). */
  sombra: 'cilindrica' | 'conica';
}
export const SOLO_KEPLER: ModeloFuerzas = { j2: false, arrastre: false, radiacion: false, sombra: 'conica' };
export const COMPLETO: ModeloFuerzas = { j2: true, arrastre: true, radiacion: true, sombra: 'conica' };

export function aDosCuerpos(r: ArrayLike<number>): V3 {
  const rn = norma(r);
  return esc(r, -MU / (rn * rn * rn));
}

/** Perturbación del achatamiento terrestre (J2). */
export function aJ2(r: ArrayLike<number>): V3 {
  const rn = norma(r);
  const z2 = (r[2] * r[2]) / (rn * rn);
  const k = (-1.5 * J2 * MU * RE * RE) / rn ** 5;
  return [k * r[0] * (1 - 5 * z2), k * r[1] * (1 - 5 * z2), k * r[2] * (3 - 5 * z2)];
}

// Atmósfera exponencial por tramos (Vallado, «Fundamentals of Astrodynamics», tabla 8-4): base [km], ρ₀ [kg/m³], H [km]
const ATMOSFERA: [number, number, number][] = [
  [0, 1.225, 7.249], [25, 3.899e-2, 6.349], [30, 1.774e-2, 6.682], [40, 3.972e-3, 7.554], [50, 1.057e-3, 8.382],
  [60, 3.206e-4, 7.714], [70, 8.77e-5, 6.549], [80, 1.905e-5, 5.799], [90, 3.396e-6, 5.382], [100, 5.297e-7, 5.877],
  [110, 9.661e-8, 7.263], [120, 2.438e-8, 9.473], [130, 8.484e-9, 12.636], [140, 3.845e-9, 16.149], [150, 2.07e-9, 22.523],
  [180, 5.464e-10, 29.74], [200, 2.789e-10, 37.105], [250, 7.248e-11, 45.546], [300, 2.418e-11, 53.628], [350, 9.518e-12, 53.298],
  [400, 3.725e-12, 58.515], [450, 1.585e-12, 60.828], [500, 6.967e-13, 63.822], [600, 1.454e-13, 71.835], [700, 3.614e-14, 88.667],
  [800, 1.17e-14, 124.64], [900, 5.245e-15, 181.05], [1000, 3.019e-15, 268.0],
];
/** Densidad del aire a una altitud [m] (modelo exponencial por tramos). */
export function densidad(alt: number): number {
  const km = alt / 1000;
  let i = ATMOSFERA.length - 1;
  while (i > 0 && ATMOSFERA[i][0] > km) i--;
  const [h0, rho0, H] = ATMOSFERA[i];
  return rho0 * Math.exp(-(km - h0) / H);
}

/** Arrastre con la atmósfera girando con la Tierra. */
export function aArrastre(r: ArrayLike<number>, v: ArrayLike<number>, s: Satelite): V3 {
  const vrel = res(v, cross([0, 0, OMEGA_TIERRA], r));
  const vr = norma(vrel);
  const rho = densidad(norma(r) - RE);
  return esc(vrel, (-0.5 * rho * s.cd * s.area * vr) / s.masa);
}

/** Posición del Sol en ECI [m] (fórmula de baja precisión del Astronomical Almanac, ~0,01°). */
export function posicionSol(t: number): V3 {
  const T = (EPOCA_JD + t / 86400 - 2451545.0) / 36525;
  const g = Math.PI / 180;
  const lm = 280.46 + 36000.771 * T;
  const M = (357.5291092 + 35999.05034 * T) * g;
  const l = (lm + 1.914666471 * Math.sin(M) + 0.019994643 * Math.sin(2 * M)) * g;
  const r = (1.000140612 - 0.016708617 * Math.cos(M) - 0.000139589 * Math.cos(2 * M)) * UA;
  const e = (23.439291 - 0.0130042 * T) * g;
  return [r * Math.cos(l), r * Math.cos(e) * Math.sin(l), r * Math.sin(e) * Math.sin(l)];
}

/**
 * Fracción del disco solar visible desde r (1 = a pleno sol, 0 = umbra).
 * Cilíndrica: sombra de bordes nítidos. Cónica: umbra y penumbra (Montenbruck y Gill, 3.4.2).
 */
export function iluminacion(r: ArrayLike<number>, rSol: ArrayLike<number>, modelo: 'cilindrica' | 'conica' = 'conica'): number {
  if (modelo === 'cilindrica') {
    const s = unit(rSol);
    const proy = dot(r, s);
    if (proy >= 0) return 1;
    return norma(res(r, esc(s, proy))) < RE ? 0 : 1;
  }
  const d = res(rSol, r);
  const dn = norma(d);
  const rn = norma(r);
  const a = Math.asin(R_SOL / dn); // radio aparente del Sol
  const b = Math.asin(RE / rn); // radio aparente de la Tierra
  const c = Math.acos(Math.max(-1, Math.min(1, -dot(r, d) / (rn * dn)))); // separación entre los dos centros
  if (c >= a + b) return 1;
  if (c < b - a) return 0;
  const x = (c * c + a * a - b * b) / (2 * c);
  const y = Math.sqrt(Math.max(0, a * a - x * x));
  const A = a * a * Math.acos(x / a) + b * b * Math.acos((c - x) / b) - c * y;
  return 1 - A / (Math.PI * a * a);
}

/** Presión de radiación solar (modelo de bala de cañón), con la sombra de la Tierra. */
export function aRadiacion(r: ArrayLike<number>, t: number, s: Satelite, sombra: 'cilindrica' | 'conica'): V3 {
  const rSol = posicionSol(t);
  const nu = iluminacion(r, rSol, sombra);
  if (nu === 0) return [0, 0, 0];
  const d = res(r, rSol); // del Sol al satélite: la luz empuja en ese sentido
  const dn = norma(d);
  return esc(d, (nu * P_SOL * s.cr * s.area * (UA / dn) ** 2) / (s.masa * dn));
}

/** Aceleración total en ECI. `extra` es la de los propulsores (en ECI). */
export function aceleracion(x: Estado, t: number, m: ModeloFuerzas, s: Satelite, extra?: ArrayLike<number>): V3 {
  let a = aDosCuerpos(x.r);
  if (m.j2) a = sum(a, aJ2(x.r));
  if (m.arrastre) a = sum(a, aArrastre(x.r, x.v, s));
  if (m.radiacion) a = sum(a, aRadiacion(x.r, t, s, m.sombra));
  if (extra) a = sum(a, extra);
  return a;
}

/** Un paso de Runge-Kutta 4 del estado orbital. */
export function pasoRK4(x: Estado, t: number, h: number, f: (x: Estado, t: number) => V3): Estado {
  const k1v = f(x, t);
  const k1r = x.v;
  const x2 = { r: sum(x.r, esc(k1r, h / 2)), v: sum(x.v, esc(k1v, h / 2)) };
  const k2v = f(x2, t + h / 2);
  const k2r = x2.v;
  const x3 = { r: sum(x.r, esc(k2r, h / 2)), v: sum(x.v, esc(k2v, h / 2)) };
  const k3v = f(x3, t + h / 2);
  const k3r = x3.v;
  const x4 = { r: sum(x.r, esc(k3r, h)), v: sum(x.v, esc(k3v, h)) };
  const k4v = f(x4, t + h);
  const k4r = x4.v;
  const comb = (a: V3, b: V3, c: V3, d: V3) => esc(sum(sum(a, esc(b, 2)), sum(esc(c, 2), d)), h / 6);
  return { r: sum(x.r, comb(k1r, k2r, k3r, k4r)), v: sum(x.v, comb(k1v, k2v, k3v, k4v)) };
}

// ---------------------------------------------------------------- elementos de Kepler

export interface Elementos {
  /** Semieje mayor [m]. */
  a: number;
  e: number;
  /** Inclinación, ascensión recta del nodo, argumento del perigeo y anomalía verdadera [rad]. */
  i: number;
  raan: number;
  argp: number;
  nu: number;
}

export function elementosAEstado(k: Elementos): Estado {
  const p = k.a * (1 - k.e * k.e);
  const rn = p / (1 + k.e * Math.cos(k.nu));
  const rp: V3 = [rn * Math.cos(k.nu), rn * Math.sin(k.nu), 0];
  const vp: V3 = [-Math.sqrt(MU / p) * Math.sin(k.nu), Math.sqrt(MU / p) * (k.e + Math.cos(k.nu)), 0];
  const [cO, sO, ci, si, cw, sw] = [Math.cos(k.raan), Math.sin(k.raan), Math.cos(k.i), Math.sin(k.i), Math.cos(k.argp), Math.sin(k.argp)];
  // perifocal → ECI: Rz(Ω)·Rx(i)·Rz(ω)
  const R = [cO * cw - sO * sw * ci, -cO * sw - sO * cw * ci, sO * si, sO * cw + cO * sw * ci, -sO * sw + cO * cw * ci, -cO * si, sw * si, cw * si, ci];
  const rot = (u: V3): V3 => [R[0] * u[0] + R[1] * u[1] + R[2] * u[2], R[3] * u[0] + R[4] * u[1] + R[5] * u[2], R[6] * u[0] + R[7] * u[1] + R[8] * u[2]];
  return { r: rot(rp), v: rot(vp) };
}

export function estadoAElementos(x: Estado): Elementos {
  const rn = norma(x.r);
  const h = cross(x.r, x.v);
  const hn = norma(h);
  const nodo: V3 = [-h[1], h[0], 0];
  const nn = norma(nodo);
  const ev = esc(res(esc(x.r, dot(x.v, x.v) - MU / rn), esc(x.v, dot(x.r, x.v))), 1 / MU);
  const e = norma(ev);
  const energia = dot(x.v, x.v) / 2 - MU / rn;
  const a = -MU / (2 * energia);
  const i = Math.acos(h[2] / hn);
  let raan = Math.atan2(nodo[1], nodo[0]);
  if (raan < 0) raan += 2 * Math.PI;
  const ang = (u: V3, w: V3) => Math.acos(Math.max(-1, Math.min(1, dot(u, w) / (norma(u) * norma(w)))));
  let argp = nn > 1e-12 && e > 1e-12 ? ang(nodo, ev) : 0;
  if (ev[2] < 0) argp = 2 * Math.PI - argp;
  let nu = e > 1e-12 ? ang(ev, x.r) : ang(nodo, x.r);
  if (dot(x.r, x.v) < 0) nu = 2 * Math.PI - nu;
  return { a, e, i, raan, argp, nu };
}

/** Propagación kepleriana exacta (dos cuerpos) durante dt: resuelve la ecuación de Kepler. */
export function propagarKepler(k: Elementos, dt: number): Elementos {
  const n = Math.sqrt(MU / k.a ** 3);
  const E0 = 2 * Math.atan(Math.sqrt((1 - k.e) / (1 + k.e)) * Math.tan(k.nu / 2));
  const M = E0 - k.e * Math.sin(E0) + n * dt;
  let E = M;
  for (let it = 0; it < 50; it++) {
    const dE = (E - k.e * Math.sin(E) - M) / (1 - k.e * Math.cos(E));
    E -= dE;
    if (Math.abs(dE) < 1e-15) break;
  }
  const nu = 2 * Math.atan(Math.sqrt((1 + k.e) / (1 - k.e)) * Math.tan(E / 2));
  return { ...k, nu };
}

/** Periodo orbital [s]. */
export const periodo = (a: number) => 2 * Math.PI * Math.sqrt(a ** 3 / MU);

/** Deriva secular del nodo por J2 [rad/s] (fórmula analítica). */
export function derivaNodoJ2(k: Pick<Elementos, 'a' | 'e' | 'i'>): number {
  const n = Math.sqrt(MU / k.a ** 3);
  const p = k.a * (1 - k.e * k.e);
  return -1.5 * n * J2 * (RE / p) ** 2 * Math.cos(k.i);
}
