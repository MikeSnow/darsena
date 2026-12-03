// Entorno espacial (hito 7): rotación de la Tierra y campo magnético. El Sol y la sombra están en orbita.ts.
import { EPOCA_JD, RE } from './orbita';
import { dot, esc, norma, res, V3 } from './vec';

/** Hora sidérea media de Greenwich [rad] en el instante t de la simulación (IAU 1982, sin nutación). */
export function gmst(t: number): number {
  const d = EPOCA_JD + t / 86400 - 2451545.0;
  const g = (280.46061837 + 360.98564736629 * d) % 360;
  return (g * Math.PI) / 180;
}

/** ECEF → ECI (giro de la Tierra alrededor de z). */
export function ecefAEci(v: ArrayLike<number>, t: number): V3 {
  const th = gmst(t);
  const [c, s] = [Math.cos(th), Math.sin(th)];
  return [c * v[0] - s * v[1], s * v[0] + c * v[1], v[2]];
}

/**
 * Polo norte geomagnético (IGRF-14, época 2025): 80,8° N, 72,8° O. El dipolo terrestre apunta al revés (hacia
 * el sur geográfico): por eso las brújulas señalan al norte.
 */
const POLO_LAT = (80.8 * Math.PI) / 180;
const POLO_LON = (-72.8 * Math.PI) / 180;
/** Campo en el ecuador magnético en la superficie [T] (g₁⁰ de IGRF-14, módulo del dipolo). */
export const B0 = 2.97e-5;

/**
 * Campo magnético terrestre en r (ECI) [T]: dipolo inclinado.
 *   B = B0·(RE/r)³·[3(m̂·r̂)r̂ − m̂],  m̂ = −(dirección del polo norte geomagnético)
 * Es el modelo de orden 1 de IGRF: acierta la forma y la magnitud (±10–20 % en LEO), no las anomalías locales.
 */
export function campoMagnetico(r: ArrayLike<number>, t: number): V3 {
  const polo = ecefAEci([Math.cos(POLO_LAT) * Math.cos(POLO_LON), Math.cos(POLO_LAT) * Math.sin(POLO_LON), Math.sin(POLO_LAT)], t);
  const m = esc(polo, -1);
  const rn = norma(r);
  const ru = esc(r, 1 / rn);
  const k = B0 * (RE / rn) ** 3;
  return esc(res(esc(ru, 3 * dot(m, ru)), m), k);
}
