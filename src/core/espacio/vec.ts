// Álgebra mínima de vectores 3D, matrices 3×3 (fila mayor) y cuaterniones (w, x, y, z) para la parte espacial.
// Sin dependencias y sin asignar más de lo necesario: se usa dentro del bucle de física.

export type V3 = [number, number, number];
/** Matriz 3×3 por filas: [m00, m01, m02, m10, …]. */
export type M3 = [number, number, number, number, number, number, number, number, number];
/** Cuaternión (w, x, y, z), unitario para rotaciones. */
export type Q = [number, number, number, number];

export const sum = (a: ArrayLike<number>, b: ArrayLike<number>): V3 => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
export const res = (a: ArrayLike<number>, b: ArrayLike<number>): V3 => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
export const esc = (a: ArrayLike<number>, k: number): V3 => [a[0] * k, a[1] * k, a[2] * k];
export const dot = (a: ArrayLike<number>, b: ArrayLike<number>) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
export const cross = (a: ArrayLike<number>, b: ArrayLike<number>): V3 => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
export const norma = (a: ArrayLike<number>) => Math.sqrt(dot(a, a));
export const unit = (a: ArrayLike<number>): V3 => esc(a, 1 / norma(a));

/** m·v */
export const mv = (m: ArrayLike<number>, v: ArrayLike<number>): V3 => [
  m[0] * v[0] + m[1] * v[1] + m[2] * v[2],
  m[3] * v[0] + m[4] * v[1] + m[5] * v[2],
  m[6] * v[0] + m[7] * v[1] + m[8] * v[2],
];
/** mᵀ·v */
export const mtv = (m: ArrayLike<number>, v: ArrayLike<number>): V3 => [
  m[0] * v[0] + m[3] * v[1] + m[6] * v[2],
  m[1] * v[0] + m[4] * v[1] + m[7] * v[2],
  m[2] * v[0] + m[5] * v[1] + m[8] * v[2],
];
/** a·b */
export function mm(a: ArrayLike<number>, b: ArrayLike<number>): M3 {
  const r = new Array(9).fill(0) as M3;
  for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) r[3 * i + j] = a[3 * i] * b[j] + a[3 * i + 1] * b[3 + j] + a[3 * i + 2] * b[6 + j];
  return r;
}
export const traspuesta = (m: ArrayLike<number>): M3 => [m[0], m[3], m[6], m[1], m[4], m[7], m[2], m[5], m[8]];

/** Producto de Hamilton a⊗b. */
export const qmul = (a: ArrayLike<number>, b: ArrayLike<number>): Q => [
  a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
  a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
  a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
  a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0],
];
export const qconj = (q: ArrayLike<number>): Q => [q[0], -q[1], -q[2], -q[3]];
export function qnorm(q: ArrayLike<number>): Q {
  const n = Math.hypot(q[0], q[1], q[2], q[3]);
  // signo canónico (w ≥ 0): q y −q son la misma rotación
  const s = q[0] < 0 ? -1 / n : 1 / n;
  return [q[0] * s, q[1] * s, q[2] * s, q[3] * s];
}
/** Rota v con q (del marco del cuerpo al de referencia si q es la actitud del cuerpo). */
export function qrot(q: ArrayLike<number>, v: ArrayLike<number>): V3 {
  const r = qmul(qmul(q, [0, v[0], v[1], v[2]]), qconj(q));
  return [r[1], r[2], r[3]];
}
/** Cuaternión de un giro de `ang` rad alrededor del eje unitario `eje`. */
export function qeje(eje: ArrayLike<number>, ang: number): Q {
  const s = Math.sin(ang / 2);
  return [Math.cos(ang / 2), eje[0] * s, eje[1] * s, eje[2] * s];
}
/** Matriz de rotación (fila mayor) del cuaternión. */
export function qmat(q: ArrayLike<number>): M3 {
  const [w, x, y, z] = [q[0], q[1], q[2], q[3]];
  return [
    1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y),
    2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x),
    2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y),
  ];
}
/** Cuaternión de una matriz de rotación (método de Shepperd). */
export function matq(m: ArrayLike<number>): Q {
  const t = m[0] + m[4] + m[8];
  let q: Q;
  if (t > 0) {
    const s = 2 * Math.sqrt(1 + t);
    q = [0.25 * s, (m[7] - m[5]) / s, (m[2] - m[6]) / s, (m[3] - m[1]) / s];
  } else if (m[0] > m[4] && m[0] > m[8]) {
    const s = 2 * Math.sqrt(1 + m[0] - m[4] - m[8]);
    q = [(m[7] - m[5]) / s, 0.25 * s, (m[1] + m[3]) / s, (m[2] + m[6]) / s];
  } else if (m[4] > m[8]) {
    const s = 2 * Math.sqrt(1 + m[4] - m[0] - m[8]);
    q = [(m[2] - m[6]) / s, (m[1] + m[3]) / s, 0.25 * s, (m[5] + m[7]) / s];
  } else {
    const s = 2 * Math.sqrt(1 + m[8] - m[0] - m[4]);
    q = [(m[3] - m[1]) / s, (m[2] + m[6]) / s, (m[5] + m[7]) / s, 0.25 * s];
  }
  return qnorm(q);
}
/** Ángulo de la rotación que lleva de a a b [rad]. */
export function qangulo(a: ArrayLike<number>, b: ArrayLike<number>): number {
  const d = Math.abs(a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3]);
  return 2 * Math.acos(Math.min(1, d));
}
