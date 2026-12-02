// Generador pseudoaleatorio con semilla: el mismo experimento con la misma semilla da exactamente lo mismo.

/** mulberry32: rápido, 32 bits de estado, reproducible en cualquier plataforma. */
export class Rng {
  private s: number;
  private spare: number | null = null;
  constructor(seed = 1) {
    this.s = seed >>> 0 || 1;
  }
  /** Uniforme en [0, 1). */
  next(): number {
    let t = (this.s = (this.s + 0x6d2b79f5) >>> 0);
    t = Math.imul(t ^ (t >>> 15), t | 1);
    t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  }
  /** Normal estándar (Box-Muller, con el segundo valor guardado). */
  gauss(): number {
    if (this.spare !== null) {
      const v = this.spare;
      this.spare = null;
      return v;
    }
    let u = 0;
    while (u === 0) u = this.next();
    const v = this.next();
    const r = Math.sqrt(-2 * Math.log(u));
    this.spare = r * Math.sin(2 * Math.PI * v);
    return r * Math.cos(2 * Math.PI * v);
  }
  /** Estado completo (para grabar y reanudar exactamente). */
  get state() {
    return { s: this.s, spare: this.spare };
  }
  set state(v: { s: number; spare: number | null }) {
    this.s = v.s;
    this.spare = v.spare;
  }
  /** Generador hijo independiente (cada sensor el suyo: añadir un sensor no cambia el ruido de los demás). */
  fork(tag: string): Rng {
    let h = this.s ^ 0x9e3779b9;
    for (let i = 0; i < tag.length; i++) h = Math.imul(h ^ tag.charCodeAt(i), 0x01000193);
    return new Rng(h >>> 0);
  }
}
