// Hito 17 (no modelado en el 15): estéreo activo de la D435. Modelo: sombras de la línea base (lo que el imager
// derecho no ve) y textura (la de la superficie más la del proyector, umbral·(alcance/z)²).
import { describe, expect, it } from 'vitest';
import { mascaraEstereo, type Estereo } from '../src/core/profundidad';
import { Rng } from '../src/core/rng';

const [W, H, FX] = [640, 48, 337];
const E: Estereo = { lineaBase: 0.05, proyector: true, alcanceProyector: 4, umbralTextura: 0.04 };

describe('estéreo activo (D435)', () => {
  it('sombra de la línea base: a la izquierda de una caja a 1 m sobre una pared a 3 m, de fx·b·(1/1 − 1/3) píxeles', () => {
    // izquierdo: pared a 3 m, caja a 1 m en las columnas 300–339; derecho: lo mismo visto b a la derecha
    const z = new Float32Array(W * H).fill(3);
    const zDer = new Float32Array(W * H).fill(3);
    const dCerca = (FX * 0.05) / 1;
    for (let v = 0; v < H; v++)
      for (let u = 300; u < 340; u++) {
        z[v * W + u] = 1;
        const ur = Math.round(u - dCerca);
        if (ur >= 0) zDer[v * W + ur] = 1;
      }
    const lum = new Float32Array(W * H).map((_, i) => (i % 2 ? 0.9 : 0.1)); // con textura: solo cuentan las sombras
    mascaraEstereo(z, zDer, lum, W, H, FX, E, new Rng(1));
    const fila = Array.from(z.subarray((H / 2) * W, (H / 2 + 1) * W));
    const sombra = fila.map((x, u) => (x === 0 ? u : -1)).filter((u) => u >= 0 && u < 300 && u > 250);
    const esperada = FX * 0.05 * (1 - 1 / 3);
    console.log(`sombra: columnas ${sombra[0]}–${sombra.at(-1)} (${sombra.length} px; esperada ${esperada.toFixed(1)} px a la izquierda de la caja)`);
    expect(Math.abs(sombra.length - esperada)).toBeLessThanOrEqual(1.5);
    expect(sombra.at(-1)).toBe(299);
    expect(fila.slice(300, 340).every((x) => x === 1)).toBe(true); // la caja se ve
  });

  it('proyector: una pared lisa se mide entera dentro de su alcance; sin él, se pierde; más allá, a medias', () => {
    const lisa = new Float32Array(W * H).fill(0.5);
    const valida = (zPared: number, proyector: boolean) => {
      const z = new Float32Array(W * H).fill(zPared);
      const zDer = new Float32Array(W * H).fill(zPared);
      const perdidos = mascaraEstereo(z, zDer, lisa, W, H, FX, { ...E, proyector }, new Rng(2));
      // sin contar las columnas de la izquierda que el derecho no llega a ver
      const borde = Math.ceil((FX * 0.05) / zPared) * H;
      return 1 - (perdidos - borde) / (W * H - borde);
    };
    const [a2, b2, a6] = [valida(2, true), valida(2, false), valida(6, true)];
    console.log(`pared lisa: a 2 m con proyector ${(a2 * 100).toFixed(1)} % medida, sin él ${(b2 * 100).toFixed(1)} %; a 6 m con proyector ${(a6 * 100).toFixed(1)} % (esperado (4/6)² = ${((4 / 6) ** 2 * 100).toFixed(1)} %)`);
    expect(a2).toBeGreaterThan(0.999);
    expect(b2).toBeLessThan(0.001);
    expect(Math.abs(a6 - (4 / 6) ** 2)).toBeLessThan(0.02);
  });
});
