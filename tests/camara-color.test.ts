// Hito 17 (no modelado en el 15): sensor de color de las cámaras. Modelo de error: ruido de disparo (σ² = e en
// electrones) y de lectura, saturación del pozo, autoexposición, rolling shutter y desenfoque de movimiento.
import { describe, expect, it } from 'vitest';
import { COLOR_POR_DEFECTO, SensorColor, type ModeloColor } from '../src/core/camaraColor';
import { Rng } from '../src/core/rng';

const [W, H] = [160, 120];
const plana = (v: number) => {
  const im = new Uint8Array(4 * W * H);
  for (let i = 0; i < W * H; i++) im.set([v, v, v, 255], 4 * i);
  return im;
};
const fija = (o: Partial<ModeloColor> = {}): ModeloColor => ({ ...COLOR_POR_DEFECTO, objetivo: null, ...o });
const estad = (im: Uint8Array) => {
  let s = 0;
  let s2 = 0;
  const n = W * H;
  for (let i = 0; i < n; i++) {
    s += im[4 * i];
    s2 += im[4 * i] ** 2;
  }
  return { media: s / n, varianza: s2 / n - (s / n) ** 2 };
};

describe('sensor de color', () => {
  it('ruido de disparo: la varianza (en electrones) crece con la señal, σ² = e + σ_r²', () => {
    const c = new SensorColor(fija(), new Rng(1));
    for (const nivel of [40, 100, 200]) {
      const im = plana(nivel);
      c.aplicar(im, W, H, [0, 0, 0], 300, 300, new Rng(nivel));
      const { media, varianza } = estad(im);
      // en electrones: x255/pozo → e; varianza esperada e + σ_r² (más la cuantización, 1/12 de cuenta²)
      const k = c.m.pozo / 255;
      const e = media * k;
      const esperada = (e + c.m.ruidoLectura ** 2) / k ** 2 + 1 / 12;
      console.log(`nivel ${nivel}: media ${media.toFixed(1)}, varianza ${varianza.toFixed(3)} (esperada ${esperada.toFixed(3)})`);
      expect(Math.abs(varianza / esperada - 1)).toBeLessThan(0.1);
      expect(Math.abs(media - nivel)).toBeLessThan(0.5);
    }
  });

  it('autoexposición: una escena oscura sube la exposición (y luego la ganancia) hasta el brillo objetivo', () => {
    const c = new SensorColor({ ...COLOR_POR_DEFECTO }, new Rng(2));
    let media = 0;
    for (let f = 0; f < 30; f++) {
      const im = plana(15); // muy oscura a la exposición de referencia
      c.aplicar(im, W, H, [0, 0, 0], 300, 300, new Rng(f));
      media = estad(im).media / 255;
    }
    console.log(`autoexposición: brillo ${media.toFixed(3)} (objetivo 0,45), exposición ${(c.exposicion * 1000).toFixed(1)} ms, ganancia ${c.ganancia.toFixed(2)}`);
    expect(Math.abs(media - 0.45)).toBeLessThan(0.03);
    expect(c.exposicion).toBeCloseTo(COLOR_POR_DEFECTO.exposicionMax, 6);
    expect(c.ganancia).toBeGreaterThan(1);
  });

  it('rolling shutter: con la cámara girando, una barra vertical sale inclinada −fx·ω·t_línea píxeles por fila', () => {
    const barra = () => {
      const im = plana(20);
      for (let r = 0; r < H; r++) for (let c = 78; c < 82; c++) im.set([230, 230, 230], 4 * (r * W + c));
      return im;
    };
    const centro = (im: Uint8Array, r: number) => {
      let s = 0;
      let n = 0;
      for (let c = 0; c < W; c++) if (im[4 * (r * W + c)] > 128) (s += c), n++;
      return s / n;
    };
    const [fx, wy, tl] = [300, 2, 100e-6]; // 2 rad/s; fila a fila, 300·2·1e-4 = 0,06 px
    const rs = barra();
    new SensorColor(fija({ tiempoLinea: tl, exposicionRef: 1e-5 }), new Rng(3)).aplicar(rs, W, H, [0, wy, 0], fx, fx, new Rng(3));
    const pendiente = (centro(rs, H - 10) - centro(rs, 10)) / (H - 20);
    const gs = barra();
    new SensorColor(fija({ obturador: 'global', exposicionRef: 1e-5 }), new Rng(3)).aplicar(gs, W, H, [0, wy, 0], fx, fx, new Rng(3));
    const pendienteGlobal = (centro(gs, H - 10) - centro(gs, 10)) / (H - 20);
    // ω_y > 0 (y del marco óptico hacia abajo): el eje óptico gira hacia +x, la escena corre hacia la izquierda y
    // las filas que se leen después la ven más a la izquierda: pendiente −fx·ω·t_línea
    console.log(`barra vertical: ${pendiente.toFixed(4)} px/fila con rolling shutter (esperado ${(-fx * wy * tl).toFixed(4)}), ${pendienteGlobal.toFixed(4)} con obturador global`);
    expect(Math.abs(pendiente + fx * wy * tl)).toBeLessThan(0.01);
    expect(Math.abs(pendienteGlobal)).toBeLessThan(0.005);
  });

  it('desenfoque de movimiento: el borde de una barra se ensancha fx·ω·t_exp píxeles', () => {
    const im = plana(20);
    for (let r = 0; r < H; r++) for (let c = 80; c < W; c++) im.set([230, 230, 230], 4 * (r * W + c));
    const [fx, wy, te] = [300, 1, 1 / 30]; // 10 px de trazo
    new SensorColor(fija({ obturador: 'global', exposicionRef: te }), new Rng(4)).aplicar(im, W, H, [0, wy, 0], fx, fx, new Rng(4));
    // anchura de la rampa del borde (del 10 % al 90 % del salto), en la fila central
    const fila = Array.from({ length: W }, (_, c) => im[4 * ((H / 2) * W + c)]);
    const lo = 20 + 0.1 * 210;
    const hi = 20 + 0.9 * 210;
    const a = fila.findIndex((v) => v > lo);
    const b = fila.findIndex((v) => v > hi);
    console.log(`desenfoque: rampa de ${b - a} px (trazo ${(fx * wy * te).toFixed(1)} px; del 10 al 90 %, el 80 % de él)`);
    expect(b - a).toBeGreaterThanOrEqual(6);
    expect(b - a).toBeLessThanOrEqual(10);
  });
});
