// Sensor de color de las cámaras (hito 17, no modelado en el 15): lo que hace que una foto real no sea el render.
//   - exposición y ganancia: la imagen renderizada es la radiancia a la exposición de referencia; la señal en
//     electrones es e = L·(t/t_ref)·pozo, con ruido de disparo (Poisson: σ = √e) y de lectura (σ_r electrones), y la
//     salida, 255·g·e/pozo saturada (un byte por canal);
//   - autoexposición: lleva el brillo medio a `objetivo` cambiando primero el tiempo de exposición (hasta el
//     máximo, el de un fotograma) y luego la ganancia, con un paso por fotograma (como el AE de una RealSense o una ZED);
//   - rolling shutter: cada fila se lee t_línea después de la anterior; si la cámara gira, la fila r ve la escena
//     girada ω·r·t_línea: se desplaza (fx·ω_y·Δt, −fy·ω_x·Δt) píxeles (rotación pequeña; ω en el marco óptico);
//   - desenfoque de movimiento: durante la exposición la imagen corre fx·ω·t_exp píxeles (media a lo largo del trazo).
// Determinista: el ruido sale de una tabla de normales hecha con Rng (como el de profundidad: muy rápido); el Rng
// de cada fotograma solo elige dónde empezar en ella.
import type { Rng } from './rng';

export interface ModeloColor {
  obturador: 'global' | 'rolling';
  /** Tiempo de lectura de una fila [s]. */
  tiempoLinea: number;
  /** Exposición de referencia (la del render) y máxima [s]; ganancia máxima. */
  exposicionRef: number;
  exposicionMax: number;
  gananciaMax: number;
  /** Capacidad del píxel [electrones] y ruido de lectura [electrones]. */
  pozo: number;
  ruidoLectura: number;
  /** Brillo medio que busca la autoexposición (0–1); null: exposición fija. */
  objetivo: number | null;
}

export const COLOR_POR_DEFECTO: ModeloColor = {
  obturador: 'rolling',
  tiempoLinea: 29e-6,
  exposicionRef: 1 / 60,
  exposicionMax: 1 / 30,
  gananciaMax: 16,
  pozo: 6000,
  ruidoLectura: 3,
  objetivo: 0.45,
};

export class SensorColor {
  exposicion: number;
  ganancia = 1;
  private readonly normales: Float32Array;
  private readonly mascara: number;
  constructor(
    readonly m: ModeloColor = COLOR_POR_DEFECTO,
    tablas?: Rng,
    bits = 20,
  ) {
    this.exposicion = m.exposicionRef;
    // la tabla, solo para el modelo de la CPU (con su Rng); la GPU tiene su propio ruido
    const n = tablas ? 1 << bits : 1;
    this.mascara = n - 1;
    this.normales = new Float32Array(n);
    if (tablas) for (let i = 0; i < n; i++) this.normales[i] = tablas.gauss();
  }

  /**
   * Corrompe en sitio una imagen RGBA (filas de arriba abajo) renderizada con la cámara quieta y a la exposición de
   * referencia. `w`: velocidad angular de la cámara en su marco óptico (x derecha, y abajo, z delante) [rad/s];
   * `fx`, `fy`: focales [px]. Devuelve la exposición y la ganancia usadas.
   */
  aplicar(rgba: Uint8Array | Uint8ClampedArray, ancho: number, alto: number, w: number[], fx: number, fy: number, rng: Rng) {
    const m = this.m;
    const t = this.exposicion;
    const g = this.ganancia;
    // por nivel de entrada (0–255): electrones y σ (disparo y lectura juntos: σ² = e + σ_r², la misma estadística)
    const k = (t / m.exposicionRef) * m.pozo;
    // ya en cuentas de salida (×255·g/pozo); el pozo escalado es 255·g ≥ 255, así que basta con recortar a 255
    const escala = (255 * g) / m.pozo;
    const media = new Float32Array(257);
    const sigma = new Float32Array(257);
    for (let v = 0; v < 257; v++) {
      const e = Math.min(m.pozo, (Math.min(v, 255) / 255) * k);
      media[v] = e * escala + 0.5;
      sigma[v] = Math.sqrt(e + m.ruidoLectura ** 2) * escala;
    }
    const N = this.normales;
    const mk = this.mascara;
    let j = Math.floor(rng.next() * (mk + 1));
    let suma = 0;
    const du = fx * w[1];
    const dv = -fy * w[0];
    const tu = du * t;
    const tv = dv * t;
    const rolling = m.obturador === 'rolling';
    const quieta = Math.abs(tu) < 0.5 && Math.abs(tv) < 0.5 && (!rolling || (Math.abs(du * m.tiempoLinea * alto) < 0.5 && Math.abs(dv * m.tiempoLinea * alto) < 0.5));
    if (!quieta) {
      // movimiento sobre la imagen de 8 bits: cada fila de salida toma su fila de origen desplazada (rolling shutter,
      // a píxel entero: la pendiente media es la exacta) y la media deslizante del trazo horizontal (desenfoque de
      // una guiñada); el trazo vertical (cabeceo) promedia unas pocas filas
      const fuente = Uint8Array.from(rgba);
      const n = Math.max(1, Math.round(Math.abs(tu)) + 1);
      const h0 = (n - 1) >> 1;
      const pasosV = Math.min(8, Math.max(1, Math.round(Math.abs(tv)) + 1));
      const acum = new Float32Array(ancho * 3);
      const inv = new Float32Array(n + 1);
      for (let k2 = 1; k2 <= n; k2++) inv[k2] = 1 / k2;
      for (let r = 0; r < alto; r++) {
        const dt = rolling ? (r - alto / 2) * m.tiempoLinea : 0;
        const s0 = Math.round(du * dt);
        if (pasosV === 1) {
          // lo común (una guiñada): directo a la salida
          const y = Math.min(alto - 1, Math.max(0, Math.round(r + dv * dt)));
          const base = 4 * y * ancho;
          const o = 4 * r * ancho;
          for (let ch = 0; ch < 3; ch++) {
            let sum = 0;
            let cnt = 0;
            const ini = s0 - h0;
            for (let x = ini; x < ini + n; x++)
              if (x >= 0 && x < ancho) {
                sum += fuente[base + 4 * x + ch];
                cnt++;
              }
            for (let c = 0; c < ancho; c++) {
              rgba[o + 4 * c + ch] = cnt ? (sum * inv[cnt] + 0.5) | 0 : 0;
              const sale = c + ini;
              const entra = sale + n;
              if (sale >= 0 && sale < ancho) {
                sum -= fuente[base + 4 * sale + ch];
                cnt--;
              }
              if (entra >= 0 && entra < ancho) {
                sum += fuente[base + 4 * entra + ch];
                cnt++;
              }
            }
          }
          continue;
        }
        acum.fill(0);
        for (let sv = 0; sv < pasosV; sv++) {
          const fv = pasosV === 1 ? 0 : sv / (pasosV - 1) - 0.5;
          const y = Math.min(alto - 1, Math.max(0, Math.round(r + dv * dt + fv * tv)));
          const base = 4 * y * ancho;
          for (let ch = 0; ch < 3; ch++) {
            // media deslizante de n píxeles centrada en c + s0 (recortada al borde)
            let sum = 0;
            let cnt = 0;
            const ini = s0 - h0;
            for (let x = ini; x < ini + n; x++)
              if (x >= 0 && x < ancho) {
                sum += fuente[base + 4 * x + ch];
                cnt++;
              }
            for (let c = 0; c < ancho; c++) {
              acum[3 * c + ch] += cnt ? sum / cnt : 0;
              const sale = c + ini;
              const entra = c + ini + n;
              if (sale >= 0 && sale < ancho) {
                sum -= fuente[base + 4 * sale + ch];
                cnt--;
              }
              if (entra >= 0 && entra < ancho) {
                sum += fuente[base + 4 * entra + ch];
                cnt++;
              }
            }
          }
        }
        const o = 4 * r * ancho;
        for (let c = 0; c < ancho; c++) for (let ch = 0; ch < 3; ch++) rgba[o + 4 * c + ch] = Math.round(acum[3 * c + ch] / pasosV);
      }
    }
    // ruido del sensor y exposición, píxel a píxel
    for (let i = 0; i < rgba.length; i++) {
      if ((i & 3) === 3) continue;
      const v = rgba[i];
      let x = (media[v] + sigma[v] * N[(j = (j + 1) & mk)]) | 0;
      x = x < 0 ? 0 : x > 255 ? 255 : x;
      rgba[i] = x;
      suma += x;
    }
    this.autoexponer(suma / (3 * ancho * alto * 255));
    return { exposicion: t, ganancia: g };
  }

  /** Autoexposición con el brillo medio (0–1) de la última foto: un paso proporcional en log hacia el objetivo. */
  autoexponer(brillo: number) {
    const m = this.m;
    if (m.objetivo !== null) {
      const factor = Math.min(2, Math.max(0.5, Math.pow(m.objetivo / Math.max(brillo, 1e-3), 0.5)));
      let nuevoT = this.exposicion * this.ganancia * factor;
      this.ganancia = 1;
      if (nuevoT > m.exposicionMax) {
        this.ganancia = Math.min(m.gananciaMax, nuevoT / m.exposicionMax);
        nuevoT = m.exposicionMax;
      }
      this.exposicion = Math.max(1e-5, nuevoT);
    }
  }

  /**
   * Lo que necesita el pase de la GPU (src/view/rgbd.ts, el mismo modelo en un shader): electrones por unidad de
   * entrada, cuentas por electrón, ruido de lectura, pozo, desplazamiento por segundo [px/s] y trazo del desenfoque [px]
   * (en filas de arriba abajo) y tiempo de línea (0: obturador global).
   */
  uniformes(w: number[], fx: number, fy: number) {
    const m = this.m;
    const du = fx * w[1];
    const dv = -fy * w[0];
    return {
      k: (this.exposicion / m.exposicionRef) * m.pozo,
      escala: (255 * this.ganancia) / m.pozo,
      lectura: m.ruidoLectura,
      pozo: m.pozo,
      desplazamiento: [du, dv] as [number, number],
      trazo: [du * this.exposicion, dv * this.exposicion] as [number, number],
      tiempoLinea: m.obturador === 'rolling' ? m.tiempoLinea : 0,
    };
  }
}

/** Modelo de color desde la ficha de una cámara (`parametros.color`), con lo que falte por defecto. */
export function colorDesdeParametros(p: Record<string, unknown> | undefined): ModeloColor {
  const c = (p ?? {}) as Record<string, number | string | boolean>;
  const d = COLOR_POR_DEFECTO;
  return {
    obturador: c.obturador === 'global' ? 'global' : 'rolling',
    tiempoLinea: typeof c.tiempo_linea_us === 'number' ? c.tiempo_linea_us * 1e-6 : d.tiempoLinea,
    exposicionRef: d.exposicionRef,
    exposicionMax: typeof c.exposicion_max_ms === 'number' ? c.exposicion_max_ms / 1000 : d.exposicionMax,
    gananciaMax: typeof c.ganancia_max === 'number' ? c.ganancia_max : d.gananciaMax,
    pozo: typeof c.pozo_electrones === 'number' ? c.pozo_electrones : d.pozo,
    ruidoLectura: typeof c.ruido_lectura_e === 'number' ? c.ruido_lectura_e : d.ruidoLectura,
    objetivo: c.exposicion_auto === false ? null : d.objetivo,
  };
}
