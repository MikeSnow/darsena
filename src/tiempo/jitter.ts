// Estadística de tiempos (jitter, latencias) con histograma de paso fijo: memoria constante y percentiles
// exactos a la resolución del histograma, sin guardar cada muestra.

export interface Resumen {
  n: number;
  p50: number;
  p99: number;
  max: number;
  media: number;
}

export class Histograma {
  private readonly cuentas: Uint32Array;
  private n = 0;
  private suma = 0;
  private maximo = 0;

  /** `resolucion` y `tope` en las unidades de las muestras (p. ej. ms); lo que pasa del tope va a la última casilla. */
  constructor(
    readonly resolucion = 0.01,
    readonly tope = 100,
  ) {
    this.cuentas = new Uint32Array(Math.ceil(tope / resolucion) + 1);
  }

  añadir(x: number) {
    const v = Math.max(0, x);
    this.cuentas[Math.min(this.cuentas.length - 1, Math.floor(v / this.resolucion))]++;
    this.n++;
    this.suma += v;
    if (v > this.maximo) this.maximo = v;
  }

  /** Percentil q (0–1): límite superior de la casilla donde cae. */
  percentil(q: number): number {
    if (!this.n) return 0;
    const objetivo = Math.ceil(q * this.n);
    let acumulado = 0;
    for (let i = 0; i < this.cuentas.length; i++) {
      acumulado += this.cuentas[i];
      if (acumulado >= objetivo) return Math.min(this.maximo, (i + 1) * this.resolucion);
    }
    return this.maximo;
  }

  resumen(): Resumen {
    return { n: this.n, p50: this.percentil(0.5), p99: this.percentil(0.99), max: this.maximo, media: this.n ? this.suma / this.n : 0 };
  }

  vaciar() {
    this.cuentas.fill(0);
    this.n = 0;
    this.suma = 0;
    this.maximo = 0;
  }
}
