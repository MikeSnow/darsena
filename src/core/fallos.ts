// Inyección de fallos (hito 7): programados en tiempo simulado, así una prueba con fallos es repetible.
//
// Se escriben como texto, igual por ROS (/darsena/fallo, std_msgs/String) que desde la interfaz o un test:
//   [en <t>] valvula <i> abierta|cerrada     válvula atascada
//   [en <t>] rueda parada                     la rueda de reacción deja de dar par
//   [en <t>] imu sesgo <x|y|z> <rad/s>        salto en el sesgo del giróscopo
//   [en <t>] sensor <nombre> perdido          deja de publicar (imu, star_tracker, sol, magnetometro, gnss, camara, tof)
//   [en <t>] limpiar                          quita todos los fallos
// Sin «en <t>», el fallo entra en el instante en que llega.

export type Fallo =
  | { tipo: 'valvula'; valvula: number; abierta: boolean }
  | { tipo: 'rueda_parada' }
  | { tipo: 'sesgo_imu'; eje: 0 | 1 | 2; valor: number }
  | { tipo: 'sensor'; nombre: string }
  | { tipo: 'limpiar' };

export const SENSORES = ['imu', 'star_tracker', 'sol', 'magnetometro', 'gnss', 'camara', 'tof'];

/** Interpreta un fallo escrito como texto. Lanza un error con el motivo si no se entiende. */
export function leerFallo(texto: string): { t: number | null; fallo: Fallo } {
  const p = texto.trim().toLowerCase().split(/\s+/);
  let t: number | null = null;
  if (p[0] === 'en') {
    t = Number(p[1]);
    if (!Number.isFinite(t)) throw new Error(`instante no válido: ${p[1]}`);
    p.splice(0, 2);
  }
  const [a, b, c, d] = p;
  if (a === 'valvula' && Number.isInteger(Number(b)) && (c === 'abierta' || c === 'cerrada')) return { t, fallo: { tipo: 'valvula', valvula: Number(b), abierta: c === 'abierta' } };
  if (a === 'rueda' && b === 'parada') return { t, fallo: { tipo: 'rueda_parada' } };
  if (a === 'imu' && b === 'sesgo' && ['x', 'y', 'z'].includes(c) && Number.isFinite(Number(d))) return { t, fallo: { tipo: 'sesgo_imu', eje: ['x', 'y', 'z'].indexOf(c) as 0 | 1 | 2, valor: Number(d) } };
  if (a === 'sensor' && SENSORES.includes(b) && c === 'perdido') return { t, fallo: { tipo: 'sensor', nombre: b } };
  if (a === 'limpiar') return { t, fallo: { tipo: 'limpiar' } };
  throw new Error(`fallo no reconocido: «${texto}»`);
}

/** Estado de los fallos activos y cola de los programados. */
export class Fallos {
  /** Válvulas atascadas: índice → abierta (true) o cerrada (false). */
  readonly valvulas = new Map<number, boolean>();
  ruedaParada = false;
  readonly sensoresPerdidos = new Set<string>();
  private cola: { t: number; fallo: Fallo }[] = [];

  /** Programa un fallo (o lo aplica en `ahora` si no trae instante). */
  programar(texto: string, ahora: number) {
    const { t, fallo } = leerFallo(texto);
    this.cola.push({ t: t ?? ahora, fallo });
    this.cola.sort((x, y) => x.t - y.t);
  }

  /** Activa los fallos cuyo instante ha llegado; devuelve los recién activados (para los que necesitan actuar). */
  actualizar(t: number): Fallo[] {
    const nuevos: Fallo[] = [];
    while (this.cola.length && this.cola[0].t <= t + 1e-12) {
      const f = this.cola.shift()!.fallo;
      if (f.tipo === 'valvula') this.valvulas.set(f.valvula, f.abierta);
      else if (f.tipo === 'rueda_parada') this.ruedaParada = true;
      else if (f.tipo === 'sensor') this.sensoresPerdidos.add(f.nombre);
      else if (f.tipo === 'limpiar') {
        this.valvulas.clear();
        this.ruedaParada = false;
        this.sensoresPerdidos.clear();
      }
      nuevos.push(f);
    }
    return nuevos;
  }

  /** Máscara de válvulas que de verdad quedan abiertas con las atascadas. */
  mascara(ordenada: number): number {
    let m = ordenada;
    for (const [i, abierta] of this.valvulas) m = abierta ? m | (1 << i) : m & ~(1 << i);
    return m;
  }

  perdido(sensor: string) {
    return this.sensoresPerdidos.has(sensor);
  }

  get activos(): string[] {
    return [
      ...[...this.valvulas].map(([i, a]) => `valvula ${i} ${a ? 'abierta' : 'cerrada'}`),
      ...(this.ruedaParada ? ['rueda parada'] : []),
      ...[...this.sensoresPerdidos].map((s) => `sensor ${s} perdido`),
    ];
  }
}
