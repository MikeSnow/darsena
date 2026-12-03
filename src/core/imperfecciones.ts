// Imperfecciones del hardware real (hito 16), configurables por escenario y deterministas (con el Rng de la
// semilla), para que lo que funciona en Dársena no se rompa al pasar al robot:
//   bus:        latencia y jitter (uniforme) de cada mando articular; pérdida de mensajes
//   actuadores: saturación de velocidad (la consigna no cambia más deprisa que el motor), zona muerta (cambios
//               de consigna menores que ella no se aplican) y holgura (el juego de la reductora: la salida no
//               se mueve hasta que el motor recorre el juego)
// Se aplican a los mandos que llegan de ROS (/joint_commands, el hardware de ros2_control): las trayectorias
// internas y los escenarios sin «imperfecciones» siguen igual.
import type { Rng } from './rng';

export interface Imperfecciones {
  /** Latencia del bus [s] y jitter añadido, uniforme en [0, jitter] [s]. */
  latencia?: number;
  jitter?: number;
  /** Probabilidad de perder cada mensaje de mando. */
  perdida?: number;
  /** Velocidad máxima de cambio de la consigna [rad/s o m/s]. */
  velocidadMax?: number;
  /** Zona muerta de la consigna [rad o m]. */
  zonaMuerta?: number;
  /** Holgura (juego total) entre motor y articulación [rad o m]. */
  holgura?: number;
}

interface Mando {
  llegada: number;
  nombres: string[];
  posicion: number[];
}

export class HardwareImperfecto {
  private cola: Mando[] = [];
  /** Por articulación: consigna recibida, consigna del motor (tras zona muerta y saturación) y salida (tras la holgura). */
  private readonly estado = new Map<string, { deseada: number; motor: number; salida: number }>();
  enviados = 0;
  perdidos = 0;

  constructor(
    readonly cfg: Imperfecciones,
    private readonly rng: Rng,
  ) {}

  /** Un mando que sale hacia el robot en el instante t (puede perderse o llegar más tarde). */
  enviar(t: number, nombres: string[], posicion: number[]) {
    this.enviados++;
    // los dos sorteos siempre, para que la secuencia del Rng no dependa de lo que pase
    const u = this.rng.next();
    const j = this.rng.next();
    if (u < (this.cfg.perdida ?? 0)) {
      this.perdidos++;
      return;
    }
    const llegada = t + (this.cfg.latencia ?? 0) + j * (this.cfg.jitter ?? 0);
    this.cola.push({ llegada, nombres, posicion });
    this.cola.sort((a, b) => a.llegada - b.llegada); // con jitter, uno puede adelantar a otro (como en un bus real)
  }

  /** Antes de cada paso: entrega lo que ha llegado y devuelve la consigna de cada articulación tras los actuadores. */
  paso(t: number, dt: number, actual: (n: string) => number): Map<string, number> {
    while (this.cola.length && this.cola[0].llegada <= t + 1e-12) {
      const m = this.cola.shift()!;
      m.nombres.forEach((n, i) => {
        if (!Number.isFinite(m.posicion[i])) return;
        const e = this.estado.get(n) ?? { deseada: actual(n), motor: actual(n), salida: actual(n) };
        e.deseada = m.posicion[i];
        this.estado.set(n, e);
      });
    }
    const out = new Map<string, number>();
    const zm = this.cfg.zonaMuerta ?? 0;
    const vmax = this.cfg.velocidadMax ?? Infinity;
    const juego = (this.cfg.holgura ?? 0) / 2;
    for (const [n, e] of this.estado) {
      // zona muerta: el motor no persigue diferencias menores que ella
      const objetivo = Math.abs(e.deseada - e.motor) > zm ? e.deseada : e.motor;
      // saturación de velocidad
      const paso = vmax * dt;
      e.motor += Math.max(-paso, Math.min(paso, objetivo - e.motor));
      // holgura: la salida solo se mueve cuando el motor empuja por un lado del juego
      if (e.motor - e.salida > juego) e.salida = e.motor - juego;
      else if (e.salida - e.motor > juego) e.salida = e.motor + juego;
      out.set(n, e.salida);
    }
    return out;
  }
}
