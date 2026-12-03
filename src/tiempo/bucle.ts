// Bucle de tiempo real paso a paso, común al Web Worker y al modo sin interfaz (Node).
//
// Antes se avanzaba a lotes (un setInterval de 16 ms en el navegador, 5 ms en Node): la media daba 1,00×, pero
// los mandos de ROS esperaban al siguiente lote y los sensores salían a ráfagas. Aquí cada paso se da en su
// instante de pared y entre paso y paso se cede el turno al bucle de eventos, para atender en seguida los
// mensajes que llegan (mandos de ROS, interfaz).
//
// Windows solo despierta a un hilo dormido cada ~15,6 ms (también con Atomics.wait), así que se duerme en grueso
// mientras falta mucho y el último tramo se recorre cediendo el turno sin dormir: es preciso al microsegundo a
// cambio de ocupar un núcleo. El modo «eco» vuelve a dormir siempre (menos CPU, más jitter).
//
// Este módulo usa el reloj de pared a propósito: solo decide CUÁNDO se da cada paso, nunca lo que pasa en él.
// La física sigue en tiempo simulado y es determinista (src/core no lee ningún reloj).
import { Histograma, Resumen } from './jitter';

/**
 * Cómo avanza el reloj simulado:
 * - `real`: un paso en cada instante de pared (× velocidad).
 * - `lockstep`: tan rápido como se pueda, pero cada periodo de control espera al mando del controlador (ROS).
 *   El resultado no depende de lo que tarde el controlador: es repetible bit a bit.
 * - `rapido`: sin esperar a nada, para pruebas y campañas.
 */
export type ModoReloj = 'real' | 'lockstep' | 'rapido';

export interface Plataforma {
  /** Reloj de pared monótono, en ms. */
  ahora(): number;
  /** Duerme el hilo sin atender eventos (Atomics.wait), o null si no se puede. */
  dormir: ((ms: number) => void) | null;
  /** Cede el turno al bucle de eventos y vuelve en cuanto esté libre. */
  ceder(): Promise<void>;
  /** Espera con temporizador (atiende eventos), para pausas largas y el modo eco. */
  esperar(ms: number): Promise<void>;
}

export interface Simulable {
  readonly dt: number;
  /** Un paso de física con sensores y publicación. */
  paso(): void;
  /** En lockstep: false mientras el periodo de control actual espera el mando del controlador. */
  puedeAvanzar(): boolean;
  /** En lockstep, mientras se espera el mando: cuánto lleva esperando (ms de pared). */
  esperando?(ms: number): void;
}

export interface EstadoBucle {
  modo: ModoReloj;
  velocidad: number;
  pausado: boolean;
  /** Tiempo simulado / tiempo de pared en la última ventana (~1 s). */
  rtf: number;
  /** Pasos de física por segundo de pared en la última ventana. */
  hz: number;
  /** Retraso de cada paso respecto a su instante (ms): ventana y desde el arranque. */
  jitter: Resumen;
  jitterTotal: Resumen;
  /** Veces que se fue tan atrasado que se dio por perdido el tramo y se resincronizó. */
  resincronizaciones: number;
  /** En lockstep: tiempo de pared esperando al controlador por periodo (ms). */
  esperaControl: Resumen;
  /** En lockstep: si ahora mismo se espera el mando. */
  esperandoMando: boolean;
  /** Cómo se espera: precisa (dormir + ceder) o eco (temporizador). */
  espera: 'precisa' | 'eco' | 'temporizador';
  granularidadMs: number;
}

/** Más atrasado que esto (ms) ya no se intenta recuperar: se sigue desde ahora (p. ej. tras un bloqueo). */
const ATRASO_MAX = 250;
/** En `rapido` y en lockstep: tiempo de pared máximo seguido sin ceder el turno (ms). */
const RAFAGA = 4;
/** Cada cuánto se renuevan las cifras de la ventana (ms de pared). */
const VENTANA = 1000;

/** Mide cuánto duerme de verdad `dormir(1)`: en Windows ~15,6 ms; en Linux, ~1 ms. */
export function medirGranularidad(p: Plataforma): number {
  if (!p.dormir) return Infinity;
  let peor = 0;
  for (let i = 0; i < 5; i++) {
    const t = p.ahora();
    p.dormir(1);
    peor = Math.max(peor, p.ahora() - t);
  }
  return peor;
}

export class Bucle {
  modo: ModoReloj = 'real';
  velocidad = 1;
  pausado = false;
  /** Si es true, duerme siempre con temporizador (menos CPU, más jitter). */
  eco = false;
  private activo = false;
  private readonly granularidad: number;
  private readonly jitterVentana = new Histograma(0.01, 100);
  private readonly jitterTotal = new Histograma(0.01, 100);
  private readonly espera = new Histograma(0.01, 1000);
  private resinc = 0;
  private rtf = 0;
  private hz = 0;
  private esperando = false;
  // origen del ritmo: el paso k (desde el origen) toca en t0 + k·dt/velocidad
  private t0 = 0;
  private k = 0;

  constructor(
    private readonly sim: Simulable,
    private readonly p: Plataforma,
    /** Se llama cada ~16 ms de pared (vista, registro). */
    private readonly alFrame: () => void = () => {},
  ) {
    this.granularidad = medirGranularidad(p);
  }

  /** Reinicia el ritmo (al cambiar de velocidad, de modo o al reanudar): el siguiente paso toca ya. */
  resincronizar() {
    this.t0 = this.p.ahora();
    this.k = 0;
  }

  /** Vacía las estadísticas acumuladas (p. ej. tras cargar otra escena). */
  vaciarEstadisticas() {
    this.jitterTotal.vaciar();
    this.jitterVentana.vaciar();
    this.espera.vaciar();
    this.resinc = 0;
  }

  estado(): EstadoBucle {
    return {
      modo: this.modo,
      velocidad: this.velocidad,
      pausado: this.pausado,
      rtf: this.rtf,
      hz: this.hz,
      jitter: this.ultimaVentana,
      jitterTotal: this.jitterTotal.resumen(),
      resincronizaciones: this.resinc,
      esperaControl: this.espera.resumen(),
      esperandoMando: this.esperando,
      espera: !this.p.dormir ? 'temporizador' : this.eco ? 'eco' : 'precisa',
      granularidadMs: this.granularidad,
    };
  }

  private ultimaVentana: Resumen = { n: 0, p50: 0, p99: 0, max: 0, media: 0 };

  detener() {
    this.activo = false;
  }

  /** Corre hasta `detener()` (o hasta que `seguir()` devuelva false, comprobado tras cada paso). */
  async correr(seguir: () => boolean = () => true) {
    this.activo = true;
    this.resincronizar();
    let ventana0 = this.p.ahora();
    let pasosVentana = 0;
    let ultimoFrame = 0;
    let inicioEspera = -1;
    while (this.activo) {
      const ahora = this.p.ahora();
      if (ahora - ultimoFrame >= 16) {
        ultimoFrame = ahora;
        this.alFrame();
      }
      if (ahora - ventana0 >= VENTANA) {
        const s = (ahora - ventana0) / 1000;
        this.hz = pasosVentana / s;
        this.rtf = (pasosVentana * this.sim.dt) / s;
        this.ultimaVentana = this.jitterVentana.resumen();
        this.jitterVentana.vaciar();
        pasosVentana = 0;
        ventana0 = ahora;
      }
      if (this.pausado) {
        await this.p.esperar(20);
        this.resincronizar();
        continue;
      }

      if (this.modo === 'real') {
        const dtMs = this.sim.dt * 1000; // se lee cada vez: cambia si se carga otra escena
        const objetivo = this.t0 + ((this.k + 1) * dtMs) / this.velocidad;
        const falta = objetivo - ahora;
        if (falta > 0) {
          if (this.eco || !this.p.dormir) await this.p.esperar(Math.max(0, falta - 0.5));
          else {
            // duerme en grueso si sobra tiempo (deja margen de una granularidad) y termina cediendo el turno
            if (falta > this.granularidad + 1) this.p.dormir(falta - this.granularidad - 1);
            await this.p.ceder();
          }
          continue;
        }
        const atraso = -falta;
        if (atraso > ATRASO_MAX) {
          this.resinc++;
          this.resincronizar();
          continue;
        }
        this.jitterVentana.añadir(atraso);
        this.jitterTotal.añadir(atraso);
        this.sim.paso();
        this.k++;
        pasosVentana++;
        if (!seguir()) break;
        await this.p.ceder(); // atiende mandos entre paso y paso
        continue;
      }

      // lockstep y rápido: ráfagas de hasta RAFAGA ms; en lockstep, parando cuando falta el mando
      const fin = ahora + RAFAGA;
      let parar = false;
      while (this.p.ahora() < fin) {
        if (this.modo === 'lockstep' && !this.sim.puedeAvanzar()) {
          if (inicioEspera < 0) inicioEspera = this.p.ahora();
          this.esperando = true;
          this.sim.esperando?.(this.p.ahora() - inicioEspera);
          break;
        }
        if (inicioEspera >= 0) {
          this.espera.añadir(this.p.ahora() - inicioEspera);
          inicioEspera = -1;
        }
        this.esperando = false;
        this.sim.paso();
        pasosVentana++;
        if (!seguir()) {
          parar = true;
          break;
        }
      }
      if (parar) break;
      await this.p.ceder();
    }
    this.activo = false;
  }
}

/** Plataforma de un Web Worker: Atomics.wait si la página está aislada (COOP/COEP); si no, temporizadores. */
export function plataformaWorker(): Plataforma {
  const aislado = typeof SharedArrayBuffer !== 'undefined' && (globalThis as { crossOriginIsolated?: boolean }).crossOriginIsolated === true;
  const ia = aislado ? new Int32Array(new SharedArrayBuffer(4)) : null;
  // MessageChannel: cede el turno sin el mínimo de 4 ms de los setTimeout anidados
  const canal = new MessageChannel();
  const cola: (() => void)[] = [];
  canal.port1.onmessage = () => cola.shift()?.();
  return {
    ahora: () => performance.now(),
    dormir: ia ? (ms) => void Atomics.wait(ia, 0, 0, ms) : null,
    ceder: () =>
      new Promise<void>((r) => {
        cola.push(r);
        canal.port2.postMessage(0);
      }),
    esperar: (ms) => new Promise<void>((r) => setTimeout(r, ms)),
  };
}

/** Plataforma de Node (modo sin interfaz): Atomics.wait siempre disponible y setImmediate para ceder. */
export function plataformaNode(): Plataforma {
  const ia = new Int32Array(new SharedArrayBuffer(4));
  return {
    ahora: () => performance.now(),
    dormir: (ms) => void Atomics.wait(ia, 0, 0, ms),
    ceder: () => new Promise<void>((r) => setImmediate(r)),
    esperar: (ms) => new Promise<void>((r) => setTimeout(r, ms)),
  };
}
