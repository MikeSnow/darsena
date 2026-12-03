// Latencia de un lazo cerrado con ROS: cuánto tarda en volver el mando que responde a cada medida publicada.
// El controlador copia en su mando el sello de la medida a la que responde (como hace ros2_control con el
// instante de lectura); así se empareja cada ida con su vuelta y se cuentan las que no vuelven.
import { Histograma, Resumen } from './jitter';

export interface ResumenLazo {
  enviados: number;
  respondidos: number;
  /**
   * Medidas sin respuesta mientras el controlador estaba activo: las anteriores a una que sí se respondió.
   * No cuentan las de antes de su primera respuesta ni las de después de la última (aún no estaba o ya no está).
   */
  perdidos: number;
  latencia: Resumen;
}

export class MedidorLazo {
  /** Medidas aún sin respuesta: sello (µs) → instante de pared, en orden de publicación. */
  private readonly pendientes = new Map<number, number>();
  private readonly lat = new Histograma(0.01, 1000);
  private enviados = 0;
  private respondidos = 0;
  private perdidos = 0;
  private activo = false;

  private clave = (stampS: number) => Math.round(stampS * 1e6);

  /** Medida publicada con sello `stampS` (s simulados) en el instante de pared `ms`. */
  publicado(stampS: number, ms: number) {
    this.enviados++;
    this.pendientes.set(this.clave(stampS), ms);
    // sin controlador todavía: no se guarda más que la última ventana (el mapa no crece sin límite)
    if (!this.activo && this.pendientes.size > 10000) this.pendientes.delete(this.pendientes.keys().next().value!);
  }

  /** Mando recibido que responde a la medida con sello `stampS`. */
  respuesta(stampS: number, ms: number) {
    const k = this.clave(stampS);
    const t = this.pendientes.get(k);
    if (t === undefined) return;
    // las anteriores sin respuesta: perdidas si el controlador ya estaba activo; si no, eran de antes de que llegara
    for (const [kk] of this.pendientes) {
      if (kk >= k) break;
      this.pendientes.delete(kk);
      if (this.activo) this.perdidos++;
    }
    this.pendientes.delete(k);
    this.activo = true;
    this.respondidos++;
    this.lat.añadir(ms - t);
  }

  resumen(): ResumenLazo {
    return { enviados: this.enviados, respondidos: this.respondidos, perdidos: this.perdidos, latencia: this.lat.resumen() };
  }
}
