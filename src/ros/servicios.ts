// Servicios de Dársena en ROS 2 (hito 17), comunes a la página y al modo sin interfaz:
//   /darsena/pausa  std_srvs/SetBool   true: pausa la simulación (y /clock); false: sigue
//   /darsena/paso   std_srvs/Trigger   en pausa, avanza un paso de física y publica lo de ese paso
// Con use_sim_time, Nav2 y MoveIt se paran con /clock y siguen al reanudar: depurar paso a paso con todo en marcha.
import type { RosBridge } from './bridge';
import { CdrWriter } from './cdr';

/** Hashes RIHS01 de los tipos de servicio (de std_srvs/srv/*.json de ROS 2 Jazzy). */
export const HASH_SERVICIOS = {
  SetBool: 'RIHS01_abe9e4bb6b41b40e6789712c00ec8871923e089af3f667a79992a428cff2da0a',
  Trigger: 'RIHS01_eeff2cd6fa5ad9d27cdf4dec64818317839b62f212a91e6b5304b634b2062c5f',
};

/** Respuesta de SetBool o Trigger: bool success, string message. */
export const respuesta = (ok: boolean, mensaje: string) => new CdrWriter(64 + mensaje.length * 3).u8(ok ? 1 : 0).str(mensaje).bytes();
/** Petición de SetBool: bool data (tras la cabecera de 4 bytes). */
export const leerSetBool = (b: Uint8Array) => b.length > 4 && b[4] !== 0;

export interface Control {
  pausar(si: boolean): string;
  paso(): { ok: boolean; mensaje: string };
}

export async function conectarServicios(ros: RosBridge, c: Control) {
  await ros.servicio('/darsena/pausa', 'std_srvs::srv::dds_::SetBool_', HASH_SERVICIOS.SetBool, (req) => respuesta(true, c.pausar(leerSetBool(req))));
  await ros.servicio('/darsena/paso', 'std_srvs::srv::dds_::Trigger_', HASH_SERVICIOS.Trigger, () => {
    const r = c.paso();
    return respuesta(r.ok, r.mensaje);
  });
}
