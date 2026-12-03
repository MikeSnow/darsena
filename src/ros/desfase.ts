// Desfase de reloj al publicar (recarga en caliente, hito 14): la nueva simulación empieza en t = 0, pero lo que
// sale hacia ROS sigue el reloj de antes (relojBase + t). Se reescriben los sellos ya serializados en CDR: la
// cabecera std_msgs/Header (los primeros campos de casi todos los mensajes con sello), /clock y cada transformada
// de un tf2_msgs/TFMessage. Así no hace falta tocar cada sensor y ROS no ve el tiempo ir hacia atrás.
import { TYPES } from './msgs';
import type { Publisher } from '../core/runner';

/** Tipos cuyo primer campo es un instante (Header o builtin_interfaces/Time). */
const CON_SELLO = new Set<string>([
  TYPES.Clock, TYPES.Imu, TYPES.LaserScan, TYPES.Odometry, TYPES.TwistStamped, TYPES.PointStamped, TYPES.Image, TYPES.CameraInfo,
  TYPES.NavSatFix, TYPES.JointState, TYPES.PoseStamped, TYPES.WrenchStamped, TYPES.Range, TYPES.QuaternionStamped, TYPES.Vector3Stamped,
  TYPES.MagneticField, TYPES.PointCloud2,
]);

function sumar(v: DataView, o: number, base: number) {
  const t = v.getInt32(o, true) + v.getUint32(o + 4, true) / 1e9 + base;
  const sec = Math.floor(t);
  const nsec = Math.min(999_999_999, Math.round((t - sec) * 1e9));
  v.setInt32(o, sec, true);
  v.setUint32(o + 4, nsec, true);
}

/** Copia del mensaje con sus sellos adelantados `base` segundos (o el mismo si no lleva sello o base = 0). */
export function desfasarSello(tipo: string, payload: Uint8Array, base: number): Uint8Array {
  if (!base) return payload;
  if (tipo !== TYPES.TFMessage && !CON_SELLO.has(tipo)) return payload;
  const b = payload.slice();
  const v = new DataView(b.buffer, b.byteOffset, b.byteLength);
  if (tipo !== TYPES.TFMessage) {
    sumar(v, 4, base);
    return b;
  }
  // TFMessage: n × (Header, child_frame_id, Transform); posiciones relativas al inicio de los datos (tras 4 bytes)
  let o = 4;
  const alinear = (n: number) => (o = 4 + Math.ceil((o - 4) / n) * n);
  const n = v.getUint32(o, true);
  o += 4;
  for (let i = 0; i < n; i++) {
    alinear(4);
    sumar(v, o, base);
    o += 8;
    for (let k = 0; k < 2; k++) {
      alinear(4);
      o += 4 + v.getUint32(o, true); // frame_id y child_frame_id
    }
    alinear(8);
    o += 56; // traslación y rotación
  }
  return b;
}

/** Publicador que adelanta los sellos (y el instante de envío) con el reloj base del momento. */
export function conDesfase(p: Publisher, base: () => number): Publisher {
  return {
    publish(topic, tipo, payload, stampNs) {
      const b = base();
      return p.publish(topic, tipo, desfasarSello(tipo, payload, b), b ? stampNs + BigInt(Math.round(b * 1e9)) : stampNs);
    },
  };
}
