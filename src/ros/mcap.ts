// Grabación en MCAP (hito 10): los mensajes que publica Dársena, en CDR, con su esquema «ros2msg», en el formato
// de rosbag2 con almacenamiento MCAP. Se abre en Foxglove y con `ros2 bag info` / `ros2 bag play`.
// Escritor mínimo de https://mcap.dev/spec: cabecera, esquemas, canales, mensajes, fin de datos y pie, sin
// compresión ni índices (los lectores lo leen de principio a fin).
import definiciones from './definiciones.json';

const MAGIA = new Uint8Array([0x89, 0x4d, 0x43, 0x41, 0x50, 0x30, 0x0d, 0x0a]); // \x89MCAP0\r\n
const enc = new TextEncoder();

/** «sensor_msgs::msg::dds_::Imu_» (el tipo de rmw_zenoh) → «sensor_msgs/msg/Imu» (el de ROS y MCAP). */
export const nombreRos = (tipo: string) => tipo.replace('::dds_::', '::').replace(/_$/, '').replace(/::/g, '/');

class Bytes {
  private trozos: Uint8Array[] = [];
  private total = 0;
  push(b: Uint8Array) {
    this.trozos.push(b);
    this.total += b.length;
  }
  get length() {
    return this.total;
  }
  concat(): Uint8Array {
    const out = new Uint8Array(this.total);
    let o = 0;
    for (const t of this.trozos) {
      out.set(t, o);
      o += t.length;
    }
    return out;
  }
}

/** Constructor de un registro: opcode + longitud (u64) + campos. */
class Registro {
  private partes: Uint8Array[] = [];
  u16(v: number) {
    const b = new Uint8Array(2);
    new DataView(b.buffer).setUint16(0, v, true);
    this.partes.push(b);
    return this;
  }
  u32(v: number) {
    const b = new Uint8Array(4);
    new DataView(b.buffer).setUint32(0, v, true);
    this.partes.push(b);
    return this;
  }
  u64(v: bigint) {
    const b = new Uint8Array(8);
    new DataView(b.buffer).setBigUint64(0, v, true);
    this.partes.push(b);
    return this;
  }
  str(s: string) {
    const b = enc.encode(s);
    this.u32(b.length);
    this.partes.push(b);
    return this;
  }
  bytesConLongitud(b: Uint8Array) {
    this.u32(b.length);
    this.partes.push(b);
    return this;
  }
  mapa(m: Record<string, string>) {
    const r = new Registro();
    for (const [k, v] of Object.entries(m)) r.str(k).str(v);
    const cuerpo = r.cuerpo();
    return this.bytesConLongitud(cuerpo);
  }
  crudo(b: Uint8Array) {
    this.partes.push(b);
    return this;
  }
  cuerpo(): Uint8Array {
    const n = this.partes.reduce((a, p) => a + p.length, 0);
    const out = new Uint8Array(n);
    let o = 0;
    for (const p of this.partes) {
      out.set(p, o);
      o += p.length;
    }
    return out;
  }
  conOpcode(op: number): Uint8Array {
    const c = this.cuerpo();
    const out = new Uint8Array(9 + c.length);
    out[0] = op;
    new DataView(out.buffer).setBigUint64(1, BigInt(c.length), true);
    out.set(c, 9);
    return out;
  }
}

/** Escritor MCAP en memoria. `escribir` por mensaje; `cerrar` devuelve el fichero entero. */
export class GrabadorMcap {
  private datos = new Bytes();
  private esquemas = new Map<string, number>();
  private canales = new Map<string, number>();
  private secuencia = new Map<number, number>();
  /** Mensajes por topic (para el resumen). */
  readonly cuentas = new Map<string, number>();

  constructor() {
    this.datos.push(MAGIA);
    this.datos.push(new Registro().str('ros2').str('darsena').conOpcode(0x01)); // Header
  }

  /** Tipos de los que no hay definición (no se graban: Foxglove no podría descodificarlos). */
  readonly sinDefinicion = new Set<string>();

  escribir(topic: string, tipoRmw: string, cdr: Uint8Array, stampNs: bigint) {
    const tipo = nombreRos(tipoRmw);
    const def = (definiciones as Record<string, string>)[tipo];
    if (!def) {
      this.sinDefinicion.add(tipo);
      return;
    }
    let esquema = this.esquemas.get(tipo);
    if (esquema === undefined) {
      esquema = this.esquemas.size + 1;
      this.esquemas.set(tipo, esquema);
      this.datos.push(new Registro().u16(esquema).str(tipo).str('ros2msg').bytesConLongitud(enc.encode(def)).conOpcode(0x03)); // Schema
    }
    let canal = this.canales.get(topic);
    if (canal === undefined) {
      canal = this.canales.size + 1;
      this.canales.set(topic, canal);
      this.datos.push(new Registro().u16(canal).u16(esquema).str(topic).str('cdr').mapa({}).conOpcode(0x04)); // Channel
    }
    const seq = (this.secuencia.get(canal) ?? 0) + 1;
    this.secuencia.set(canal, seq);
    this.cuentas.set(topic, (this.cuentas.get(topic) ?? 0) + 1);
    // Message: log_time y publish_time = instante simulado del mensaje
    this.datos.push(new Registro().u16(canal).u32(seq).u64(stampNs).u64(stampNs).crudo(cdr).conOpcode(0x05));
  }

  get bytes() {
    return this.datos.length;
  }

  cerrar(): Uint8Array {
    this.datos.push(new Registro().u32(0).conOpcode(0x0f)); // DataEnd (sin CRC)
    this.datos.push(new Registro().u64(0n).u64(0n).u32(0).conOpcode(0x02)); // Footer (sin resumen)
    this.datos.push(MAGIA);
    return this.datos.concat();
  }
}

/** Lector mínimo (para los tests): registros de un MCAP sin comprimir. */
export function leerMcap(b: Uint8Array): { op: number; cuerpo: Uint8Array }[] {
  const out: { op: number; cuerpo: Uint8Array }[] = [];
  const dv = new DataView(b.buffer, b.byteOffset, b.byteLength);
  let o = 8;
  while (o < b.length - 8) {
    const op = b[o];
    const n = Number(dv.getBigUint64(o + 1, true));
    out.push({ op, cuerpo: b.subarray(o + 9, o + 9 + n) });
    o += 9 + n;
  }
  return out;
}
