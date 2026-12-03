// Contrato ROS de un driver real (hito 15; el comprobador es la base del hito 16). Un contrato es lo que publica el
// driver oficial de un sensor con su launch por defecto: topics, tipos, frame_id de la cabecera, codificación de
// las imágenes y QoS (contratos/<driver>-<sensor>.json). Dársena tiene que publicar lo mismo para que pasar de la
// simulación al robot sea cambiar de launch, no de código.
import { lector, type Lector } from '../modelos/biblioteca';

export interface TopicContrato {
  nombre: string;
  tipo: string;
  frame_id?: string;
  encoding?: string;
  qos?: 'sensor_data' | 'reliable';
  /** false: el driver lo publica, pero no es imprescindible (p. ej. tipos propios del fabricante). */
  obligatorio?: boolean;
  motivo?: string;
  /** Frecuencia nominal [Hz] (la comprueba comprobar.py con las marcas de tiempo). */
  hz?: number;
}
export interface Contrato {
  driver: string;
  fuente: string[];
  topics: TopicContrato[];
  marcos?: string[];
  /** Servicios que ofrece (los de Dársena: /darsena/pausa y /darsena/paso). */
  servicios?: { nombre: string; tipo: string }[];
}
/** Lo que se observa de un topic publicado (en Dársena o en el grafo ROS). */
export interface Publicado {
  nombre: string;
  tipo: string;
  frame_id?: string;
  encoding?: string;
  qos?: 'sensor_data' | 'reliable';
}
export interface Diferencia {
  nombre: string;
  campo: 'topic' | 'tipo' | 'frame_id' | 'encoding' | 'qos';
  esperado: string;
  real: string;
}
export interface Comparacion {
  /** Cumple: todos los obligatorios están y coinciden en tipo, frame_id y codificación. */
  ok: boolean;
  diferencias: Diferencia[];
  /** Opcionales del contrato que no se publican (con su motivo). */
  opcionalesQueFaltan: { nombre: string; motivo?: string }[];
  /** Topics publicados que el driver no tiene (no rompen el contrato). */
  extra: string[];
  /** Marcos del contrato que no aparecen en las TF publicadas. */
  marcosQueFaltan: string[];
  /** Avisos que no rompen el contrato (p. ej. la QoS, que el puente no siempre puede elegir). */
  avisos: string[];
}

export async function leerContrato(nombre: string, l: Lector = lector()): Promise<Contrato> {
  return JSON.parse(new TextDecoder().decode(await l(`contratos/${nombre}.json`))) as Contrato;
}

export function compararContrato(c: Contrato, publicados: Publicado[], marcosPublicados?: string[]): Comparacion {
  const diferencias: Diferencia[] = [];
  const opcionalesQueFaltan: Comparacion['opcionalesQueFaltan'] = [];
  const avisos: string[] = [];
  for (const t of c.topics) {
    const p = publicados.find((x) => x.nombre === t.nombre);
    if (!p) {
      if (t.obligatorio === false) opcionalesQueFaltan.push({ nombre: t.nombre, motivo: t.motivo });
      else diferencias.push({ nombre: t.nombre, campo: 'topic', esperado: t.tipo, real: '(no se publica)' });
      continue;
    }
    if (p.tipo !== t.tipo) diferencias.push({ nombre: t.nombre, campo: 'tipo', esperado: t.tipo, real: p.tipo });
    if (t.frame_id !== undefined && p.frame_id !== t.frame_id) diferencias.push({ nombre: t.nombre, campo: 'frame_id', esperado: t.frame_id, real: p.frame_id ?? '(nada)' });
    if (t.encoding !== undefined && p.encoding !== t.encoding) diferencias.push({ nombre: t.nombre, campo: 'encoding', esperado: t.encoding, real: p.encoding ?? '(nada)' });
    if (t.qos && p.qos && t.qos !== p.qos) avisos.push(`${t.nombre}: QoS ${p.qos} (el driver usa ${t.qos})`);
  }
  const extra = publicados.filter((p) => !c.topics.some((t) => t.nombre === p.nombre)).map((p) => p.nombre);
  const marcosQueFaltan = marcosPublicados ? (c.marcos ?? []).filter((m) => !marcosPublicados.includes(m)) : [];
  return { ok: diferencias.length === 0 && marcosQueFaltan.length === 0, diferencias, opcionalesQueFaltan, extra, marcosQueFaltan, avisos };
}

/** Informe de una comparación en texto (para la consola y los ejemplos). */
export function informeContrato(c: Contrato, r: Comparacion): string {
  const l = [`${r.ok ? '✓' : '✗'} contrato de ${c.driver}`];
  for (const d of r.diferencias) l.push(`  ✗ ${d.nombre}: ${d.campo} ${d.real} (el driver: ${d.esperado})`);
  for (const m of r.marcosQueFaltan) l.push(`  ✗ falta el marco ${m} en las TF`);
  for (const o of r.opcionalesQueFaltan) l.push(`  · no se publica ${o.nombre} (opcional: ${o.motivo ?? 'sin motivo'})`);
  for (const a of r.avisos) l.push(`  · ${a}`);
  if (r.extra.length) l.push(`  · además: ${r.extra.join(', ')}`);
  return l.join('\n');
}

// ---------------------------------------------------------------- lectura de los mensajes CDR publicados
/** Lector mínimo de CDR (little endian, con la cabecera de encapsulado de 4 bytes). */
class LectorCdr {
  private o = 4;
  private readonly v: DataView;
  constructor(private readonly b: Uint8Array) {
    this.v = new DataView(b.buffer, b.byteOffset, b.byteLength);
  }
  private alinear(n: number) {
    this.o = 4 + Math.ceil((this.o - 4) / n) * n;
  }
  u32() {
    this.alinear(4);
    const x = this.v.getUint32(this.o, true);
    this.o += 4;
    return x;
  }
  saltarF64(n: number) {
    this.alinear(8);
    this.o += 8 * n;
  }
  str() {
    const n = this.u32();
    const s = new TextDecoder().decode(this.b.subarray(this.o, this.o + n - 1));
    this.o += n;
    return s;
  }
}

/** frame_id de un mensaje con cabecera std_msgs/Header (y, si es una imagen, su codificación y tamaño). */
export function leerCabecera(payload: Uint8Array, imagen = false): { sec: number; frame_id: string; encoding?: string; width?: number; height?: number } {
  const r = new LectorCdr(payload);
  const sec = r.u32();
  r.u32();
  const frame_id = r.str();
  if (!imagen) return { sec, frame_id };
  const height = r.u32();
  const width = r.u32();
  return { sec, frame_id, encoding: r.str(), width, height };
}

/** Hijos de un tf2_msgs/TFMessage (y sus padres): para comprobar los marcos del contrato. */
export function marcosDeTf(payload: Uint8Array): string[] {
  const r = new LectorCdr(payload);
  const n = r.u32();
  const out: string[] = [];
  for (let i = 0; i < n; i++) {
    r.u32();
    r.u32();
    out.push(r.str(), r.str());
    r.saltarF64(7); // traslación y rotación
  }
  return [...new Set(out)];
}
