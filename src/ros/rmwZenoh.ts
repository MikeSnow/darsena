// Convenciones de rmw_zenoh (ROS 2 Jazzy) para hablar con nodos ROS directamente desde Zenoh, sin DDS.
//   datos:     <dominio>/<topic sin '/' inicial>/<tipo DDS>/<hash RIHS01>
//   presencia: @ros2_lv/<dominio>/<zid>/<nodo>/<entidad>/<MP|MS|SS|SC|NN>/<enclave>/<ns>/<nodo>/<topic>/<tipo>/<hash>/<qos>
//              (en la presencia, las '/' de cada campo se escriben como '%')
// El hash RIHS01 depende de la definición exacta del tipo. En vez de calcularlo, Dársena lo aprende de los
// tokens de presencia de los nodos ROS (p. ej. de cualquier nodo con use_sim_time suscrito a /clock).

export const mangle = (s: string) => (s === '' || s === '/' ? '%' : s.replace(/\//g, '%'));
export const unmangle = (s: string) => (s === '%' ? '/' : s.replace(/%/g, '/'));

export function dataKey(domain: number, topic: string, type: string, hash: string) {
  return `${domain}/${topic.replace(/^\/+/, '')}/${type}/${hash}`;
}

export type EntityKind = 'NN' | 'MP' | 'MS' | 'SS' | 'SC';
export interface Liveliness {
  domain: number;
  kind: EntityKind;
  namespace: string;
  node: string;
  topic?: string;
  type?: string;
  hash?: string;
}

/** Interpreta la clave de un token de presencia de rmw_zenoh (o null si no lo es). */
export function parseLiveliness(key: string): Liveliness | null {
  const f = key.split('/');
  if (f[0] !== '@ros2_lv' || f.length < 9) return null;
  const kind = f[5] as EntityKind;
  const base = { domain: Number(f[1]), kind, namespace: unmangle(f[7]), node: f[8] };
  if (kind === 'NN') return base;
  if (f.length < 13) return null;
  return { ...base, topic: unmangle(f[9]), type: f[10], hash: f[11] };
}

/** Clave de presencia para anunciar un publicador o suscriptor nuestro (para que aparezca en `ros2 topic list`). */
export function livelinessKey(o: { domain: number; zid: string; nodeId: number; entityId: number; kind: EntityKind; node: string; namespace?: string; topic?: string; type?: string; hash?: string; qos?: string }) {
  const head = `@ros2_lv/${o.domain}/${o.zid}/${o.nodeId}/${o.entityId}/${o.kind}/%/${mangle(o.namespace ?? '/')}/${o.node}`;
  if (o.kind === 'NN') return head;
  return `${head}/${mangle(o.topic!)}/${o.type}/${o.hash}/${o.qos ?? '::,10:,:,:,,'}`;
}

/**
 * QoS de cada topic en la presencia de rmw_zenoh: «fiabilidad:durabilidad:historia,profundidad:…» (vacío = por
 * defecto). La de datos de sensor de ROS (rclcpp::SensorDataQoS) es best effort (2), volátil y profundidad 5.
 */
export const QOS = { reliable: '::,10:,:,:,,', sensor_data: '2:2:1,5:,:,:,,' } as const;
const qosPorTopic = new Map<string, string>();
/** Los sensores del catálogo anuncian la QoS de su driver real (hito 15). */
export function registrarQos(topic: string, perfil: keyof typeof QOS) {
  qosPorTopic.set(topic, QOS[perfil]);
}
export const qosDe = (topic: string) => qosPorTopic.get(topic);

/** Registro de hashes de tipo aprendidos (tipo DDS → hash RIHS01). */
export class TypeHashes {
  private map = new Map<string, string>();
  constructor(initial: Record<string, string> = {}) {
    for (const [k, v] of Object.entries(initial)) this.map.set(k, v);
  }
  learn(l: Liveliness) {
    if (l.type && l.hash && /^RIHS01_[0-9a-f]{64}$/.test(l.hash)) this.map.set(l.type, l.hash);
  }
  get(type: string) {
    return this.map.get(type);
  }
  /** Añade hashes que ha aprendido otra sesión (p. ej. la del Worker de física para la cámara). */
  merge(otros: Record<string, string>) {
    for (const [k, v] of Object.entries(otros)) if (/^RIHS01_[0-9a-f]{64}$/.test(v)) this.map.set(k, v);
  }
  get size() {
    return this.map.size;
  }
  toJSON() {
    return Object.fromEntries(this.map);
  }
}

/**
 * Adjunto que rmw_zenoh espera en cada muestra: número de secuencia (int64), marca de tiempo de origen
 * (int64, ns) y GID de 16 bytes, con la serialización de zenoh-ext (enteros little endian; la secuencia de
 * bytes con su longitud en LEB128).
 */
export function attachment(seq: bigint, stampNs: bigint, gid: Uint8Array): Uint8Array {
  const out = new Uint8Array(8 + 8 + 1 + 16);
  const v = new DataView(out.buffer);
  v.setBigInt64(0, seq, true);
  v.setBigInt64(8, stampNs, true);
  out[16] = 16; // LEB128 de 16
  out.set(gid.subarray(0, 16), 17);
  return out;
}
