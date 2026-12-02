// Puente navegador ↔ Zenoh ↔ ROS 2 (rmw_zenoh). El navegador se conecta por WebSocket al router zenohd
// (plugin remote-api) y habla directamente con los nodos ROS 2, sin DDS ni multicast.
import { Config, Session } from '@eclipse-zenoh/zenoh-ts';
import { attachment, dataKey, livelinessKey, parseLiveliness, TypeHashes } from './rmwZenoh';
import { decodeTwist, TYPES } from './msgs';

export interface BridgeOptions {
  /** URL del plugin remote-api de zenohd (p. ej. ws://localhost:10000). */
  url: string;
  domain?: number;
  node?: string;
  /** Hashes conocidos de antemano (si no, se aprenden de la presencia de los nodos ROS). */
  hashes?: Record<string, string>;
}

export interface BridgeStats {
  connected: boolean;
  hashes: number;
  sent: number;
  received: number;
  /** Tipos que se querían publicar pero aún no tienen hash conocido. */
  pending: string[];
}

export class RosBridge {
  private session: Session | null = null;
  readonly hashes: TypeHashes;
  private seq = 0n;
  private readonly gid = crypto.getRandomValues(new Uint8Array(16));
  private readonly zid = Array.from(crypto.getRandomValues(new Uint8Array(16)), (b) => b.toString(16).padStart(2, '0')).join('');
  private stats = { sent: 0, received: 0 };
  private pending = new Set<string>();
  private tokens = new Map<string, unknown>();
  private entity = 1;

  constructor(private readonly o: BridgeOptions) {
    this.hashes = new TypeHashes(o.hashes);
  }

  get domain() {
    return this.o.domain ?? 0;
  }

  async connect() {
    this.session = await Session.open(new Config(this.o.url));
    // aprende los hashes de tipo de cualquier entidad ROS que aparezca (y de las que ya existen)
    await this.session.liveliness().declareSubscriber('@ros2_lv/**', {
      handler: (s) => {
        const l = parseLiveliness(s.keyexpr().toString());
        if (l) this.hashes.learn(l);
      },
      history: true,
    });
    await this.announce('NN');
  }

  private async announce(kind: 'NN' | 'MP' | 'MS', topic?: string, type?: string, hash?: string) {
    if (!this.session) return;
    const id = `${kind}|${topic ?? ''}|${type ?? ''}`;
    if (this.tokens.has(id)) return;
    this.tokens.set(id, null); // reservado: evita declarar dos veces mientras se espera la respuesta
    const key = livelinessKey({ domain: this.domain, zid: this.zid, nodeId: 0, entityId: kind === 'NN' ? 0 : this.entity++, kind, node: this.o.node ?? 'darsena', topic, type, hash });
    this.tokens.set(id, await this.session.liveliness().declareToken(key));
  }

  /** Publica un mensaje ya serializado en CDR. Si el hash del tipo aún no se conoce, lo apunta y no envía. */
  async publish(topic: string, type: string, payload: Uint8Array, stampNs: bigint) {
    if (!this.session) return false;
    const hash = this.hashes.get(type);
    if (!hash) {
      this.pending.add(type);
      return false;
    }
    this.pending.delete(type);
    await this.announce('MP', topic, type, hash);
    await this.session.put(dataKey(this.domain, topic, type, hash), payload, { attachment: attachment(this.seq++, stampNs, this.gid) });
    this.stats.sent++;
    return true;
  }

  /** Suscripción a geometry_msgs/Twist (p. ej. /cmd_vel). Acepta cualquier hash del tipo. */
  async onTwist(topic: string, cb: (t: ReturnType<typeof decodeTwist>) => void) {
    if (!this.session) return;
    const key = `${this.domain}/${topic.replace(/^\/+/, '')}/${TYPES.Twist}/*`;
    await this.session.declareSubscriber(key, {
      handler: (s) => {
        this.stats.received++;
        cb(decodeTwist(s.payload().toBytes()));
      },
    });
    const hash = this.hashes.get(TYPES.Twist);
    if (hash) await this.announce('MS', topic, TYPES.Twist, hash);
  }

  status(): BridgeStats {
    return { connected: !!this.session, hashes: this.hashes.size, ...this.stats, pending: [...this.pending] };
  }

  async close() {
    await this.session?.close();
    this.session = null;
  }
}
