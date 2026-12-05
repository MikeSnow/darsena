// Puente navegador ↔ Zenoh ↔ ROS 2 (rmw_zenoh). El navegador se conecta por WebSocket al router zenohd
// (plugin remote-api) y habla directamente con los nodos ROS 2, sin DDS ni multicast.
import { Config, Session } from '@eclipse-zenoh/zenoh-ts';
import { attachment, dataKey, livelinessKey, parseLiveliness, qosDe, TypeHashes } from './rmwZenoh';
import { decodeTwist, decodeTwistStamped, TYPES } from './msgs';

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
  private queue: Promise<unknown> = Promise.resolve();
  /** Reasignación de topics (remapping): nombre en la simulación → nombre en ROS. */
  private remapeo = new Map<string, string>();
  /** Suscripciones hechas, por su nombre original: se declaran de nuevo con el nombre reasignado. */
  private suscripciones: { original: string; declarados: Set<string>; declarar: (topic: string) => Promise<void> }[] = [];

  /** Nombre en ROS de un topic de la simulación (tras la reasignación). */
  nombre(topic: string): string {
    return this.remapeo.get(topic) ?? topic;
  }

  /**
   * Cambia la reasignación de topics: lo que se publica sale ya con el nombre nuevo, y lo que se escucha se suscribe
   * también al nombre nuevo (los mensajes del nombre antiguo dejan de contar).
   */
  async reasignar(mapa: Record<string, string> = {}) {
    this.remapeo = new Map(Object.entries(mapa).filter(([a, b]) => a && b && a !== b));
    for (const s of this.suscripciones) {
      const n = this.nombre(s.original);
      if (!s.declarados.has(n)) {
        s.declarados.add(n);
        await s.declarar(n);
      }
    }
  }

  /** Registra una suscripción: el manejador solo atiende los mensajes del nombre vigente. */
  private async suscribir(original: string, declarar: (topic: string, vigente: () => boolean) => Promise<void>) {
    const s = { original, declarados: new Set<string>(), declarar: (t: string) => declarar(t, () => this.nombre(original) === t) };
    this.suscripciones.push(s);
    const n = this.nombre(original);
    s.declarados.add(n);
    await s.declarar(n);
  }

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
    const key = livelinessKey({ domain: this.domain, zid: this.zid, nodeId: 0, entityId: kind === 'NN' ? 0 : this.entity++, kind, node: this.o.node ?? 'darsena', topic, type, hash, qos: kind === 'MP' && topic ? qosDe(topic) : undefined });
    this.tokens.set(id, await this.session.liveliness().declareToken(key));
  }

  /**
   * Servidor de un servicio ROS 2 (hito 17), como lo hace rmw_zenoh: un queryable en
   * <dominio>/<servicio>/<tipo DDS>/<hash> y su presencia «SS» (para `ros2 service list` y para que los clientes lo
   * den por disponible). La respuesta lleva en el adjunto el número de secuencia de la petición (así la empareja
   * el cliente). El hash del tipo de servicio hay que darlo (los clientes aparecen después).
   */
  async servicio(nombre: string, tipo: string, hash: string, manejar: (req: Uint8Array) => Uint8Array | Promise<Uint8Array>) {
    if (!this.session) return;
    const key = livelinessKey({ domain: this.domain, zid: this.zid, nodeId: 0, entityId: this.entity++, kind: 'SS', node: this.o.node ?? 'darsena', topic: nombre, type: tipo, hash });
    this.tokens.set(`SS|${nombre}|${tipo}`, await this.session.liveliness().declareToken(key));
    await this.session.declareQueryable(dataKey(this.domain, nombre, tipo, hash), {
      complete: true,
      handler: async (q) => {
        const req = q.payload()?.toBytes() ?? new Uint8Array(4);
        const att = q.attachment()?.toBytes();
        const seq = att && att.length >= 8 ? new DataView(att.buffer, att.byteOffset, att.byteLength).getBigInt64(0, true) : 0n;
        const resp = await manejar(req);
        await q.reply(q.keyExpr(), resp, { attachment: attachment(seq, BigInt(Date.now()) * 1_000_000n, this.gid) });
        await q.finalize();
      },
    });
  }

  /**
   * Publica un mensaje ya serializado en CDR. Si el hash del tipo aún no se conoce, lo apunta y no envía.
   * Los envíos van en cola y salen en el mismo orden en que se pidieron: si dos /clock se adelantaran
   * entre sí, ROS vería saltos atrás en el tiempo y vaciaría su búfer de transformadas.
   */
  publish(topic: string, type: string, payload: Uint8Array, stampNs: bigint): Promise<boolean> {
    if (!this.session) return Promise.resolve(false);
    topic = this.nombre(topic);
    const hash = this.hashes.get(type);
    if (!hash) {
      this.pending.add(type);
      return Promise.resolve(false);
    }
    this.pending.delete(type);
    const seq = this.seq++;
    const job = this.queue.then(async () => {
      if (!this.session) return false;
      await this.announce('MP', topic, type, hash);
      // express: sin agrupar mensajes (por defecto Zenoh los junta y eso añade latencia en los lazos rápidos)
      await this.session.put(dataKey(this.domain, topic, type, hash), payload, { attachment: attachment(seq, stampNs, this.gid), express: true });
      this.stats.sent++;
      return true;
    });
    this.queue = job.catch(() => false);
    return job;
  }

  /**
   * Suscripción a la velocidad (p. ej. /cmd_vel), sea geometry_msgs/Twist o TwistStamped
   * (Nav2 usa una u otra según la versión y `enable_stamped_cmd_vel`). Acepta cualquier hash del tipo.
   */
  async onTwist(original: string, cb: (t: ReturnType<typeof decodeTwist>) => void) {
    if (!this.session) return;
    await this.suscribir(original, async (topic, vigente) => {
      if (!this.session) return;
      const base = `${this.domain}/${topic.replace(/^\/+/, '')}`;
      await this.session.declareSubscriber(`${base}/${TYPES.Twist}/*`, {
        handler: (s) => {
          if (!vigente()) return;
          this.stats.received++;
          cb(decodeTwist(s.payload().toBytes()));
        },
      });
      await this.session.declareSubscriber(`${base}/${TYPES.TwistStamped}/*`, {
        handler: (s) => {
          if (!vigente()) return;
          this.stats.received++;
          cb(decodeTwistStamped(s.payload().toBytes()));
        },
      });
      const hash = this.hashes.get(TYPES.Twist);
      if (hash) await this.announce('MS', topic, TYPES.Twist, hash);
    });
  }

  /** Suscripción genérica a un topic de un tipo (cualquier hash): recibe el CDR en bruto. */
  async subscribe(original: string, type: string, cb: (cdr: Uint8Array) => void) {
    if (!this.session) return;
    await this.suscribir(original, async (topic, vigente) => {
      await this.session?.declareSubscriber(`${this.domain}/${topic.replace(/^\/+/, '')}/${type}/*`, {
        handler: (s) => {
          if (!vigente()) return;
          this.stats.received++;
          cb(s.payload().toBytes());
        },
      });
    });
  }

  status(): BridgeStats {
    return { connected: !!this.session, hashes: this.hashes.size, ...this.stats, pending: [...this.pending] };
  }

  async close() {
    await this.session?.close();
    this.session = null;
  }
}
