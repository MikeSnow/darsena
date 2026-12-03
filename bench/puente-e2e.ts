// Hito 0: prueba de extremo a extremo navegador ↔ zenohd (remote-api) ↔ ROS 2 (rmw_zenoh).
// Requiere el puente arrancado (puente/arrancar.cmd) y el nodo ejemplos/eco.py.
// Mide la latencia ida y vuelta de un Twist (/darsena/ping → eco → /darsena/pong) y comprueba que ROS recibe /clock.
//   npx vite-node bench/puente-e2e.ts   (o: npx tsx bench/puente-e2e.ts)
import { urlPuente } from '../src/ros/url';
import { Config, Session } from '@eclipse-zenoh/zenoh-ts';
import { attachment, dataKey, parseLiveliness, TypeHashes } from '../src/ros/rmwZenoh';
import { decodeTwist, encodeClock, encodeTwist, toTime, TYPES } from '../src/ros/msgs';

const URL = process.env.DARSENA_WS ?? (await urlPuente());
const N = Number(process.env.N ?? 200);

const session = await Session.open(new Config(URL));
const hashes = new TypeHashes();
await session.liveliness().declareSubscriber('@ros2_lv/**', {
  history: true,
  handler: (s) => {
    const l = parseLiveliness(s.keyexpr().toString());
    if (l) hashes.learn(l);
  },
});
const until = async (cond: () => boolean, ms: number, what: string) => {
  const t0 = Date.now();
  while (!cond()) {
    if (Date.now() - t0 > ms) throw new Error(`tiempo agotado esperando ${what}`);
    await new Promise((r) => setTimeout(r, 50));
  }
};
await until(() => !!hashes.get(TYPES.Twist), 10000, 'el hash de Twist (¿está corriendo ejemplos/eco.py?)');
console.log(`hashes aprendidos: ${JSON.stringify(hashes.toJSON(), null, 1)}`);

const gid = new Uint8Array(16).fill(7);
let seq = 0n;
const pending = new Map<number, number>();
const rtts: number[] = [];
await session.declareSubscriber(`0/darsena/pong/${TYPES.Twist}/*`, {
  handler: (s) => {
    const id = decodeTwist(s.payload().toBytes()).linear[0];
    const t0 = pending.get(id);
    if (t0 !== undefined) {
      rtts.push(performance.now() - t0);
      pending.delete(id);
    }
  },
});
const pingKey = dataKey(0, '/darsena/ping', TYPES.Twist, hashes.get(TYPES.Twist)!);
await new Promise((r) => setTimeout(r, 500));
for (let i = 1; i <= N; i++) {
  pending.set(i, performance.now());
  await session.put(pingKey, encodeTwist({ linear: [i, 0, 0], angular: [0, 0, 0] }), { attachment: attachment(seq++, BigInt(Date.now()) * 1_000_000n, gid) });
  await new Promise((r) => setTimeout(r, 10));
}
await until(() => pending.size === 0, 3000, 'las respuestas').catch(() => undefined);

// /clock hacia ROS: el eco lo cuenta en su log
const clockHash = hashes.get(TYPES.Clock);
if (clockHash) for (let k = 0; k < 50; k++) await session.put(dataKey(0, '/clock', TYPES.Clock, clockHash), encodeClock(toTime(k * 0.02)), { attachment: attachment(seq++, BigInt(Date.now()) * 1_000_000n, gid) });

rtts.sort((a, b) => a - b);
const pct = (p: number) => rtts[Math.min(rtts.length - 1, Math.floor(p * rtts.length))];
console.log(`respuestas ${rtts.length}/${N} · ida y vuelta: mediana ${pct(0.5).toFixed(2)} ms · p95 ${pct(0.95).toFixed(2)} ms · máx ${rtts[rtts.length - 1].toFixed(2)} ms`);
console.log(`latencia de un sentido ≈ ${(pct(0.5) / 2).toFixed(2)} ms (objetivo < 20 ms) · /clock ${clockHash ? 'enviado (mira el log del eco)' : 'sin hash: el eco no está suscrito'}`);
await session.close();
process.exit(rtts.length === N && pct(0.95) / 2 < 20 ? 0 : 1);
