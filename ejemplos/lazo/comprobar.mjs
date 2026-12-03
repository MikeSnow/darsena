// Comprueba el informe del lazo de 1 kHz (hito 6): sin mensajes perdidos y latencia p99 < 3 ms.
//   node ejemplos/lazo/comprobar.mjs informe.json
import { readFileSync } from 'node:fs';

const r = JSON.parse(readFileSync(process.argv[2], 'utf8'));
const l = r.lazo;
const b = r.bucle;
console.log(`lazo: ${l.respondidos}/${l.enviados} respondidos · perdidos ${l.perdidos} · latencia p50 ${l.latencia.p50.toFixed(2)} ms, p99 ${l.latencia.p99.toFixed(2)} ms, máx ${l.latencia.max.toFixed(2)} ms`);
console.log(`bucle: RTF ${b.rtf.toFixed(3)} · jitter del paso p50 ${b.jitterTotal.p50.toFixed(2)} ms, p99 ${b.jitterTotal.p99.toFixed(2)} ms, máx ${b.jitterTotal.max.toFixed(2)} ms · resincronizaciones ${b.resincronizaciones}`);
const fallos = [];
if (l.respondidos < 50000) fallos.push(`solo ${l.respondidos} mandos respondidos (se esperaban ≥ 50 000: 60 s a 1 kHz)`);
if (l.perdidos > 0) fallos.push(`${l.perdidos} mandos perdidos`);
if (l.latencia.p99 >= 3) fallos.push(`latencia p99 ${l.latencia.p99.toFixed(2)} ms ≥ 3 ms`);
if (fallos.length) {
  console.log(`✗ ${fallos.join(' · ')}`);
  process.exit(1);
}
console.log('✓ lazo de 1 kHz sin pérdidas y con latencia p99 < 3 ms');
