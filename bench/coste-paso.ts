// Coste de pared de cada paso (física + sensores) por escena: qué pasos son caros y cuánto (hito 6).
//   npm run bench:paso
import { SimRunner, SCENES } from '../src/core/runner';
import { Histograma } from '../src/tiempo/jitter';

for (const escena of Object.keys(SCENES)) {
  const r = await SimRunner.create(escena, 1);
  r.ros = { publish: async () => true }; // con publicación (codifica CDR) pero sin red
  const h = new Histograma(0.001, 100);
  for (let k = 0; k < 500; k++) r.step(1);
  for (let k = 0; k < 5000; k++) {
    const t = performance.now();
    r.step(1);
    h.añadir(performance.now() - t);
  }
  const s = h.resumen();
  console.log(`${escena.padEnd(12)} paso p50 ${s.p50.toFixed(3)} · p99 ${s.p99.toFixed(3)} · máx ${s.max.toFixed(3)} · medio ${s.media.toFixed(3)} ms`);
  r.dispose();
}
process.exit(0);
