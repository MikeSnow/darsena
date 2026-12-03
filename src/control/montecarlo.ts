// Campaña Monte Carlo de acople (hito 8): N episodios aleatorizados en paralelo (worker_threads) e informe HTML.
//   npm run montecarlo -- --escena mesa_rpo --n 500 [--hilos 16] [--limite 120] [--semilla 1] [--sin-aleatorizar]
// Episodio i → semilla (semilla + i): cualquier caso del informe se repite con --semilla <s> --n 1.
import { mkdirSync, writeFileSync } from 'node:fs';
import { availableParallelism } from 'node:os';
import { fileURLToPath } from 'node:url';
import { isMainThread, parentPort, Worker, workerData } from 'node:worker_threads';
import { correrEpisodio, ResultadoEpisodio } from './episodio';
import { informeHtml } from './informe';

interface Encargo {
  escena: string;
  semillas: number[];
  limite: number;
  aleatorizar: boolean;
}

if (!isMainThread) {
  const e = workerData as Encargo;
  for (const semilla of e.semillas) {
    const r = await correrEpisodio({ escena: e.escena, semilla, limite: e.limite, rangos: e.aleatorizar ? undefined : null });
    parentPort!.postMessage(r);
  }
  process.exit(0);
}

const arg = (n: string, def: string) => {
  const i = process.argv.indexOf(`--${n}`);
  return i > 0 ? process.argv[i + 1] : def;
};
const escena = arg('escena', 'mesa_rpo');
const n = Number(arg('n', '100'));
const semilla0 = Number(arg('semilla', '1'));
const limite = Number(arg('limite', escena === 'mesa_rpo' ? '60' : '180'));
const hilos = Math.min(n, Number(arg('hilos', String(Math.max(1, availableParallelism() - 2)))));
const aleatorizar = !process.argv.includes('--sin-aleatorizar');

const t0 = performance.now();
const resultados: ResultadoEpisodio[] = [];
const semillas = Array.from({ length: n }, (_, i) => semilla0 + i);
await Promise.all(
  Array.from({ length: hilos }, (_, h) => {
    const encargo: Encargo = { escena, semillas: semillas.filter((_, i) => i % hilos === h), limite, aleatorizar };
    return new Promise<void>((ok, mal) => {
      const w = new Worker(fileURLToPath(import.meta.url), { workerData: encargo });
      w.on('message', (r: ResultadoEpisodio) => {
        resultados.push(r);
        if (resultados.length % Math.max(1, Math.round(n / 10)) === 0) console.log(`${resultados.length}/${n} episodios`);
      });
      w.on('error', mal);
      w.on('exit', () => ok());
    });
  }),
);
resultados.sort((a, b) => a.semilla - b.semilla);
const segundos = (performance.now() - t0) / 1000;
const ok = resultados.filter((r) => r.acoplado);
console.log(`${escena}: acoplan ${ok.length}/${n} (${((100 * ok.length) / n).toFixed(1)} %) · ${segundos.toFixed(1)} s con ${hilos} hilos`);
for (const r of resultados.filter((x) => !x.acoplado).slice(0, 10)) console.log(`  ✗ semilla ${r.semilla}: ${r.inestable ? 'física inestable' : `fase ${r.fase}`}, distancia ${(r.distancia * 100).toFixed(1)} cm`);
if (n === 1) console.log(JSON.stringify(resultados[0], null, 2));
const fecha = new Date().toISOString().slice(0, 19).replace(/[:T]/g, '-');
mkdirSync('bench/montecarlo', { recursive: true });
const base = `bench/montecarlo/${escena}-${fecha}`;
writeFileSync(`${base}.json`, JSON.stringify(resultados, null, 1));
writeFileSync(`${base}.html`, informeHtml(resultados, { escena, fecha, segundos, hilos, limite }));
console.log(`informe: ${base}.html`);
