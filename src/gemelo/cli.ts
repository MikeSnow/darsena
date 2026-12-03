// Gemelo digital (hito 11): ajusta la simulación de la mesa a un robot a partir de sus ensayos.
//   npm run gemelo -- --semilla 8                     ensayos simulados (Dársena hace de robot con un mundo aleatorizado)
//   npm run gemelo -- identificacion.json validacion.json    ensayos grabados en la mesa real (formato de ensayo.ts)
// Escribe bench/gemelo/parametros.json (para `npm run headless -- --escena mesa_rpo --parametros …`) y compara la
// simulación nominal y la ajustada con la validación (un pulso y 10 s de deriva libre).
import { mkdirSync, readFileSync, writeFileSync } from 'node:fs';
import { ajustar, reproducir } from './ajuste';
import { Ensayo, ensayoSimulado } from './ensayo';

const arg = (n: string) => {
  const i = process.argv.indexOf(`--${n}`);
  return i > 0 ? process.argv[i + 1] : null;
};
const ficheros = process.argv.slice(2).filter((a) => a.endsWith('.json'));
const semilla = Number(arg('semilla') ?? 8);
const [ident, valid]: Ensayo[] = ficheros.length
  ? ficheros.map((f) => JSON.parse(readFileSync(f, 'utf8')) as Ensayo)
  : [await ensayoSimulado(semilla), await ensayoSimulado(semilla, 'validacion')];
const p = ajustar(ident);
console.log(`ensayo de identificación (${ident.fuente}): ${ident.poses.length} poses, ${ident.ordenes.length} órdenes`);
for (const [par, x] of Object.entries(p.pares)) console.log(`  par ${par}: ${x.a.toFixed(4)} m/s² ± ${(x.sigma || 0).toFixed(4)} (${x.n} pulsos)`);
console.log(`  arrastre: ${p.arrastre ? `${p.arrastre.d.toFixed(4)} 1/s ± ${p.arrastre.sigma.toFixed(4)}` : 'no identificable con este ensayo (deriva corta o arrastre pequeño)'}`);
if (valid) {
  const fin = (x: { t: number; error: number }[]) => x[x.length - 1];
  const nom = fin(await reproducir(valid, null));
  const aj = fin(await reproducir(valid, p));
  console.log(`validación (${valid.fuente}), a los ${nom.t.toFixed(1)} s: simulación nominal ${(nom.error * 100).toFixed(1)} cm · ajustada ${(aj.error * 100).toFixed(1)} cm`);
}
mkdirSync('bench/gemelo', { recursive: true });
writeFileSync('bench/gemelo/parametros.json', JSON.stringify(p, null, 2));
console.log('parámetros: bench/gemelo/parametros.json');
