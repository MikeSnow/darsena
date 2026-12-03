// Ejecuta escenarios declarativos (hito 10): npm run escenario [-- escenarios/uno.json …] (sin argumentos, todos).
// Sale con 1 si alguno no cumple su criterio de éxito.
import '../modelos/lectorNode';
import { readdirSync, readFileSync } from 'node:fs';
import { join } from 'node:path';
import { correrEscenario, type Escenario } from './escenario';

const ficheros = process.argv.slice(2).filter((a) => a.endsWith('.json'));
const lista = ficheros.length ? ficheros : readdirSync('escenarios').filter((f) => f.endsWith('.json')).map((f) => join('escenarios', f));
let fallos = 0;
for (const f of lista) {
  const e = JSON.parse(readFileSync(f, 'utf8')) as Escenario;
  const t0 = performance.now();
  const r = await correrEscenario(e);
  if (!r.ok) fallos++;
  console.log(`${r.ok ? '✓' : '✗'} ${e.nombre} · ${r.motivo} · ${((performance.now() - t0) / 1000).toFixed(1)} s`);
}
console.log(`${lista.length - fallos}/${lista.length} escenarios cumplen`);
process.exit(fallos ? 1 : 0);
