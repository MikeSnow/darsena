// Informe HTML de una campaña Monte Carlo (hito 8): cifras principales, histogramas de una serie con tooltip, los
// casos que fallan (con el comando para repetirlos) y la tabla de todos los episodios. Un solo fichero, sin
// dependencias, para abrirlo en el navegador de este ordenador.
import type { ResultadoEpisodio } from './episodio';

const esc = (s: string) => s.replace(/[&<>"]/g, (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;' })[c]!);
const num = (x: number, d = 2) => x.toLocaleString('es-ES', { minimumFractionDigits: d, maximumFractionDigits: d });

function cuantil(xs: number[], q: number) {
  if (!xs.length) return NaN;
  const s = [...xs].sort((a, b) => a - b);
  return s[Math.min(s.length - 1, Math.floor(q * s.length))];
}

/** Histograma de una serie en SVG: barras finas con extremo redondeado, eje recesivo, tooltip por barra. */
function histograma(titulo: string, unidad: string, xs: number[], bins = 20): string {
  if (!xs.length) return `<figure class="fig"><figcaption>${esc(titulo)}</figcaption><p class="nota">Sin datos.</p></figure>`;
  const min = Math.min(...xs);
  const max = Math.max(...xs);
  const ancho = (max - min || 1) / bins;
  const cuentas = new Array(bins).fill(0);
  for (const x of xs) cuentas[Math.min(bins - 1, Math.floor((x - min) / ancho))]++;
  const W = 420;
  const H = 160;
  const ml = 34;
  const mb = 26;
  const top = Math.max(...cuentas);
  const bw = (W - ml) / bins;
  const y = (c: number) => H - mb - (c / top) * (H - mb - 8);
  const barras = cuentas
    .map((c, i) => {
      const x0 = ml + i * bw + 1; // 2 px de separación entre barras
      const a = min + i * ancho;
      const h = H - mb - y(c);
      const r = Math.min(4, h / 2, (bw - 2) / 2);
      const d = c
        ? `M${x0},${H - mb} V${y(c) + r} Q${x0},${y(c)} ${x0 + r},${y(c)} H${x0 + bw - 2 - r} Q${x0 + bw - 2},${y(c)} ${x0 + bw - 2},${y(c) + r} V${H - mb} Z`
        : '';
      const tip = `${num(a)}–${num(a + ancho)} ${unidad}: ${c} episodio${c === 1 ? '' : 's'}`;
      // zona de hover más grande que la barra (toda la columna)
      return `<g class="bin" data-tip="${esc(tip)}"><rect x="${x0 - 1}" y="0" width="${bw}" height="${H - mb}" fill="transparent"/>${d ? `<path d="${d}" class="barra"/>` : ''}</g>`;
    })
    .join('');
  const ticks = [0, 0.5, 1].map((f) => `<text x="${ml + f * (W - ml)}" y="${H - 8}" class="eje" text-anchor="${f === 0 ? 'start' : f === 1 ? 'end' : 'middle'}">${num(min + f * (max - min))}</text>`).join('');
  return `<figure class="fig"><figcaption>${esc(titulo)} <span class="nota">[${esc(unidad)}] · n = ${xs.length} · mediana ${num(cuantil(xs, 0.5))} · p95 ${num(cuantil(xs, 0.95))}</span></figcaption>
<svg viewBox="0 0 ${W} ${H}" role="img" aria-label="${esc(titulo)}"><line x1="${ml}" x2="${W}" y1="${H - mb}" y2="${H - mb}" class="base"/>
<text x="${ml - 6}" y="${y(top) + 4}" class="eje" text-anchor="end">${top}</text>${barras}${ticks}</svg></figure>`;
}

export function informeHtml(r: ResultadoEpisodio[], meta: { escena: string; fecha: string; segundos: number; hilos: number; limite: number }): string {
  const ok = r.filter((x) => x.acoplado);
  const mal = r.filter((x) => !x.acoplado);
  const tasa = r.length ? ok.length / r.length : 0;
  const repetir = (x: ResultadoEpisodio) => `npm run montecarlo -- --escena ${x.escena} --semilla ${x.semilla} --n 1 --limite ${meta.limite}`;
  const filas = (xs: ResultadoEpisodio[]) =>
    xs
      .map(
        (x) =>
          `<tr><td>${x.semilla}</td><td>${x.acoplado ? '✓ acoplado' : x.inestable ? '✗ física inestable (choque muy rápido)' : `✗ ${x.fase === 1 ? 'sin llegar al punto de espera' : 'sin entrar en el puerto'}`}</td><td>${num(x.t, 1)}</td><td>${num(x.dv, 3)}</td><td>${num(x.distancia * 100, 1)}</td><td>${num(x.vRel * 100, 1)}</td><td class="mundo">${esc(
            Object.entries(x.mundo)
              .filter(([k]) => !k.startsWith('empuje_'))
              .map(([k, v]) => `${k} ${num(v, 3)}`)
              .join(' · '),
          )}</td></tr>`,
      )
      .join('');
  const cab = '<tr><th>Semilla</th><th>Resultado</th><th>t [s]</th><th>Δv [m/s]</th><th>Distancia final [cm]</th><th>v relativa [cm/s]</th><th>Mundo</th></tr>';
  return `<!doctype html><html lang="es"><head><meta charset="utf-8"><title>Monte Carlo · ${esc(meta.escena)} · Dársena</title>
<style>
.viz-root{color-scheme:light;--surface-1:#ffffff;--surface-2:#f5f5f4;--text-primary:#191919;--text-secondary:#666666;--grid:#e3e3e3;--series-1:#257de0}
@media (prefers-color-scheme: dark){.viz-root{color-scheme:dark;--surface-1:#191919;--surface-2:#222222;--text-primary:#efefef;--text-secondary:#9c9c9c;--grid:#3a3a3a;--series-1:#338ced}}
body{margin:0}
.viz-root{background:var(--surface-1);color:var(--text-primary);font:14px/1.45 system-ui,sans-serif;padding:24px;min-height:100vh}
h1{font-size:20px;margin:0 0 4px}h2{font-size:15px;margin:28px 0 8px}
.nota{color:var(--text-secondary);font-weight:400;font-size:12px}
.tiles{display:flex;gap:12px;flex-wrap:wrap;margin:16px 0}
.tile{background:var(--surface-2);border-radius:10px;padding:12px 16px;min-width:150px}
.tile b{display:block;font-size:26px;font-variant-numeric:tabular-nums}
.figs{display:flex;flex-wrap:wrap;gap:16px}
.fig{margin:0;background:var(--surface-2);border-radius:10px;padding:12px;width:440px}
figcaption{font-weight:600;margin-bottom:6px}
svg{width:100%;height:auto;overflow:visible}
.barra{fill:var(--series-1)}.bin:hover .barra{opacity:.75}
.base{stroke:var(--grid);stroke-width:1}.eje{fill:var(--text-secondary);font-size:10px}
table{border-collapse:collapse;font-size:12px;font-variant-numeric:tabular-nums}
th,td{text-align:left;padding:4px 8px;border-bottom:1px solid var(--grid)}td.mundo{color:var(--text-secondary)}
code{background:var(--surface-2);padding:1px 4px;border-radius:4px}
#tip{position:fixed;pointer-events:none;background:var(--text-primary);color:var(--surface-1);padding:4px 8px;border-radius:6px;font-size:12px;display:none}
</style></head><body><div class="viz-root">
<h1>Monte Carlo de acople · ${esc(meta.escena)}</h1>
<div class="nota">${esc(meta.fecha)} · ${r.length} episodios aleatorizados (masa, empuje de cada válvula, arrastre, ruido y retardo de la cámara, posición inicial) · límite ${meta.limite} s simulados · ${num(meta.segundos, 1)} s de pared con ${meta.hilos} hilos. Cada episodio se repite exactamente con su semilla.</div>
<div class="tiles">
<div class="tile">Acoplan<b>${num(tasa * 100, 1)} %</b><span class="nota">${ok.length} de ${r.length}</span></div>
<div class="tile">Tiempo hasta acoplar<b>${num(cuantil(ok.map((x) => x.t), 0.5), 1)} s</b><span class="nota">mediana · p95 ${num(cuantil(ok.map((x) => x.t), 0.95), 1)} s</span></div>
<div class="tile">Δv<b>${num(cuantil(ok.map((x) => x.dv), 0.5), 2)} m/s</b><span class="nota">mediana · p95 ${num(cuantil(ok.map((x) => x.dv), 0.95), 2)} m/s</span></div>
<div class="tile">v relativa al acoplar<b>${num(cuantil(ok.map((x) => x.vRel * 100), 0.5), 1)} cm/s</b><span class="nota">mediana · máx. ${num(Math.max(0, ...ok.map((x) => x.vRel * 100)), 1)} cm/s</span></div>
</div>
<div class="figs">
${histograma('Tiempo hasta acoplar', 's', ok.map((x) => x.t))}
${histograma('Δv gastado (episodios que acoplan)', 'm/s', ok.map((x) => x.dv))}
${histograma('Velocidad relativa al acoplar', 'cm/s', ok.map((x) => x.vRel * 100))}
${histograma('Distancia final de los que no acoplan', 'cm', mal.map((x) => x.distancia * 100))}
</div>
<h2>Casos que fallan (${mal.length})</h2>
${mal.length ? `<p class="nota">Para repetir uno: <code>${esc(repetir(mal[0]))}</code> (cambia la semilla).</p><table>${cab}${filas(mal)}</table>` : '<p class="nota">Ninguno.</p>'}
<h2>Todos los episodios</h2>
<details><summary class="nota">Tabla completa (${r.length})</summary><table>${cab}${filas(r)}</table></details>
<div id="tip"></div>
<script>
const tip=document.getElementById('tip');
document.querySelectorAll('.bin').forEach(b=>{b.addEventListener('mousemove',e=>{tip.textContent=b.dataset.tip;tip.style.display='block';tip.style.left=(e.clientX+12)+'px';tip.style.top=(e.clientY-28)+'px'});b.addEventListener('mouseleave',()=>tip.style.display='none')});
</script></div></body></html>`;
}
