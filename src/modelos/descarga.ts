// Descarga de modelos de terceros (hito 12) a la caché local, fijados al commit de su ficha.
import { existsSync, mkdirSync, readFileSync, writeFileSync } from 'node:fs';
import { dirname, join } from 'node:path';
import { carpetaModelo, Ficha } from './biblioteca';

export const leerFichaDisco = (id: string) => JSON.parse(readFileSync(join('modelos', id, 'modelo.json'), 'utf8')) as Ficha;
export const guardarFicha = (f: Ficha) => writeFileSync(join('modelos', f.id, 'modelo.json'), JSON.stringify(f, null, 2) + '\n');

/** Ficheros de una carpeta de GitHub en un commit (recursivo), con la API pública. */
async function listarGithub(repo: string, carpeta: string, commit: string): Promise<string[]> {
  const r = await fetch(`https://api.github.com/repos/${repo}/contents/${carpeta}?ref=${commit}`, { headers: { 'User-Agent': 'darsena' } });
  if (!r.ok) throw new Error(`GitHub ${r.status} al listar ${carpeta}`);
  const out: string[] = [];
  for (const e of (await r.json()) as { type: string; path: string }[]) {
    if (e.type === 'dir') out.push(...(await listarGithub(repo, e.path, commit)));
    else out.push(e.path);
  }
  return out;
}

export async function descargar(f: Ficha) {
  if (f.origen.tipo !== 'menagerie' && f.origen.tipo !== 'github') return console.log(`${f.id}: propio, no hay nada que descargar`);
  const { carpeta, commit } = f.origen;
  const repo = f.origen.tipo === 'github' ? f.origen.repo : 'google-deepmind/mujoco_menagerie';
  const solo = f.origen.tipo === 'github' ? f.origen.solo : undefined;
  // con la lista de ficheros de la ficha (la de la primera descarga), directamente de raw.githubusercontent.com: la
  // API de GitHub sin autenticar tiene un límite de 60 peticiones por hora (compartido en los runners de la CI)
  const conocidos = f.ficheros.length ? [...f.ficheros, ...(f.origen.tipo === 'menagerie' ? ['LICENSE'] : [])] : null;
  const todos = solo ?? conocidos ?? (await listarGithub(repo, carpeta, commit)).map((p) => p.slice(carpeta.length + 1));
  // fuera las imágenes de presentación y la documentación (no las texturas de assets/)
  const utiles = todos.filter((p) => !/^[^/]+\.(png|jpg|gif|md)$/i.test(p) || /^LICENSE/i.test(p));
  const dir = carpetaModelo(f);
  for (const p of utiles) {
    const destino = join(dir, p);
    if (existsSync(destino)) continue;
    mkdirSync(dirname(destino), { recursive: true });
    const r = await fetch(`https://raw.githubusercontent.com/${repo}/${commit}/${carpeta}/${p}`);
    if (!r.ok) throw new Error(`no se puede bajar ${p} (${r.status})`);
    writeFileSync(destino, new Uint8Array(await r.arrayBuffer()));
  }
  f.ficheros = utiles.filter((p) => !/^LICENSE/i.test(p)).sort();
  guardarFicha(f);
  console.log(`${f.id}: ${utiles.length} ficheros en ${dir} (licencia: ${f.licencia})`);
}


/** Descarga el modelo si su caché no está completa (para los tests y la CI). */
export async function asegurarModelo(id: string) {
  const f = leerFichaDisco(id);
  if (f.origen.tipo === 'propio') return;
  if (f.ficheros.length && f.ficheros.every((p) => existsSync(join(carpetaModelo(f), p)))) return;
  await descargar(f);
}
