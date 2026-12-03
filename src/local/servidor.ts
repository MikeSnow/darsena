// Dársena local: sirve la web compilada (dist/) con aislamiento de origen cruzado (COOP/COEP), que GitHub Pages
// no permite y que hace falta para SharedArrayBuffer, Atomics.wait (el bucle preciso) y MuJoCo multihilo.
// Además, una pequeña API para ver y arrancar el puente ROS desde la página.
//   npm run local [-- --puerto 5190 --sin-navegador]
import { createServer, IncomingMessage, ServerResponse } from 'node:http';
import { appendFile, readdir, readFile, stat } from 'node:fs/promises';
import { spawn, execFile } from 'node:child_process';
import { extname, join, normalize, resolve } from 'node:path';
import { puertoAbierto as puertoAbiertoEn, urlPuente } from '../ros/url';

const arg = (name: string, def: string) => {
  const i = process.argv.indexOf(`--${name}`);
  return i > 0 ? process.argv[i + 1] : def;
};
// 5190: lejos de los puertos habituales de Vite (5173…), que otros proyectos pueden estar usando
const PUERTO = Number(arg('puerto', '5190'));
const RAIZ = resolve(arg('raiz', 'dist'));
const DISTRO = 'Ubuntu-24.04';

const TIPOS: Record<string, string> = {
  '.html': 'text/html; charset=utf-8',
  '.js': 'text/javascript; charset=utf-8',
  '.mjs': 'text/javascript; charset=utf-8',
  '.css': 'text/css; charset=utf-8',
  '.wasm': 'application/wasm',
  '.json': 'application/json',
  '.svg': 'image/svg+xml',
  '.png': 'image/png',
  '.ico': 'image/x-icon',
  '.urdf': 'application/xml',
  '.xml': 'application/xml',
  '.stl': 'model/stl',
  '.glb': 'model/gltf-binary',
  '.gltf': 'model/gltf+json',
};

/** Cabeceras que hacen la página «aislada» (crossOriginIsolated): sin ellas no hay SharedArrayBuffer. */
const AISLAMIENTO = {
  'Cross-Origin-Opener-Policy': 'same-origin',
  'Cross-Origin-Embedder-Policy': 'require-corp',
  'Cross-Origin-Resource-Policy': 'same-origin',
};

function wsl(cmd: string, ms = 8000): Promise<string> {
  return new Promise((ok) => {
    execFile('wsl', ['-d', DISTRO, '--', 'bash', '-c', cmd], { timeout: ms, windowsHide: true }, (_e, out) => ok(String(out ?? '')));
  });
}

let nodos: { t: number; lista: string[] } = { t: 0, lista: [] };
async function nodosRos(): Promise<string[]> {
  if (Date.now() - nodos.t < 5000) return nodos.lista;
  const out = await wsl('set +u; source /opt/ros/jazzy/setup.bash; export RMW_IMPLEMENTATION=rmw_zenoh_cpp; timeout 4 ros2 node list 2>/dev/null');
  nodos = { t: Date.now(), lista: out.split('\n').map((l) => l.trim()).filter(Boolean) };
  return nodos.lista;
}

let urlCache: { t: number; url: string } = { t: 0, url: 'ws://localhost:10000' };
async function estado() {
  if (Date.now() - urlCache.t > 10000) urlCache = { t: Date.now(), url: await urlPuente() };
  const host = new URL(urlCache.url).hostname.replace('localhost', '127.0.0.1');
  const puente = await puertoAbiertoEn(host, 10000);
  // la URL del puente que responde (localhost o la IP de WSL): la página la usa al conectar
  return { local: true, puente, router: puente, wsUrl: urlCache.url, puertoWeb: PUERTO, plataforma: process.platform };
}

let arrancando = false;
function arrancarPuente() {
  if (arrancando) return;
  arrancando = true;
  // ventana minimizada aparte, como puente\arrancar.cmd: sigue vivo aunque se cierre este servidor
  spawn('cmd', ['/c', 'start', '"Darsena - puente"', '/min', 'wsl', '-d', DISTRO, '--', 'bash', 'puente/arrancar_wsl.sh'], { detached: true, stdio: 'ignore', windowsHide: true }).unref();
  setTimeout(() => (arrancando = false), 15000);
}

const json = (res: ServerResponse, cuerpo: unknown, codigo = 200) => {
  res.writeHead(codigo, { 'Content-Type': 'application/json', 'Cache-Control': 'no-store', ...AISLAMIENTO });
  res.end(JSON.stringify(cuerpo));
};

async function api(req: IncomingMessage, res: ServerResponse, ruta: string) {
  if (ruta === '/api/estado') return json(res, await estado());
  if (ruta === '/api/ros/nodos') return json(res, { nodos: await nodosRos() });
  if (ruta === '/api/modelos') {
    // fichas de la biblioteca (para el selector de escenas y el gestor)
    const dir = resolve('modelos');
    const ids = (await readdir(dir).catch(() => [] as string[])).filter((d) => !d.startsWith('.'));
    const fichas = [];
    for (const id of ids) {
      const t = await readFile(join(dir, id, 'modelo.json'), 'utf8').catch(() => null);
      if (t) fichas.push(JSON.parse(t));
    }
    return json(res, fichas);
  }
  if (ruta === '/api/puente/arrancar' && req.method === 'POST') {
    if (process.platform !== 'win32') return json(res, { error: 'solo en Windows con WSL' }, 400);
    if ((await estado()).puente) return json(res, { ya: true });
    arrancarPuente();
    return json(res, { arrancando: true });
  }
  if (ruta === '/api/informe' && req.method === 'POST') {
    // medidas que manda la página (?medir=…, ?bench=hilos): se apuntan sin depurador conectado al navegador
    let cuerpo = '';
    for await (const trozo of req) cuerpo += trozo;
    const linea = JSON.stringify({ fecha: new Date().toISOString(), ...JSON.parse(cuerpo) });
    console.log(`informe: ${linea}`);
    await appendFile(resolve('bench/.informes.jsonl'), `${linea}\n`);
    return json(res, { ok: true });
  }
  return json(res, { error: 'no existe' }, 404);
}

const atender = async (req: IncomingMessage, res: ServerResponse) => {
  try {
    const url = new URL(req.url ?? '/', `http://localhost:${PUERTO}`);
    const ruta = decodeURIComponent(url.pathname);
    // solo desde este ordenador: la API arranca procesos
    if (!['127.0.0.1', '::1', '::ffff:127.0.0.1'].includes(req.socket.remoteAddress ?? '')) {
      res.writeHead(403).end();
      return;
    }
    if (ruta.startsWith('/api/')) return await api(req, res, ruta);
    // la biblioteca de modelos (fichas y ficheros, también los de la caché), el catálogo de sensores y los
    // contratos de los drivers se sirven desde el repo
    const raiz = /^\/(modelos|sensores|contratos)\//.test(ruta) ? resolve('.') : RAIZ;
    let fichero = normalize(join(raiz, ruta));
    if (!fichero.startsWith(raiz)) {
      res.writeHead(403).end();
      return;
    }
    if ((await stat(fichero).catch(() => null))?.isDirectory()) fichero = join(fichero, 'index.html');
    const datos = await readFile(fichero).catch(() => null);
    if (!datos) {
      res.writeHead(404, AISLAMIENTO).end('no encontrado');
      return;
    }
    res.writeHead(200, { 'Content-Type': TIPOS[extname(fichero).toLowerCase()] ?? 'application/octet-stream', 'Cache-Control': 'no-cache', ...AISLAMIENTO });
    res.end(datos);
  } catch (e) {
    res.writeHead(500).end(String(e));
  }
};

/**
 * Escucha en 127.0.0.1 y en ::1: el navegador puede resolver «localhost» a cualquiera de las dos, y si otro
 * programa ocupa una de ellas en el mismo puerto, la página acabaría en ese otro programa.
 */
function escuchar(host: string): Promise<void> {
  return new Promise((ok, mal) => {
    const s = createServer((req, res) => void atender(req, res));
    s.once('error', mal);
    s.listen(PUERTO, host, () => ok());
  });
}
try {
  await escuchar('127.0.0.1');
  await escuchar('::1').catch((e: NodeJS.ErrnoException) => {
    if (e.code !== 'EADDRNOTAVAIL') throw e; // sin IPv6: basta con IPv4
  });
} catch (e) {
  const err = e as NodeJS.ErrnoException;
  console.error(err.code === 'EADDRINUSE' ? `✗ el puerto ${PUERTO} ya lo usa otro programa: prueba con --puerto <otro>` : `✗ ${err.message}`);
  process.exit(1);
}
const dir = `http://localhost:${PUERTO}/`;
console.log(`Dársena local en ${dir} (aislada: SharedArrayBuffer y bucle preciso)`);
console.log('Ctrl+C para parar. El puente ROS se puede arrancar desde la página.');
if (!process.argv.includes('--sin-navegador') && process.platform === 'win32') spawn('cmd', ['/c', 'start', '', dir], { detached: true, stdio: 'ignore' }).unref();
