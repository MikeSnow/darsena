// Dársena local: sirve la web compilada (dist/) con aislamiento de origen cruzado (COOP/COEP), que GitHub Pages
// no permite y que hace falta para SharedArrayBuffer, Atomics.wait (el bucle preciso) y MuJoCo multihilo.
// Además, una pequeña API para ver y arrancar el puente ROS desde la página.
//   npm run local [-- --puerto 5190 --sin-navegador --gpu-integrada]
import { createServer, IncomingMessage, ServerResponse } from 'node:http';
import { appendFile, mkdir, mkdtemp, readdir, readFile, rm, stat, writeFile } from 'node:fs/promises';
import { tmpdir } from 'node:os';
import { añadir } from '../modelos/anadir';
import { asegurarModelo } from '../modelos/descarga';
import '../modelos/lectorNode';
import { validarEscenario } from '../escenarios/escenario';
import { correrEscenario } from '../control/escenario';
import { spawn, execFile } from 'node:child_process';
import { dirname, extname, join, normalize, resolve } from 'node:path';
import { puertoAbierto as puertoAbiertoEn, urlPuente } from '../ros/url';

const arg = (name: string, def: string) => {
  const i = process.argv.indexOf(`--${name}`);
  return i > 0 ? process.argv[i + 1] : def;
};
// 5190: lejos de los puertos habituales de Vite (5173…), que otros proyectos pueden estar usando
const PUERTO = Number(arg('puerto', '5190'));
const RAIZ = resolve(arg('raiz', 'dist'));
// la distribución de WSL con ROS 2 (la que instala puente/instalar_wsl.sh); otra con DARSENA_WSL=<nombre>
const DISTRO = process.env.DARSENA_WSL || 'Ubuntu-24.04';

/**
 * Modelos de terceros (Menagerie…): no van en el repo; la primera vez que la página pide un fichero suyo se descarga
 * el modelo entero a modelos/.cache (fijado al commit de su ficha). Una descarga por modelo aunque lleguen muchas
 * peticiones a la vez.
 */
const descargas = new Map<string, Promise<void>>();
function modeloDescargado(id: string): Promise<void> {
  let d = descargas.get(id);
  if (!d) {
    console.log(`descargando el modelo «${id}» (solo la primera vez)…`);
    d = asegurarModelo(id).then(
      () => console.log(`modelo «${id}» listo`),
      (e) => {
        descargas.delete(id);
        throw e;
      },
    );
    descargas.set(id, d);
  }
  return d;
}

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
  if (ruta === '/api/modelos/anadir' && req.method === 'POST') {
    // modelo propio soltado en la página (hito 17): sus ficheros (carpeta o URDF/xacro/SDF/MJCF con mallas) a una
    // carpeta temporal y `añadir`, como `npm run modelo -- añadir`
    const trozos: Buffer[] = [];
    let total = 0;
    for await (const t of req) {
      total += (t as Buffer).length;
      if (total > 200 * 1024 * 1024) return json(res, { error: 'más de 200 MB' }, 413);
      trozos.push(t as Buffer);
    }
    let cuerpo: { nombre?: string; ficheros?: { ruta: string; datos: string }[] };
    try {
      cuerpo = JSON.parse(Buffer.concat(trozos).toString('utf8'));
    } catch {
      return json(res, { error: 'no es JSON válido' }, 400);
    }
    const id = String(cuerpo.nombre ?? '').toLowerCase().replace(/\.(urdf\.xacro|xacro|urdf|sdf|xml)$/i, '').replace(/[^a-z0-9_]/g, '_').replace(/^_+|_+$/g, '');
    if (!id || !cuerpo.ficheros?.length) return json(res, { error: 'faltan el nombre o los ficheros' }, 400);
    const base = await mkdtemp(join(tmpdir(), 'darsena-modelo-'));
    const carpeta = join(base, id);
    try {
      for (const f of cuerpo.ficheros) {
        const destino = resolve(carpeta, f.ruta);
        if (!destino.startsWith(carpeta)) return json(res, { error: `ruta no válida: ${f.ruta}` }, 400);
        await mkdir(dirname(destino), { recursive: true });
        await writeFile(destino, Buffer.from(f.datos, 'base64'));
      }
      const r = await añadir(carpeta, { id });
      return json(res, { ficha: r.ficha, articulaciones: r.articulaciones, actuadores: r.actuadores });
    } catch (e) {
      return json(res, { error: String((e as Error).message ?? e) }, 400);
    } finally {
      await rm(base, { recursive: true, force: true });
    }
  }
  if (ruta === '/api/modelos/desde-topic' && req.method === 'POST') {
    // un robot de ROS (robot_state_publisher): su URDF del topic y sus mallas package:// (en WSL), a la biblioteca
    if (process.platform !== 'win32') return json(res, { error: 'solo en Windows con WSL' }, 400);
    let texto = '';
    for await (const t of req) texto += t;
    const topic = String((JSON.parse(texto || '{}') as { topic?: string }).topic ?? '/robot_description');
    if (!/^\/[A-Za-z0-9_/]+$/.test(topic)) return json(res, { error: 'topic no válido' }, 400);
    const carpeta = `/tmp/darsena-urdf/${Date.now().toString(36)}`;
    const script = await wsl(`wslpath -a '${resolve('src/tools/robot_description.py').split('\\').join('/')}'`);
    const salida = await new Promise<{ out: string; err: string }>((ok) =>
      execFile('wsl', ['-d', DISTRO, '--', 'bash', '-c', `set +u; source /opt/ros/jazzy/setup.bash; export RMW_IMPLEMENTATION=rmw_zenoh_cpp; python3 '${script.trim()}' '${topic}' '${carpeta}'`], { timeout: 30000, windowsHide: true }, (_e, out, err) => ok({ out: String(out ?? ''), err: String(err ?? '') })),
    );
    const nombre = salida.out.trim().split('\n').pop() ?? '';
    if (!nombre) return json(res, { error: salida.err.trim().split('\n').filter((l) => l.trim()).pop() ?? 'sin respuesta de ROS' }, 400);
    try {
      const r = await añadir(['', '', 'wsl.localhost', DISTRO, ...carpeta.split('/').filter(Boolean)].join('\\'), { id: nombre });
      return json(res, { ficha: r.ficha, articulaciones: r.articulaciones, actuadores: r.actuadores });
    } catch (e) {
      return json(res, { error: String((e as Error).message ?? e) }, 400);
    }
  }
  if (ruta === '/api/video' && req.method === 'POST') {
    // vídeo de la vista que graba la página (?grabar=…): a videos/<nombre>.webm
    const nombre = (new URL(req.url ?? '', 'http://x').searchParams.get('nombre') ?? 'video').replace(/[^a-z0-9_-]/gi, '_');
    const trozos: Buffer[] = [];
    for await (const t of req) trozos.push(t as Buffer);
    await mkdir(resolve('videos'), { recursive: true });
    const destino = resolve('videos', `${nombre}.webm`);
    await writeFile(destino, Buffer.concat(trozos));
    console.log(`vídeo: ${destino} (${(Buffer.concat(trozos).length / 1e6).toFixed(1)} MB)`);
    return json(res, { ok: true, bytes: trozos.reduce((a, t) => a + t.length, 0) });
  }
  if (ruta === '/api/sensores') {
    // catálogo de sensores (para colocar sensores en los escenarios)
    const dir = resolve('sensores');
    const out = [];
    for (const f of (await readdir(dir)).filter((x) => x.endsWith('.json'))) {
      const s = JSON.parse(await readFile(join(dir, f), 'utf8'));
      out.push({ id: s.id, tipo: s.tipo, fabricante: s.fabricante, modelo: s.modelo });
    }
    return json(res, out);
  }
  // gestor de escenarios (hito 14): lista, lee, guarda (validado) y ejecuta los de escenarios/
  if (ruta === '/api/escenarios') {
    const dir = resolve('escenarios');
    const out = [];
    for (const f of (await readdir(dir)).filter((x) => x.endsWith('.json'))) {
      const e = JSON.parse(await readFile(join(dir, f), 'utf8'));
      out.push({ archivo: f.slice(0, -5), nombre: e.nombre, categoria: e.categoria ?? (/orbita/.test(e.escena ?? '') ? 'espacio' : e.escena === 'mesa_rpo' ? 'mesa' : 'terrestre'), descripcion: e.descripcion, version: e.version ?? 1, exito: e.exito ?? null });
    }
    return json(res, out);
  }
  const mEsc = /^\/api\/escenarios\/([a-z0-9_-]+)(\/ejecutar)?$/.exec(ruta);
  if (mEsc) {
    const fichero = resolve('escenarios', `${mEsc[1]}.json`);
    if (req.method === 'PUT' && !mEsc[2]) {
      let cuerpo = '';
      for await (const trozo of req) cuerpo += trozo;
      let e: unknown;
      try {
        e = JSON.parse(cuerpo);
      } catch {
        return json(res, { errores: ['no es JSON válido'] }, 400);
      }
      const modelos = (await readdir(resolve('modelos')).catch(() => [] as string[])).filter((d) => !d.startsWith('.'));
      const sensores = (await readdir(resolve('sensores'))).filter((f) => f.endsWith('.json')).map((f) => f.slice(0, -5));
      const errores = validarEscenario(e, { modelos, sensores });
      if (errores.length) return json(res, { errores }, 400);
      await writeFile(fichero, JSON.stringify(e, null, 2) + '\n');
      return json(res, { ok: true, archivo: mEsc[1] });
    }
    const texto = await readFile(fichero, 'utf8').catch(() => null);
    if (!texto) return json(res, { error: `no existe escenarios/${mEsc[1]}.json` }, 404);
    if (mEsc[2] && req.method === 'POST') {
      // ejecuta el escenario aquí (sin interfaz ni ROS) y devuelve si cumple su criterio de éxito
      const t0 = performance.now();
      try {
        const e = JSON.parse(texto) as { modelos?: { id: string }[] };
        // sin interfaz se leen del disco: los de terceros, descargados antes
        for (const m of e.modelos ?? []) await modeloDescargado(m.id);
        const r = await correrEscenario(e as Parameters<typeof correrEscenario>[0]);
        return json(res, { ...r, segundos: (performance.now() - t0) / 1000 });
      } catch (e) {
        return json(res, { ok: false, motivo: String((e as Error).message ?? e) }, 400);
      }
    }
    return json(res, JSON.parse(texto));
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
    await mkdir(resolve('bench'), { recursive: true });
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
    const raiz = /^\/(modelos|sensores|contratos|escenarios)\//.test(ruta) ? resolve('.') : RAIZ;
    let fichero = normalize(join(raiz, ruta));
    if (!fichero.startsWith(raiz)) {
      res.writeHead(403).end();
      return;
    }
    if ((await stat(fichero).catch(() => null))?.isDirectory()) fichero = join(fichero, 'index.html');
    let datos = await readFile(fichero).catch(() => null);
    const deCache = /^\/modelos\/\.cache\/([a-z0-9_]+)\//.exec(ruta);
    if (!datos && deCache && deCache[1] !== 'compilados') {
      // un modelo de terceros que aún no está en este ordenador: se descarga y se sirve
      const ok = await modeloDescargado(deCache[1]).then(() => true, (e) => (console.error(`✗ no se pudo descargar «${deCache[1]}»: ${(e as Error).message}`), false));
      if (ok) datos = await readFile(fichero).catch(() => null);
    }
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
// En Windows, Edge con la GPU dedicada (en un portátil con dos, el navegador suele quedarse con la integrada: la
// RGB-D va a 9 Hz en una Intel UHD y a 30 Hz en una RTX 4070) y un perfil propio de Dársena (las opciones de
// arranque solo valen para una instancia nueva: así no depende de que el navegador del usuario ya esté abierto).
// Sin Edge, el navegador por defecto. --gpu-integrada: sin forzar la dedicada.
if (!process.argv.includes('--sin-navegador') && process.platform === 'win32') {
  const perfil = join(process.env.LOCALAPPDATA ?? process.env.TEMP ?? '.', 'Darsena', 'navegador');
  const args = [`--user-data-dir=${perfil}`, '--no-first-run', '--new-window', dir];
  if (!process.argv.includes('--gpu-integrada')) args.unshift('--force_high_performance_gpu');
  const edge = spawn('msedge', args, { detached: true, stdio: 'ignore', shell: true });
  edge.on('error', () => spawn('cmd', ['/c', 'start', '', dir], { detached: true, stdio: 'ignore' }).unref());
  edge.unref();
} else if (!process.argv.includes('--sin-navegador')) {
  // Linux y macOS: el navegador por defecto
  const abrir = spawn(process.platform === 'darwin' ? 'open' : 'xdg-open', [dir], { detached: true, stdio: 'ignore' });
  abrir.on('error', () => console.log(`abre ${dir} en Chrome, Edge o Firefox`));
  abrir.unref();
}
