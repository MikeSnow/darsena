// Paquete portable de Dársena para Windows (npm run paquete): una carpeta con todo lo necesario para usarlo sin
// instalar nada —Node (el de este ordenador), la web ya compilada, el servidor local, MuJoCo y los modelos de la
// biblioteca ya descargados— y su .zip. Quien lo reciba lo descomprime y abre Darsena.cmd.
//   bench/paquete/darsena/            la carpeta
//   bench/paquete/darsena-windows-<versión>.zip
import { cpSync, existsSync, mkdirSync, readdirSync, readFileSync, rmSync, statSync, writeFileSync } from 'node:fs';
import { execFileSync } from 'node:child_process';
import { join, resolve } from 'node:path';
import { asegurarModelo } from '../modelos/descarga';

const version = (JSON.parse(readFileSync('package.json', 'utf8')) as { version: string }).version;
const base = resolve('bench/paquete');
const out = join(base, 'darsena');
if (!existsSync('dist/index.html') || !existsSync('bench/.local.mjs')) throw new Error('falta compilar: npm run paquete lo hace todo');

// los modelos de terceros, todos descargados (el paquete no necesita internet)
for (const id of readdirSync('modelos')) if (!id.startsWith('.') && existsSync(join('modelos', id, 'modelo.json'))) await asegurarModelo(id);

rmSync(base, { recursive: true, force: true });
mkdirSync(out, { recursive: true });
const copiar = (de: string, a = de, filtro?: (ruta: string) => boolean) => cpSync(de, join(out, a), { recursive: true, filter: filtro ? (r) => filtro(r.replace(/\\/g, '/')) : undefined });
copiar('dist');
copiar('bench/.local.mjs', 'servidor.mjs');
copiar('node_modules/@mujoco/mujoco');
// modelos: fichas, archivos propios y la caché de terceros, sin los compilados (se rehacen solos)
copiar('modelos', 'modelos', (r) => !r.includes('/.cache/compilados'));
for (const d of ['sensores', 'contratos', 'escenarios', 'puente', 'ejemplos']) copiar(d);
copiar('src/tools/robot_description.py');
for (const f of ['LICENSE', 'README.md']) copiar(f);
mkdirSync(join(out, 'bench'), { recursive: true });
if (process.platform === 'win32') copiar(process.execPath, 'node.exe');

writeFileSync(
  join(out, 'Darsena.cmd'),
  [
    '@echo off',
    'rem Darsena portable: sirve la web en http://localhost:5190 y abre el navegador. Cierra esta ventana para pararlo.',
    'rem   Darsena.cmd [--puerto 5190] [--sin-navegador] [--gpu-integrada]',
    'cd /d "%~dp0"',
    '"%~dp0node.exe" servidor.mjs %*',
    'if errorlevel 1 pause',
    '',
  ].join('\r\n'),
);
writeFileSync(
  join(out, 'LEEME.txt'),
  [
    `Darsena ${version}: simulador de robotica y RPO en el navegador`,
    '',
    'USO',
    '  1. Descomprime la carpeta donde quieras.',
    '  2. Doble clic en Darsena.cmd. Se abre la pagina en http://localhost:5190 (Edge o el navegador por defecto).',
    '  3. Para pararlo, cierra la ventana negra de Darsena.',
    '',
    '  No hace falta instalar nada ni tener internet: Node, MuJoCo y los modelos van dentro.',
    '  Si Windows avisa al abrirlo («Windows protegio su PC»), pulsa «Mas informacion» y «Ejecutar de todas formas».',
    '  Si el puerto 5190 esta ocupado: Darsena.cmd --puerto 5191',
    '',
    'ROS 2 (OPCIONAL)',
    '  Para conectar con ROS 2 hace falta WSL con Ubuntu 24.04 y ROS 2 Jazzy:',
    '    wsl --install -d Ubuntu-24.04',
    '    y, en una consola abierta en esta carpeta: wsl -d Ubuntu-24.04 -- bash puente/instalar_wsl.sh',
    '    (instala ROS 2 Jazzy, rmw_zenoh y el puente; pide la contrasena de sudo)',
    '  Luego, en la pagina, «▶ Arrancar ROS» en la barra de arriba.',
    '',
    'Mas informacion: README.md y https://github.com/MikeSnow/darsena',
    'Licencias de los modelos de terceros: en cada carpeta de modelos/.cache/ (LICENSE).',
    '',
  ].join('\r\n'),
);

// el .zip (con el de Windows: sin dependencias)
const zip = join(base, `darsena-windows-${version}.zip`);
if (process.platform === 'win32') execFileSync('powershell', ['-NoProfile', '-Command', `Compress-Archive -Path '${out}' -DestinationPath '${zip}' -CompressionLevel Optimal -Force`], { stdio: 'inherit' });
const tamaño = (p: string): number => (statSync(p).isDirectory() ? readdirSync(p).reduce((a, x) => a + tamaño(join(p, x)), 0) : statSync(p).size);
console.log(`carpeta: ${out} (${(tamaño(out) / 1e6).toFixed(0)} MB)`);
if (existsSync(zip)) console.log(`zip: ${zip} (${(statSync(zip).size / 1e6).toFixed(0)} MB)`);
