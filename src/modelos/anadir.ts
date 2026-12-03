// Añadir un modelo propio a la biblioteca (hito 12): URDF, xacro, MJCF o SDF, con sus mallas.
import { execFileSync } from 'node:child_process';
import { cpSync, mkdirSync, readdirSync, readFileSync, statSync, writeFileSync } from 'node:fs';
import { basename, dirname, join, relative } from 'node:path';
import { Categoria, Ficha } from './biblioteca';
import { validarMallas, validarUrdf } from './validar';
import { leerMalla, type Malla } from '../core/mallas';
import { guardarFicha } from './descarga';
import { SimRunner } from '../core/runner';

export interface OpcionesAñadir {
  id?: string;
  nombre?: string;
  categoria?: Categoria;
  licencia?: string;
  atribucion?: string;
  /** Argumentos de xacro («nombre:=valor …»). */
  xacro?: string;
}

export async function añadir(ruta: string, o: OpcionesAñadir = {}): Promise<{ ficha: Ficha; articulaciones: number; actuadores: number }> {
  const esCarpeta = statSync(ruta).isDirectory();
  const origen = esCarpeta ? ruta : dirname(ruta);
  const todos = (function recorrer(d: string): string[] {
    return readdirSync(d).flatMap((x) => (statSync(join(d, x)).isDirectory() ? recorrer(join(d, x)) : [join(d, x)]));
  })(origen);
  let entrada = esCarpeta ? todos.find((x) => /\.(urdf|xacro|sdf)$/i.test(x)) ?? todos.find((x) => /\.xml$/i.test(x)) : ruta;
  if (!entrada) throw new Error('no hay ningún URDF, xacro, SDF ni MJCF');
  const id = o.id ?? basename(entrada).replace(/\.(urdf\.xacro|xacro|urdf|sdf|xml)$/i, '').toLowerCase().replace(/[^a-z0-9_]/g, '_');
  const destino = join('modelos', id, 'archivos');
  mkdirSync(destino, { recursive: true });
  cpSync(origen, destino, { recursive: true });
  let rel = relative(origen, entrada).replace(/\\/g, '/');
  // xacro: se expande con el de ROS (en WSL), con los argumentos que se den
  if (/\.xacro$/i.test(rel)) {
    const wsl = (p: string) => execFileSync('wsl', ['-d', 'Ubuntu-24.04', '--', 'wslpath', '-a', p.replace(/\\/g, '/')]).toString().trim();
    const xacroArgs = (o.xacro ?? '').split(/\s+/).filter(Boolean);
    const urdf = execFileSync('wsl', ['-d', 'Ubuntu-24.04', '--', 'bash', '-lc', `source /opt/ros/jazzy/setup.bash && xacro ${wsl(join(destino, rel))} ${xacroArgs.join(' ')}`]).toString();
    rel = rel.replace(/\.xacro$/i, '').replace(/(\.urdf)?$/i, '.urdf');
    writeFileSync(join(destino, rel), urdf);
  }
  const formato: Ficha['formato'] = /\.urdf$/i.test(rel) ? 'urdf' : /\.sdf$/i.test(rel) ? 'sdf' : 'mjcf';
  // rutas package:// y model:// de las mallas → relativas a la carpeta del modelo (por nombre de fichero)
  const ficheros = (function recorrer(d: string): string[] {
    return readdirSync(d).flatMap((x) => (statSync(join(d, x)).isDirectory() ? recorrer(join(d, x)).map((y) => `${x}/${y}`) : [x]));
  })(destino);
  let avisos: string[] = [];
  if (formato === 'urdf') {
    let urdf = readFileSync(join(destino, rel), 'utf8');
    urdf = urdf.replace(/filename="(?:package|model|file):\/\/[^"]*?([^/"]+)"/g, (m, nombre: string) => {
      const f = ficheros.find((x) => x.endsWith('/' + nombre) || x === nombre);
      return f ? `filename="${f}"` : m;
    });
    writeFileSync(join(destino, rel), urdf);
    avisos = validarUrdf(urdf).avisos;
    // mallas de colisión pesadas
    const mallas: Record<string, Malla> = {};
    for (const f of ficheros) if (/\.(stl|obj|glb)$/i.test(f)) mallas[f] = leerMalla(f, new Uint8Array(readFileSync(join(destino, f))));
    avisos.push(...validarMallas(urdf, mallas));
  }
  const ficha: Ficha = {
    id,
    nombre: o.nombre ?? id,
    categoria: o.categoria ?? 'objeto',
    origen: { tipo: 'propio' },
    licencia: o.licencia ?? 'sin indicar (complétala antes de publicarlo)',
    atribucion: o.atribucion ?? '',
    formato,
    entrada: rel,
    ficheros,
    avisos: avisos.length ? avisos : undefined,
  };
  guardarFicha(ficha);
  // escenario de prueba: el modelo sobre el suelo 2 s, que no se caiga ni explote
  mkdirSync('escenarios', { recursive: true });
  writeFileSync(
    join('escenarios', `modelo-${id}.json`),
    JSON.stringify({ nombre: `el modelo ${id} carga y se queda quieto`, escena: `modelo:${id}`, semilla: 1, controlador: 'ninguno', duracion: 2, exito: { quieto: true } }, null, 2) + '\n',
  );
  const r = await SimRunner.create(`modelo:${id}`, 1);
  const res = { ficha, articulaciones: r.sim.joints.size, actuadores: r.sim.actuators.size };
  r.dispose();
  return res;
}

