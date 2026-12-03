// Biblioteca de modelos desde la línea de órdenes (hito 12).
//   npm run modelo -- lista
//   npm run modelo -- descargar [id …]          baja a modelos/.cache/ los modelos de terceros (todos si no se dice)
//   npm run modelo -- añadir <ruta> [--id x] [--categoria brazo] [--licencia …] [--atribucion …] [--xacro "arg:=v …"]
//        <ruta>: un URDF, un .xacro (se expande con el xacro de ROS en WSL), un MJCF (.xml) o un SDF, solo o dentro
//        de una carpeta con sus mallas. Copia todo a modelos/<id>/archivos/, escribe la ficha, valida y crea el
//        escenario escenarios/modelo-<id>.json.
//   npm run modelo -- validar <id>
import './lectorNode';
import { existsSync, writeFileSync, readdirSync, readFileSync } from 'node:fs';
import { join } from 'node:path';
import { carpetaModelo, Categoria } from './biblioteca';
import { validarUrdf } from './validar';
import { SimRunner } from '../core/runner';
import { descargar, leerFichaDisco } from './descarga';
import { añadir } from './anadir';

const args = process.argv.slice(2);
const opcion = (n: string) => {
  const i = args.indexOf(`--${n}`);
  return i >= 0 ? args[i + 1] : undefined;
};
const orden = args[0];
const fichas = () => readdirSync('modelos').filter((d) => existsSync(join('modelos', d, 'modelo.json')));
const leer = leerFichaDisco;

if (orden === 'lista') for (const id of fichas()) {
  const f = leer(id);
  console.log(`${id.padEnd(24)} ${f.categoria.padEnd(11)} ${f.formato.padEnd(5)} ${f.origen.tipo.padEnd(10)} ${f.licencia} · ${f.nombre}`);
}
else if (orden === 'descargar') for (const id of args.slice(1).length ? args.slice(1) : fichas()) await descargar(leer(id));
else if (orden === 'añadir' || orden === 'anadir') {
  const r = await añadir(args[1], { id: opcion('id'), nombre: opcion('nombre'), categoria: opcion('categoria') as Categoria | undefined, licencia: opcion('licencia'), atribucion: opcion('atribucion'), xacro: opcion('xacro') });
  for (const a of r.ficha.avisos ?? []) console.log(`  aviso: ${a}`);
  console.log(`${r.ficha.id}: ficha en modelos/${r.ficha.id}/modelo.json, ${r.ficha.ficheros.length} ficheros, ${r.articulaciones} articulaciones, ${r.actuadores} actuadores; escenario escenarios/modelo-${r.ficha.id}.json`);
}
else if (orden === 'validar') {
  const f = leer(args[1]);
  if (f.formato === 'urdf') for (const a of validarUrdf(readFileSync(join(carpetaModelo(f), f.entrada), 'utf8')).avisos) console.log(`aviso: ${a}`);
  const r = await SimRunner.create(`modelo:${f.id}`, 1);
  console.log(`${f.id}: compila; ${r.sim.joints.size} articulaciones, ${r.sim.actuators.size} actuadores, ${(r.sim.model as unknown as { nmesh: number }).nmesh} mallas`);
  r.dispose();
} else if (orden === 'describir') {
  // autodescripción ROS de una escena (hito 17): el contrato de lo que publica, generado de las fichas
  const r = await SimRunner.create(args[1] ?? 'diferencial', 1);
  const json = JSON.stringify(r.autodescripcion(), null, 2) + String.fromCharCode(10);
  const salida = opcion('salida');
  if (salida) {
    writeFileSync(salida, json);
    console.log(`${salida}: ${r.autodescripcion().topics.length} topics`);
  } else process.stdout.write(json);
  r.dispose();
} else console.log('órdenes: lista · descargar [id …] · añadir <ruta> [--id] [--categoria] [--licencia] [--atribucion] [--xacro "…"] · validar <id> · describir <escena> [--salida f.json]');
process.exit(0);
