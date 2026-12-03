// Lector de la biblioteca de modelos en Node (modo sin interfaz, herramientas y tests): rutas relativas a la raíz
// del repo (el directorio de trabajo).
import { readFile } from 'node:fs/promises';
import { resolve } from 'node:path';
import { registrarLector } from './biblioteca';

registrarLector(async (ruta) => new Uint8Array(await readFile(resolve(process.cwd(), ruta))));
