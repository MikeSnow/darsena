// Lector de la biblioteca de modelos en Node (modo sin interfaz, herramientas y tests): rutas relativas a la raíz
// del repo (el directorio de trabajo).
import { mkdir, readFile, writeFile } from 'node:fs/promises';
import { resolve } from 'node:path';
import { registrarLector } from './biblioteca';
import { registrarCacheCompilados } from '../core/sim';

// modelos compilados (MJB) en modelos/.cache/compilados/, por su huella
registrarCacheCompilados({
  async leer(clave) {
    return new Uint8Array(await readFile(resolve(process.cwd(), 'modelos/.cache/compilados', `${clave}.mjb`)));
  },
  async guardar(clave, mjb) {
    await mkdir(resolve(process.cwd(), 'modelos/.cache/compilados'), { recursive: true });
    await writeFile(resolve(process.cwd(), 'modelos/.cache/compilados', `${clave}.mjb`), mjb);
  },
});
registrarLector(async (ruta) => new Uint8Array(await readFile(resolve(process.cwd(), ruta))));
