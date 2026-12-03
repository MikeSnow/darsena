// Escribe el URDF del brazo para MoveIt (ejemplos/brazo/brazo.urdf) y la versión con las colisiones como mallas
// STL (brazo_mallas.urdf + ejemplos/brazo/mallas/*.stl, hito 10). Uso: npm run urdf
import { mkdirSync, writeFileSync } from 'node:fs';
import { BRAZO_URDF } from '../core/robots/brazo';
import { urdfConMallas } from '../core/mallas';

writeFileSync('ejemplos/brazo/brazo.urdf', BRAZO_URDF);
const m = urdfConMallas(BRAZO_URDF);
writeFileSync('ejemplos/brazo/brazo_mallas.urdf', m.urdf);
mkdirSync('ejemplos/brazo/mallas', { recursive: true });
for (const [nombre, datos] of Object.entries(m.stl)) writeFileSync(`ejemplos/brazo/mallas/${nombre}`, datos);
console.log(`ejemplos/brazo/brazo.urdf, brazo_mallas.urdf y ${Object.keys(m.stl).length} mallas STL escritos`);
