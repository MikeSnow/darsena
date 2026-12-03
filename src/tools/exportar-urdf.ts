// Escribe el URDF del brazo para MoveIt (ejemplos/brazo/brazo.urdf). Uso: npm run urdf
import { writeFileSync } from 'node:fs';
import { BRAZO_URDF } from '../core/robots/brazo';

writeFileSync('ejemplos/brazo/brazo.urdf', BRAZO_URDF);
console.log('ejemplos/brazo/brazo.urdf escrito');
