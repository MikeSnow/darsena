// Escenas predefinidas: mundos generados por código (habitaciones, brazos, laboratorios RPO). Los escenarios v2
// (src/escenarios/) las usan como mundo («mundo»: { "tipo": "predefinido", "escena": "diferencial" }).
import { ackermannArena, armTable, diffDriveRoom, quadArena, quadrupedBench } from './scenes';
import { BRAZO_URDF } from './robots/brazo';
import { urdfConMallas } from './mallas';
import { mesaRpo, orbitaDos, orbitaEstacion, orbitaReal, orbitaRpo } from './rpo';

export const SCENES: Record<string, () => string> = {
  diferencial: () => diffDriveRoom(),
  diferencial_3d: () => diffDriveRoom(0.002, true),
  ackermann: () => ackermannArena(),
  dron: () => quadArena(),
  brazo: () => armTable(BRAZO_URDF),
  // el mismo brazo con sus colisiones como mallas STL (hito 10)
  brazo_mallas: () => {
    const m = urdfConMallas(BRAZO_URDF);
    return armTable(m.urdf, 0.002, m.mallas);
  },
  mesa_rpo: () => mesaRpo(),
  orbita_rpo: () => orbitaRpo(),
  orbita_real: () => orbitaReal(),
  orbita_dos: () => orbitaDos(),
  orbita_estacion: () => orbitaEstacion(),
  cuadrupedo: () => quadrupedBench(),
};
