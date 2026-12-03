// Un episodio de acople sin ROS (hito 8): mundo aleatorizado con una semilla, guiado de acople y resultado.
// Determinista: la misma semilla da el mismo episodio bit a bit (lo usan las campañas Monte Carlo).
import { aleatorizar, Rangos, RANGOS } from '../core/aleatorizacion';
import { Rng } from '../core/rng';
import { SimRunner } from '../core/runner';
import { GuiadoAcople, HZ_GUIADO } from './acople';

export interface ResultadoEpisodio {
  semilla: number;
  escena: string;
  acoplado: boolean;
  /** Tiempo simulado hasta acoplar (o hasta el límite) [s]. */
  t: number;
  /** Δv gastado por las válvulas (Σ empuje·dt / masa) [m/s]. */
  dv: number;
  /** Distancia final de la punta de la sonda a la boca del puerto [m]. */
  distancia: number;
  /** Velocidad relativa al entrar en el puerto (o al final) [m/s]. */
  vRel: number;
  /** Fase del guiado al terminar (1: aún no llegó al punto de espera). */
  fase: number;
  /** La física se volvió inestable (MuJoCo reinició el estado: p. ej. un choque muy rápido). */
  inestable: boolean;
  /** Parámetros del mundo que salieron de la semilla. */
  mundo: Record<string, number>;
  huella: string;
}

export interface OpcionesEpisodio {
  escena: string;
  semilla: number;
  rangos?: Rangos | null;
  /** Tiempo simulado máximo [s]. */
  limite?: number;
}

export async function correrEpisodio(o: OpcionesEpisodio): Promise<ResultadoEpisodio> {
  const r = await SimRunner.create(o.escena, o.semilla);
  const mundo = o.rangos === null ? {} : aleatorizar(r, new Rng(o.semilla).fork('mundo'), o.rangos ?? RANGOS[o.escena]);
  const g = new GuiadoAcople();
  const s = r.sim;
  const limite = o.limite ?? 120;
  const cada = Math.max(1, Math.round(1 / HZ_GUIADO / s.dt));
  const gear = s.model.actuator_gear as Float64Array;
  const valvulas = [...s.actuators].filter(([n]) => n.startsWith('valvula_')).map(([n, id]) => ({ bit: Number(n.slice(8)), id }));
  let dv = 0;
  let inestable = false;
  // por número de pasos, no por s.time: si MuJoCo se vuelve inestable reinicia el estado y el tiempo vuelve a 0
  const pasos = Math.round(limite / s.dt);
  for (let k = 0; k < pasos && !r.lab!.acoplado; k++) {
    if (k % cada === 0) g.paso(r);
    const t0 = s.time;
    r.step(1);
    if (s.time < t0) {
      inestable = true;
      break;
    }
    const m = r.lab!.mascaraEfectiva;
    if (m) {
      let f = 0;
      for (const v of valvulas) if ((m >> v.bit) & 1) f += gear[6 * v.id + 2];
      dv += (f * s.dt) / r.lab!.masaCaza;
    }
  }
  const sonda = s.sensor('pos_sonda');
  const puerto = s.sensor('pos_puerto');
  const vc = s.sensor('vel_caza');
  const vo = s.sensors.has('vel_objetivo') ? s.sensor('vel_objetivo') : [0, 0, 0];
  const res: ResultadoEpisodio = {
    semilla: o.semilla,
    escena: o.escena,
    acoplado: r.lab!.acoplado,
    t: s.time,
    dv,
    distancia: Math.hypot(sonda[0] - puerto[0], sonda[1] - puerto[1], sonda[2] - puerto[2]),
    vRel: Math.hypot(vc[0] - vo[0], vc[1] - vo[1], vc[2] - vo[2]),
    fase: g.fase,
    inestable,
    mundo,
    huella: s.hash(),
  };
  r.dispose();
  return res;
}
