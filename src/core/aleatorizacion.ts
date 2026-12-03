// Aleatorización de dominio (hito 8): cada episodio con parámetros físicos y de sensores algo distintos, para que
// un controlador (o una política de RL) no dependa de un modelo exacto y pase mejor de la simulación al robot real.
// Todo sale del Rng del episodio: la misma semilla da el mismo mundo.
import type { Rng } from './rng';
import type { SimRunner } from './runner';

type Rango = [number, number];

export interface Rangos {
  /** Factor sobre la masa (y la inercia) del caza. */
  masa?: Rango;
  /** Factor sobre el empuje de cada válvula (cada una por separado: las válvulas reales no son iguales). */
  empuje?: Rango;
  /** Factor sobre el arrastre del aire de los cojinetes (mesa). */
  arrastre?: Rango;
  /** Factor sobre el ruido de la cámara cenital. */
  ruidoCamara?: Rango;
  /** Retardo de la cámara cenital [s]. */
  latenciaCamara?: Rango;
  /** Posición inicial del caza [m] (absoluta, en el marco del mundo) y rumbo [rad]. */
  x?: Rango;
  y?: Rango;
  rumbo?: Rango;
  /** Desplazamiento y giro del objetivo respecto a su sitio [m, rad] (mesa). */
  objetivo?: { dx: Rango; dy: Rango; rumbo: Rango };
}

export const RANGOS: Record<string, Rangos> = {
  mesa_rpo: {
    masa: [0.9, 1.1],
    empuje: [0.85, 1.15],
    arrastre: [0.5, 2],
    ruidoCamara: [0.5, 2],
    latenciaCamara: [0.03, 0.08],
    x: [-0.24, -0.06],
    y: [-0.24, -0.02],
    rumbo: [-Math.PI, Math.PI],
    objetivo: { dx: [-0.03, 0.03], dy: [-0.03, 0.03], rumbo: [-0.3, 0.3] },
  },
  orbita_rpo: {
    masa: [0.9, 1.1],
    empuje: [0.85, 1.15],
    ruidoCamara: [0.5, 2],
    latenciaCamara: [0.03, 0.08],
    x: [-0.5, 0.5],
    y: [-4, -2],
    rumbo: [Math.PI / 2 - 0.3, Math.PI / 2 + 0.3],
  },
};
RANGOS.orbita_real = RANGOS.orbita_rpo;
RANGOS.orbita_estacion = RANGOS.orbita_rpo;

const en = (rng: Rng, r: Rango) => r[0] + (r[1] - r[0]) * rng.next();

/** Aplica unos rangos al mundo recién creado. Devuelve los valores elegidos (para el informe y para repetir). */
export function aleatorizar(runner: SimRunner, rng: Rng, rangos: Rangos = RANGOS[runner.construida.base ?? runner.scene] ?? {}): Record<string, number> {
  const s = runner.sim;
  const m = s.model as unknown as Record<string, Float64Array>;
  const elegido: Record<string, number> = {};
  const caza = s.bodies.get('caza');
  if (caza === undefined) return elegido;
  if (rangos.masa) {
    const k = (elegido.masa = en(rng, rangos.masa));
    m.body_mass[caza] *= k;
    for (let i = 0; i < 3; i++) m.body_inertia[3 * caza + i] *= k;
    runner.lab?.releerMasa();
  }
  if (rangos.empuje)
    for (const [nombre, id] of s.actuators) {
      if (!nombre.startsWith('valvula_')) continue;
      const k = (elegido[`empuje_${nombre.slice(8)}`] = en(rng, rangos.empuje));
      m.actuator_gear[6 * id + 2] *= k;
    }
  if (rangos.arrastre && s.joints.has('caza_x')) {
    const k = (elegido.arrastre = en(rng, rangos.arrastre));
    for (const j of ['caza_x', 'caza_y', 'caza_th']) m.dof_damping[s.joints.get(j)!.dof] *= k;
  }
  if (runner.lab) {
    if (rangos.ruidoCamara) {
      const k = (elegido.ruidoCamara = en(rng, rangos.ruidoCamara));
      runner.lab.camara.sigma *= k;
      runner.lab.camara.sigmaRumbo *= k;
    }
    if (rangos.latenciaCamara) runner.lab.camara.latencia = elegido.latenciaCamara = en(rng, rangos.latenciaCamara);
  }
  // posición inicial
  const qpos = s.qpos;
  if (s.joints.has('caza_x')) {
    // mesa: articulaciones deslizantes desde la posición del cuerpo en el MJCF
    const base = s.bodyPose('caza').p;
    const q0 = [qpos[s.joints.get('caza_x')!.qpos], qpos[s.joints.get('caza_y')!.qpos]];
    if (rangos.x) qpos[s.joints.get('caza_x')!.qpos] = (elegido.x = en(rng, rangos.x)) - (base[0] - q0[0]);
    if (rangos.y) qpos[s.joints.get('caza_y')!.qpos] = (elegido.y = en(rng, rangos.y)) - (base[1] - q0[1]);
    if (rangos.rumbo) qpos[s.joints.get('caza_th')!.qpos] = elegido.rumbo = en(rng, rangos.rumbo);
    if (rangos.objetivo && s.joints.has('obj_x')) {
      qpos[s.joints.get('obj_x')!.qpos] += elegido.objetivo_dx = en(rng, rangos.objetivo.dx);
      qpos[s.joints.get('obj_y')!.qpos] += elegido.objetivo_dy = en(rng, rangos.objetivo.dy);
      qpos[s.joints.get('obj_th')!.qpos] += elegido.objetivo_rumbo = en(rng, rangos.objetivo.rumbo);
    }
  } else if (s.joints.has('caza')) {
    // órbita: articulación libre (x, y, z, cuaternión w, x, y, z)
    const a = s.joints.get('caza')!.qpos;
    if (rangos.x) qpos[a] = elegido.x = en(rng, rangos.x);
    if (rangos.y) qpos[a + 1] = elegido.y = en(rng, rangos.y);
    if (rangos.rumbo) {
      const r = (elegido.rumbo = en(rng, rangos.rumbo));
      qpos.set([Math.cos(r / 2), 0, 0, Math.sin(r / 2)], a + 3);
    }
  }
  s.forward();
  return elegido;
}
