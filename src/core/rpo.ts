// Laboratorio RPO (hito 4): el robot flotante del subproyecto 04-robot-rpo sobre su mesa de aire, y el mismo caza
// en modo orbital con la dinámica de Hill (Clohessy-Wiltshire) en 6 GDL. Misma API en los dos modos.
//
// Caza: disco de 1,5 kg y 15 cm con 8 válvulas de CO₂ de 0,2 N (modo orbital: 12, con ±z), rueda de reacción
// en z, IMU, ToF en el morro y una sonda de acople. Objetivo: disco pasivo con puerto de acople.

import type { Sim } from './sim';
import type { Rng } from './rng';
import type { Fallos } from './fallos';
import { EspacioOrbital, OpcionesEspacio, RUEDA_VEL_MAX, SalidaEspacio } from './espacio/laboratorio';

/** Válvulas del caza: posición en el cuerpo [m] y dirección de la fuerza sobre el cuerpo. */
export const VALVULAS: { pos: [number, number, number]; dir: [number, number, number] }[] = [
  { pos: [0.07, 0.07, 0], dir: [-1, 0, 0] }, // 0: frena / empuja hacia −x (y gira +z)
  { pos: [0.07, -0.07, 0], dir: [-1, 0, 0] }, // 1: −x (y gira −z)
  { pos: [-0.07, 0.07, 0], dir: [1, 0, 0] }, // 2: +x (y gira −z)
  { pos: [-0.07, -0.07, 0], dir: [1, 0, 0] }, // 3: +x (y gira +z)
  { pos: [0.07, 0.07, 0], dir: [0, -1, 0] }, // 4: −y (y gira −z)
  { pos: [-0.07, 0.07, 0], dir: [0, -1, 0] }, // 5: −y (y gira +z)
  { pos: [0.07, -0.07, 0], dir: [0, 1, 0] }, // 6: +y (y gira +z)
  { pos: [-0.07, -0.07, 0], dir: [0, 1, 0] }, // 7: +y (y gira −z)
  // solo en modo orbital (6 GDL): pares en ±z
  { pos: [0.07, 0, 0], dir: [0, 0, 1] }, // 8: +z (y cabecea)
  { pos: [-0.07, 0, 0], dir: [0, 0, 1] }, // 9: +z
  { pos: [0.07, 0, 0], dir: [0, 0, -1] }, // 10: −z
  { pos: [-0.07, 0, 0], dir: [0, 0, -1] }, // 11: −z
];
export const EMPUJE = 0.2; // N por válvula
export const MASA_CAZA = 1.5;
export const RUEDA_MAX = 0.02; // N·m

/** Valvulas que hay que abrir para una fuerza (en el marco del caza) y un par en z, por signos: control on/off. */
export function valvulasPara(fx: number, fy: number, tz: number, umbral = 0.05): number {
  let m = 0;
  const bit = (i: number) => (m |= 1 << i);
  if (fx > umbral) [2, 3].forEach(bit);
  else if (fx < -umbral) [0, 1].forEach(bit);
  if (fy > umbral) [6, 7].forEach(bit);
  else if (fy < -umbral) [4, 5].forEach(bit);
  // par puro con un par de válvulas que se compensan en fuerza
  if (Math.abs(fx) <= umbral && Math.abs(fy) <= umbral) {
    if (tz > umbral) [0, 3].forEach(bit);
    else if (tz < -umbral) [1, 2].forEach(bit);
  }
  return m;
}

/** Caza; con `p` (prefijo) todos sus nombres llevan delante «p_» (varios cazas en la misma escena). */
function cazaXml(modo: 'mesa' | 'orbita', camaraNav = false, p = '', poseOrbita = 'pos="0 -3 0" euler="0 0 1.5708"') {
  const n = (x: string) => (p ? `${p}_${x}` : x);
  const nv = modo === 'mesa' ? 8 : 12;
  const z = modo === 'mesa' ? 0.035 : 0;
  const joint =
    modo === 'mesa'
      ? // cojinetes de aire: plano sin rozamiento (x, y, giro) con un poco de arrastre del aire
        `<joint name="${n('caza_x')}" type="slide" axis="1 0 0" damping="0.002"/><joint name="${n('caza_y')}" type="slide" axis="0 1 0" damping="0.002"/><joint name="${n('caza_th')}" type="hinge" axis="0 0 1" damping="0.0002"/>`
      : `<freejoint name="${n('caza')}"/>`;
  const sites = VALVULAS.slice(0, nv)
    .map((v, i) => `<site name="${n(`valvula_${i}`)}" pos="${v.pos.join(' ')}" zaxis="${v.dir.join(' ')}" size="0.006" rgba="0.9 0.3 0.1 1"/>`)
    .join('');
  // mesa: el caza empieza en una esquina; órbita: 3 m por detrás en V-bar (y), mirando al objetivo (+y)
  const pose = modo === 'mesa' ? `pos="-0.18 -0.12 ${z}"` : poseOrbita;
  return `<body name="${n('caza')}" ${pose}>${joint}
      <geom name="${n('caza')}" type="cylinder" size="0.075 0.03" mass="${MASA_CAZA - 0.15}" rgba="0.2 0.55 0.9 1"/>
      <geom name="${n('sonda')}" type="capsule" fromto="0.075 0 0 0.11 0 0" size="0.006" mass="0.02" rgba="0.9 0.9 0.9 1"/>
      <site name="${n('sonda')}" pos="0.116 0 0" size="0.004"/>
      <site name="${n('tof')}" pos="0.075 0 0.01" zaxis="1 0 0"/>
      <site name="${n('imu')}" pos="0 0 0"/>${camaraNav ? '\n      <site name="camara" pos="0.08 0 0.035"/>' : ''}
      <site name="${n('marca_caza')}" pos="0 0 0.031" size="0.03" type="box" rgba="1 1 1 1"/>
      ${sites}
      <!-- la rueda, en el plano de las válvulas: así el empuje pasa por el centro de masas y no hace volcar al caza -->
      <body name="${n('rueda')}" pos="0 0 0"><joint name="${n('rueda')}" type="hinge" axis="0 0 1"/>
        <geom type="cylinder" size="0.04 0.006" mass="0.13" rgba="0.2 0.2 0.2 1" contype="0" conaffinity="0"/></body>
    </body>`;
}

/**
 * Maqueta de estación (hito 13) alrededor del objetivo: módulos a lo largo de su eje y (a los lados del puerto, que
 * mira por +x), un nodo, una celosía y cuatro alas de paneles. Sin colisión (salvo el nodo y el puerto, que son
 * el objetivo de siempre): no estorba al pasillo de aproximación y acoplar.py vale tal cual.
 */
const ESTACION = `
      <geom name="est_modulo_a" type="cylinder" fromto="0 0.075 0 0 0.42 0" size="0.05" rgba="0.82 0.82 0.85 1" contype="0" conaffinity="0" mass="0.001"/>
      <geom name="est_modulo_b" type="cylinder" fromto="0 -0.075 0 0 -0.36 0" size="0.05" rgba="0.82 0.82 0.85 1" contype="0" conaffinity="0" mass="0.001"/>
      <geom name="est_nodo_b" type="sphere" pos="0 -0.39 0" size="0.055" rgba="0.75 0.75 0.78 1" contype="0" conaffinity="0" mass="0.001"/>
      <geom name="est_celosia" type="box" pos="0 0.48 0" size="0.012 0.012 0.6" rgba="0.55 0.55 0.58 1" contype="0" conaffinity="0" mass="0.001"/>
      <geom name="est_panel_1" type="box" pos="-0.17 0.48 0.48" size="0.15 0.002 0.1" rgba="0.15 0.22 0.45 1" contype="0" conaffinity="0" mass="0.001"/>
      <geom name="est_panel_2" type="box" pos="0.17 0.48 0.48" size="0.15 0.002 0.1" rgba="0.15 0.22 0.45 1" contype="0" conaffinity="0" mass="0.001"/>
      <geom name="est_panel_3" type="box" pos="-0.17 0.48 -0.48" size="0.15 0.002 0.1" rgba="0.15 0.22 0.45 1" contype="0" conaffinity="0" mass="0.001"/>
      <geom name="est_panel_4" type="box" pos="0.17 0.48 -0.48" size="0.15 0.002 0.1" rgba="0.15 0.22 0.45 1" contype="0" conaffinity="0" mass="0.001"/>
      <geom name="est_radiador" type="box" pos="0 -0.22 0.12" size="0.002 0.08 0.06" rgba="0.92 0.92 0.92 1" contype="0" conaffinity="0" mass="0.001"/>`;

function objetivoXml(modo: 'mesa' | 'orbita', estacion = false) {
  const joint =
    modo === 'mesa'
      ? '<joint name="obj_x" type="slide" axis="1 0 0" damping="0.002"/><joint name="obj_y" type="slide" axis="0 1 0" damping="0.002"/><joint name="obj_th" type="hinge" axis="0 0 1" damping="0.0002"/>'
      : ''; // en órbita el objetivo es el origen del marco de Hill: fijo
  // el puerto (en +x del objetivo) mira hacia el caza: −x en la mesa, −y (V-bar) en órbita
  const pose = modo === 'mesa' ? 'pos="0.15 0.1 0.035" euler="0 0 3.1416"' : 'pos="0 0 0" euler="0 0 -1.5708"';
  return `<body name="objetivo" ${pose}>${joint}
      <geom name="objetivo" type="cylinder" size="0.075 0.03" mass="1.5" rgba="0.85 0.75 0.2 1"/>
      <geom name="puerto" type="box" pos="0.085 0 0" size="0.01 0.025 0.02" mass="0.02" rgba="0.3 0.3 0.3 1"/>
      <site name="puerto" pos="0.095 0 0" size="0.004"/>
      <site name="marca_objetivo" pos="0 0 0.031" size="0.03" type="box" rgba="1 1 1 1"/>${estacion ? ESTACION : ''}
    </body>`;
}

/** Mesa de aire de 60×60 cm (vidrio) con caza y objetivo flotando; webcam cenital a 1,2 m. */
export function mesaRpo(dt = 0.002) {
  return `<mujoco model="mesa_rpo">
  <compiler angle="radian"/>
  <option timestep="${dt}" integrator="implicitfast"/>
  <worldbody>
    <light pos="0 0 2" dir="0 0 -1"/>
    <geom name="suelo" type="plane" size="2 2 0.1" rgba="0.2 0.22 0.26 1" pos="0 0 -0.75"/>
    <geom name="vidrio" type="box" pos="0 0 -0.005" size="0.3 0.3 0.005" rgba="0.6 0.8 0.9 0.4" friction="0 0 0"/>
    <geom name="borde_n" type="box" pos="0 0.31 0.02" size="0.32 0.01 0.02" rgba="0.3 0.3 0.3 1"/>
    <geom name="borde_s" type="box" pos="0 -0.31 0.02" size="0.32 0.01 0.02" rgba="0.3 0.3 0.3 1"/>
    <geom name="borde_e" type="box" pos="0.31 0 0.02" size="0.01 0.3 0.02" rgba="0.3 0.3 0.3 1"/>
    <geom name="borde_o" type="box" pos="-0.31 0 0.02" size="0.01 0.3 0.02" rgba="0.3 0.3 0.3 1"/>
    <site name="camara" pos="0 0 1.2" xyaxes="0 0 -1 0 1 0"/>
    ${cazaXml('mesa')}
    ${objetivoXml('mesa')}
  </worldbody>
  <actuator>
    ${VALVULAS.slice(0, 8).map((_, i) => `<motor name="valvula_${i}" site="valvula_${i}" gear="0 0 ${EMPUJE} 0 0 0" ctrlrange="0 1" ctrllimited="true"/>`).join('\n    ')}
    <motor name="rueda" joint="rueda" gear="1" ctrlrange="${-RUEDA_MAX} ${RUEDA_MAX}" ctrllimited="true"/>
  </actuator>
  <sensor>
    <gyro name="giro" site="imu"/><accelerometer name="acel" site="imu"/>
    <rangefinder name="tof" site="tof" cutoff="1.2"/>
    <framepos name="pos_sonda" objtype="site" objname="sonda"/><framepos name="pos_puerto" objtype="site" objname="puerto"/>
    <framelinvel name="vel_caza" objtype="body" objname="caza"/><framelinvel name="vel_objetivo" objtype="body" objname="objetivo"/>
    <jointvel name="vel_rueda" joint="rueda"/>
  </sensor>
</mujoco>`;
}

/**
 * Modo orbital: sin gravedad y sin mesa; el caza (6 GDL, 12 válvulas) se mueve en el marco de Hill del objetivo
 * (x radial, y a lo largo de la órbita, z normal). La aceleración de Hill se aplica en cada paso (OrbitalHill).
 */
export function orbitaRpo(dt = 0.02, real = false, estacion = false) {
  // «real»: la cámara va en el morro del caza (navegación relativa, con la luz del Sol); si no, cenital a 6 m
  return `<mujoco model="${estacion ? 'orbita_estacion' : real ? 'orbita_real' : 'orbita_rpo'}">
  <compiler angle="radian"/>
  <option timestep="${dt}" integrator="RK4" gravity="0 0 0"><flag contact="enable"/></option>
  <worldbody>
    <light pos="0 0 10" dir="0 0 -1"/>
    ${real ? '' : '<site name="camara" pos="0 0 6" xyaxes="0 0 -1 0 1 0"/>'}
    ${cazaXml('orbita', real)}
    ${objetivoXml('orbita', estacion)}
  </worldbody>
  <actuator>
    ${VALVULAS.map((_, i) => `<motor name="valvula_${i}" site="valvula_${i}" gear="0 0 ${EMPUJE} 0 0 0" ctrlrange="0 1" ctrllimited="true"/>`).join('\n    ')}
    <motor name="rueda" joint="rueda" gear="1" ctrlrange="${-RUEDA_MAX} ${RUEDA_MAX}" ctrllimited="true"/>
  </actuator>
  <sensor>
    <gyro name="giro" site="imu"/><accelerometer name="acel" site="imu"/>
    <rangefinder name="tof" site="tof" cutoff="2"/>
    <framepos name="pos_sonda" objtype="site" objname="sonda"/><framepos name="pos_puerto" objtype="site" objname="puerto"/>
    <framelinvel name="vel_caza" objtype="body" objname="caza"/>
    <jointvel name="vel_rueda" joint="rueda"/>
  </sensor>
</mujoco>`;
}

/**
 * Dos cazas a la vez (hito 10): una estación con dos puertos, uno a cada lado de la V-bar; el caza «a» llega desde
 * atrás (−y) y el «b» desde delante (+y). Cada uno con sus válvulas, su rueda, sus sensores y su espacio de
 * nombres en ROS (/a/…, /b/…). Dinámica de Hill, como orbita_rpo.
 */
export function orbitaDos(dt = 0.02) {
  const caza = (p: string) => {
    const n = (x: string) => `${p}_${x}`;
    return {
      actuadores: `${VALVULAS.map((_, i) => `<motor name="${n(`valvula_${i}`)}" site="${n(`valvula_${i}`)}" gear="0 0 ${EMPUJE} 0 0 0" ctrlrange="0 1" ctrllimited="true"/>`).join('\n    ')}
    <motor name="${n('rueda')}" joint="${n('rueda')}" gear="1" ctrlrange="${-RUEDA_MAX} ${RUEDA_MAX}" ctrllimited="true"/>`,
      sensores: `<gyro name="${n('giro')}" site="${n('imu')}"/><accelerometer name="${n('acel')}" site="${n('imu')}"/>
    <rangefinder name="${n('tof')}" site="${n('tof')}" cutoff="2"/>
    <framepos name="${n('pos_sonda')}" objtype="site" objname="${n('sonda')}"/><framepos name="${n('pos_puerto')}" objtype="site" objname="puerto_${p}"/>
    <framelinvel name="${n('vel_caza')}" objtype="body" objname="${n('caza')}"/>
    <jointvel name="${n('vel_rueda')}" joint="${n('rueda')}"/>`,
    };
  };
  const a = caza('a');
  const b = caza('b');
  return `<mujoco model="orbita_dos">
  <compiler angle="radian"/>
  <option timestep="${dt}" integrator="RK4" gravity="0 0 0"><flag contact="enable"/></option>
  <worldbody>
    <light pos="0 0 10" dir="0 0 -1"/>
    <site name="camara" pos="0 0 8" xyaxes="0 0 -1 0 1 0"/>
    ${cazaXml('orbita', false, 'a', 'pos="0 -3 0" euler="0 0 1.5708"')}
    ${cazaXml('orbita', false, 'b', 'pos="0.3 3 0" euler="0 0 -1.5708"')}
    <body name="objetivo" pos="0 0 0">
      <geom name="objetivo" type="cylinder" size="0.075 0.03" mass="1.5" rgba="0.85 0.75 0.2 1"/>
      <geom name="puerto_a" type="box" pos="0 -0.085 0" size="0.025 0.01 0.02" mass="0.02" rgba="0.3 0.3 0.3 1"/>
      <site name="puerto_a" pos="0 -0.095 0" size="0.004"/>
      <geom name="puerto_b" type="box" pos="0 0.085 0" size="0.025 0.01 0.02" mass="0.02" rgba="0.3 0.3 0.3 1"/>
      <site name="puerto_b" pos="0 0.095 0" size="0.004"/>
      <site name="marca_objetivo" pos="0 0 0.031" size="0.03" type="box" rgba="1 1 1 1"/>
    </body>
  </worldbody>
  <actuator>
    ${a.actuadores}
    ${b.actuadores}
  </actuator>
  <sensor>
    ${a.sensores}
    ${b.sensores}
  </sensor>
</mujoco>`;
}

/**
 * Escena orbital «de verdad» (hito 7): la misma que orbitaRpo, pero el objetivo sigue una órbita propagada con J2,
 * arrastre y radiación, la aceleración relativa es la exacta, el caza gasta propelente y lleva star tracker,
 * sensor solar, magnetómetro, GNSS y una cámara de navegación en el morro.
 */
export function orbitaReal(dt = 0.02) {
  return orbitaRpo(dt, true);
}

/** La órbita «de verdad» con una maqueta de estación alrededor del puerto (hito 13). */
export function orbitaEstacion(dt = 0.02) {
  return orbitaRpo(dt, true, true);
}

/** Movimiento medio del objetivo (órbita circular de 400 km). */
export const N_LEO = Math.sqrt(398600.4418e9 / (6778137 ** 3));

/** Aceleración de Hill (Clohessy-Wiltshire) del caza respecto al objetivo, en el marco LVLH. */
export function hillAccel(p: ArrayLike<number>, v: ArrayLike<number>, n = N_LEO): [number, number, number] {
  return [3 * n * n * p[0] + 2 * n * v[1], -2 * n * v[0], -n * n * p[2]];
}

// ---------------------------------------------------------------- lógica del laboratorio

export type RpoSalida = SalidaLab | SalidaEspacio;
export interface SalidaLab {
  topic: string;
  /** Cuerpo de MuJoCo de una pose (para el registro con la verdad). */
  cuerpo?: string;
  /** Qué publicar: la pose cenital de un cuerpo, la lectura del ToF o el estado de acople. */
  tipo: 'pose' | 'tof' | 'acople';
  stamp: number;
  p?: [number, number, number];
  q?: [number, number, number, number];
  range?: number;
  acoplado?: boolean;
}

/** Tiempo sin órdenes de válvulas tras el que se cierran todas (como el «watchdog» del ESP32 del robot real). */
const WATCHDOG = 0.5;

/** Cámara cenital (webcam + ArUco): ruido de posición [m] y de rumbo [rad], y retardo [s]. Aleatorizable. */
export interface CamaraCenital {
  sigma: number;
  sigmaRumbo: number;
  latencia: number;
}

export class RpoLab {
  camara: CamaraCenital = { sigma: 0.002, sigmaRumbo: (0.3 * Math.PI) / 180, latencia: 0.05 };
  mascara = 0;
  rueda = 0;
  acoplado = false;
  private ultimaOrden = -Infinity;
  private desdeRos = false;
  private cola: RpoSalida[] = [];
  private nextCam = 0;
  private nextTof = 0;
  private readonly cazaId: number;
  private masa: number;
  /** Entorno orbital «de verdad» (escena orbita_real), o null con CW / en la mesa. */
  readonly espacio: EspacioOrbital | null;

  constructor(
    private readonly sim: Sim,
    private readonly rng: Rng,
    readonly modo: 'mesa' | 'orbita',
    opciones: {
      espacio?: Partial<OpcionesEspacio> | boolean;
      fallos?: Fallos;
      /** Prefijo del caza en la escena («a» → a_caza, a_valvula_0…) y espacio de nombres en ROS (/a/…). */
      prefijo?: string;
      /** Giro [rad] que se suma al rumbo medido del objetivo para que su +x apunte hacia fuera del puerto de este caza. */
      puertoGiro?: number;
    } = {},
  ) {
    this.prefijo = opciones.prefijo ?? '';
    this.puertoGiro = opciones.puertoGiro ?? 0;
    this.fallos = opciones.fallos ?? null;
    this.espacio = opciones.espacio && modo === 'orbita' ? new EspacioOrbital(sim, rng.fork('espacio'), opciones.espacio === true ? {} : opciones.espacio) : null;
    this.cazaId = sim.bodies.get(this.n('caza'))!;
    this.masa = this.masaSubarbol();
  }

  /** Masa del caza con todo lo que lleva colgado (rueda, sonda), leída del modelo. */
  private masaSubarbol(): number {
    const bm = this.sim.model.body_mass as Float64Array;
    const parent = this.sim.model.body_parentid as Int32Array;
    let m = 0;
    for (let b = 0; b < bm.length; b++) {
      let a = b;
      while (a > 0 && a !== this.cazaId) a = parent[a];
      if (a === this.cazaId) m += bm[b];
    }
    return m;
  }

  /** Tras cambiar la masa del caza en el modelo (aleatorización): vuelve a leerla. */
  releerMasa() {
    this.masa = this.masaSubarbol();
  }

  get masaCaza() {
    return this.masa;
  }

  /** Órdenes desde ROS (con watchdog) o desde la interfaz (sin él). */
  ordenar(mascara: number, desdeRos: boolean) {
    this.mascara = mascara;
    this.desdeRos = desdeRos;
    this.ultimaOrden = this.sim.time;
  }

  private readonly fallos: Fallos | null;
  readonly prefijo: string;
  private readonly puertoGiro: number;
  /** Nombre en MuJoCo de una pieza de este caza. */
  n(x: string) {
    return this.prefijo ? `${this.prefijo}_${x}` : x;
  }
  /** Espacio de nombres ROS de este caza ('' o '/a'). */
  get ns() {
    return this.prefijo ? `/${this.prefijo}` : '';
  }
  /** Válvulas que empujaron en el último paso (con fallos y propelente): la verdad, para depurar. */
  mascaraEfectiva = 0;
  /** Par de la rueda aplicado en el último paso [N·m] (con fallos y saturación). */
  parRueda = 0;
  private actuadoresPublicados = { mascara: -1, par: NaN, t: -Infinity };
  /**
   * Telemetría de actuadores (hito 17, para el espejo): lo aplicado de verdad y cuándo, si ha cambiado o cada 0,1 s.
   * Llamar tras aplicar(); devuelve [máscara, par] o null.
   */
  actuadoresNuevos(t: number): [number, number] | null {
    const a = this.actuadoresPublicados;
    if (this.mascaraEfectiva === a.mascara && this.parRueda === a.par && t - a.t < 0.1 - 1e-9) return null;
    this.actuadoresPublicados = { mascara: this.mascaraEfectiva, par: this.parRueda, t };
    return [this.mascaraEfectiva, this.parRueda];
  }

  /**
   * Antes de cada paso: válvulas (con las atascadas y el propelente que quede), rueda (parada o saturada) y, en
   * órbita, la aceleración relativa (CW o la exacta) y los pares externos.
   */
  /** Impulso pendiente (Δv en el marco del caza) y Δv total pedido así [m/s]. */
  private impulsoPendiente: number[] | null = null;
  impulsos = 0;
  /** Pide un impulso Δv [m/s] en el marco del caza (solo en órbita): se aplica en el paso siguiente. */
  impulso(dv: ArrayLike<number>) {
    this.impulsoPendiente = [dv[0], dv[1], dv[2]];
  }

  aplicar() {
    const s = this.sim;
    if (this.desdeRos && s.time - this.ultimaOrden > WATCHDOG) this.mascara = 0;
    let mascara = this.fallos ? this.fallos.mascara(this.mascara) : this.mascara;
    if (this.espacio) {
      const r = this.espacio.consumir(mascara, s.dt, EMPUJE, this.masa);
      mascara = r.mascara;
      this.masa -= r.dm;
    }
    this.mascaraEfectiva = mascara;
    const n = this.modo === 'mesa' ? 8 : 12;
    for (let i = 0; i < n; i++) s.setCtrl(this.n(`valvula_${i}`), (mascara >> i) & 1);
    let par = Math.max(-RUEDA_MAX, Math.min(RUEDA_MAX, this.rueda));
    if (this.fallos?.ruedaParada) par = 0;
    if (this.espacio) {
      // rueda saturada: a la velocidad máxima ya no puede acelerar más en ese sentido
      const w = s.sensor(this.n('vel_rueda'))[0];
      if ((w >= RUEDA_VEL_MAX && par > 0) || (w <= -RUEDA_VEL_MAX && par < 0)) par = 0;
    }
    s.setCtrl(this.n('rueda'), par);
    this.parRueda = par;
    if (this.modo === 'orbita') {
      const xp = s.data.xipos as Float64Array; // centro de masas del cuerpo
      const p = [xp[3 * this.cazaId], xp[3 * this.cazaId + 1], xp[3 * this.cazaId + 2]];
      const v = s.sensor(this.n('vel_caza'));
      const a = this.espacio ? this.espacio.aceleracion(p, v, this.masa) : hillAccel(p, v);
      const f = s.data.xfrc_applied as Float64Array;
      // impulso pedido al controlador de propulsión (/caza/impulso): Δv en el marco del caza, en un solo paso
      // (como un controlador que temporiza las válvulas en milisegundos: por debajo del paso de la física)
      const dv = this.impulsoPendiente;
      this.impulsoPendiente = null;
      const R = s.data.xmat as Float64Array;
      const o = 9 * this.cazaId;
      const dvMundo = dv ? [0, 1, 2].map((r) => R[o + 3 * r] * dv[0] + R[o + 3 * r + 1] * dv[1] + R[o + 3 * r + 2] * dv[2]) : [0, 0, 0];
      if (dv) {
        this.impulsos += Math.hypot(dv[0], dv[1], dv[2]);
        if (this.espacio) this.espacio.dv += Math.hypot(dv[0], dv[1], dv[2]);
      }
      for (let k = 0; k < 3; k++) f[6 * this.cazaId + k] = this.masa * (a[k] + dvMundo[k] / s.dt);
      if (this.espacio) {
        const tau = this.espacio.pares();
        for (let k = 0; k < 3; k++) f[6 * this.cazaId + 3 + k] = tau[k];
      }
    }
  }

  private pose(cuerpo: string): { p: [number, number, number]; q: [number, number, number, number] } {
    const b = this.sim.bodyPose(cuerpo);
    return { p: b.p, q: [b.q[1], b.q[2], b.q[3], b.q[0]] };
  }

  /** Después de cada paso: cámara cenital (30 Hz, 50 ms de retardo, σ 2 mm y 0,3°), ToF (50 Hz) y acople. */
  medir(): RpoSalida[] {
    const s = this.sim;
    const out: RpoSalida[] = [];
    // escena orbital «de verdad»: el objetivo avanza con la física (esto se llama una vez tras cada paso)
    this.espacio?.avanzar();
    const perdido = (x: string) => !!this.fallos?.perdido(x);
    if (s.time + 1e-12 >= this.nextCam) {
      this.nextCam += 1 / 30;
      for (const cuerpo of ['caza', 'objetivo']) {
        const nombre = cuerpo === 'caza' ? this.n('caza') : 'objetivo';
        const { p, q: q0 } = this.pose(nombre);
        // el objetivo, girado para que su +x salga del puerto de este caza (con dos puertos, cada caza el suyo)
        const g = cuerpo === 'objetivo' ? this.puertoGiro : 0;
        const q: [number, number, number, number] = g
          ? [q0[0] * Math.cos(g / 2) + q0[1] * Math.sin(g / 2), q0[1] * Math.cos(g / 2) - q0[0] * Math.sin(g / 2), q0[2] * Math.cos(g / 2) + q0[3] * Math.sin(g / 2), q0[3] * Math.cos(g / 2) - q0[2] * Math.sin(g / 2)]
          : q0;
        const yawErr = this.camara.sigmaRumbo * this.rng.gauss();
        // ruido de posición y un pequeño giro alrededor de z (lo que da un marcador ArUco visto desde arriba)
        const dq: [number, number, number, number] = [0, 0, Math.sin(yawErr / 2), Math.cos(yawErr / 2)];
        const qn: [number, number, number, number] = [
          dq[3] * q[0] + dq[0] * q[3] + dq[1] * q[2] - dq[2] * q[1],
          dq[3] * q[1] - dq[0] * q[2] + dq[1] * q[3] + dq[2] * q[0],
          dq[3] * q[2] + dq[0] * q[1] - dq[1] * q[0] + dq[2] * q[3],
          dq[3] * q[3] - dq[0] * q[0] - dq[1] * q[1] - dq[2] * q[2],
        ];
        this.cola.push({ topic: `${this.ns}/${cuerpo}/pose_cenital`, cuerpo: nombre, tipo: 'pose', stamp: s.time, p: [p[0] + this.camara.sigma * this.rng.gauss(), p[1] + this.camara.sigma * this.rng.gauss(), p[2]], q: qn });
      }
    }
    // la imagen tarda 50 ms en llegar
    while (this.cola.length && this.cola[0].stamp <= s.time - this.camara.latencia + 1e-12) {
      const m = this.cola.shift()!;
      if (!perdido('camara')) out.push(m);
    }
    if (s.time + 1e-12 >= this.nextTof) {
      this.nextTof += 1 / 50;
      const r = s.sensor(this.n('tof'))[0];
      const range = r < 0 ? Infinity : r + 0.003 * this.rng.gauss();
      if (!perdido('tof')) out.push({ topic: `${this.ns}/caza/tof`, tipo: 'tof', stamp: s.time, range });
    }
    // acople: la sonda dentro del puerto (< 1 cm) con poca velocidad relativa
    const d = Math.hypot(...[0, 1, 2].map((k) => s.sensor(this.n('pos_sonda'))[k] - s.sensor(this.n('pos_puerto'))[k]));
    const vc = s.sensor(this.n('vel_caza'));
    const vo = s.sensors.has('vel_objetivo') ? s.sensor('vel_objetivo') : [0, 0, 0];
    const vrel = Math.hypot(vc[0] - vo[0], vc[1] - vo[1], vc[2] - vo[2]);
    const ahora = d < 0.012 && vrel < 0.05;
    if (ahora !== this.acoplado) {
      this.acoplado = ahora;
      out.push({ topic: `${this.ns}/acople`, tipo: 'acople', stamp: s.time, acoplado: ahora });
    }
    if (this.espacio) out.push(...this.espacio.medir(perdido));
    return out;
  }
}
