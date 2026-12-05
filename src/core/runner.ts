// Bucle de simulación con sensores y publicación ROS 2, común al Web Worker (navegador) y al modo sin
// interfaz (Node). No depende del DOM ni de Three.js.
import { Sim } from './sim';
import { Rng } from './rng';
import { ForceTorque, Gps, Imu, Lidar, Lidar3D, MEMS_IMU, Touch, WRIST_FT } from './sensors';
import { TrajectoryFollower } from './trajectory';
import { RpoLab, RpoSalida, valvulasPara } from './rpo';
import { Fallos } from './fallos';
import { construirEscena, type EscenaConstruida, type EscenarioV2 } from '../escenarios/escenario';
import { SensoresMontados, type Montaje } from '../sensores/montaje';
import { LabCubesat, type MedidaCubesat } from './espacio/cubesat';
import { LabServicio } from './espacio/servicio';
import { AutopilotoCrazyflie } from './dron';
import { crearTarea } from './tareas';
import { EstimadorCrazyflie } from './estimador';
import { HardwareImperfecto } from './imperfecciones';
import { ajustarContactos } from './contactos';
import { Vigilante } from './vigilante';
import { MarchaGo2 } from './cuadrupedo';
import { Politica, type PesosPolitica } from './politica';
import { lector } from '../modelos/biblioteca';
import type { Contrato } from '../sensores/contrato';
import { lidar3dDesdeParametros, topicDe, type FichaSensor } from '../sensores/catalogo';
import vlp16 from '../../sensores/vlp16.json';
const VLP16_FICHA = vlp16 as unknown as FichaSensor;
import { Command, STOP, Vehicle, vehicleFor } from './vehicles';
import { encodeString, encodeUInt16, encodePointCloud2, encodeMagneticField, encodeQuaternionStamped, encodeVector3Stamped, encodeFloat32, encodeWrenchStamped, encodeBool, encodePoseStamped, encodeRange, encodeClock, encodeJointState, TrajectoryPoint, encodeImu, encodeLaserScan, encodeNavSatFix, encodeOdometry, encodeTf, Tf, toTime, TYPES } from '../ros/msgs';

export { SCENES } from './escenas';

/** Lo mínimo que necesita el bucle para publicar (lo cumplen RosBridge y los dobles de prueba). */
export interface Publisher {
  publish(topic: string, type: string, payload: Uint8Array, stampNs: bigint): Promise<boolean>;
}

/** Si ROS deja de mandar /cmd_vel durante este tiempo (simulado), el vehículo se para (o se queda en el sitio). */
const CMD_TIMEOUT = 0.5;
/** Origen geodésico del mundo para el GPS (genérico: no es ningún lugar real concreto). */
export const GEO_ORIGIN = { lat: 45.0, lon: 0.0, alt: 100.0 };

const ns = (t: number) => BigInt(Math.round(t * 1e9));

export class SimRunner {
  cmd: Command = STOP;
  lastScan: Float32Array | null = null;
  ros: Publisher | null = null;
  private lastCmd = -Infinity;
  private cmdFromRos = false;
  private readonly staticFrames: { child: string; p: number[]; q: number[] }[];
  /** Articulaciones que se publican en /joint_states (todas las de 1 GDL con nombre) y seguidor de trayectorias. */
  readonly jointNames: string[];
  readonly follower = new TrajectoryFollower();
  private nextJointState = 0;
  /** Periodo de /joint_states (s): 100 Hz por defecto; hasta 1 kHz para lazos de ros2_control. */
  jointStatePeriod = 0.01;
  /**
   * Lockstep: cada `periodo` s simulados la simulación espera un mando (de ROS) antes de seguir. El
   * controlador responde una vez por periodo a los sensores, así que el resultado no depende de lo que tarde.
   */
  private lock: { periodo: number; siguiente: number; mandos: number } | null = null;
  /** Mensajes publicados en la frontera de control actual (lockstep), por si hay que reenviarlos. */
  private frontera: { topic: string; type: string; payload: Uint8Array; t: number }[] = [];
  /** Registro CSV de medidas junto a su verdad (para practicar estimación fuera de línea), o null si no se graba. */
  private registro: string[] | null = null;
  /** Última medida de cada topic del laboratorio RPO y de la IMU: para usarlas sin ROS (RL, Monte Carlo). */
  readonly ultimas = new Map<string, RpoSalida>();
  /** IMU de los cazas con prefijo (orbita_dos), cada una con su topic. */
  readonly imusExtra: { imu: Imu; topic: string }[] = [];
  /**
   * Tiempo simulado acumulado antes de esta simulación (recarga en caliente, hito 14): lo que se publica lleva
   * sellos de relojBase + sim.time, así /clock sigue adelante aunque la nueva simulación empiece en 0.
   */
  relojBase = 0;
  /** Autopiloto del Crazyflie (hito 13): consigna de posición desde ROS o el escenario. */
  dron: AutopilotoCrazyflie | null = null;
  /** Todos los Crazyflie de la escena (el primero es `dron`): cada uno con su prefijo, autopiloto y estimador. */
  readonly drones: AutopilotoCrazyflie[] = [];
  /** Tarea de demostración del escenario (src/core/tareas.ts), que corre en cada paso. */
  tarea: { paso(r: SimRunner): void; readonly estado: string } | null = null;
  private siguienteDron = 0;
  /** Servicio en órbita (hito 13): brazo en un satélite libre que captura otro. */
  servicio: LabServicio | null = null;
  /** Laboratorio del CubeSat (hito 13), si la escena lo tiene. */
  cubesat: LabCubesat | null = null;
  /** Últimas medidas del CubeSat (para usarlas sin ROS: tests, el escenario). */
  readonly ultimasCubesat = new Map<string, MedidaCubesat>();
  /** Sensores del catálogo montados en los modelos de la escena (hito 15). */
  montados: SensoresMontados | null = null;

  /** El primer laboratorio RPO (el único salvo en orbita_dos), o null. */
  get lab(): RpoLab | null {
    return this.labs[0] ?? null;
  }

  /** Espacios de nombres ROS de los cazas ('' si solo hay uno sin prefijo). */
  get prefijos(): string[] {
    return this.labs.map((l) => l.prefijo);
  }

  private labDe(prefijo = ''): RpoLab | null {
    return this.labs.find((l) => l.prefijo === prefijo) ?? null;
  }
  /** Lidar 3D giratorio (escena diferencial_3d), o null. */
  lidar3d: Lidar3D | null = null;
  /** Última nube completa del lidar 3D (para la vista). */
  ultimaNube: { stamp: number; xyz: Float32Array } | null = null;
  ultimaImu: { stamp: number; gyro: Float64Array; accel: Float64Array } | null = null;
  /** Última medida de cada IMU, por topic (/caza/imu, /a/caza/imu…). */
  readonly ultimasImu = new Map<string, { stamp: number; gyro: Float64Array; accel: Float64Array }>();
  /** Fallos inyectados (por ROS, la interfaz o un test), programados en tiempo simulado. */
  readonly fallos: Fallos

  private constructor(
    readonly sim: Sim,
    readonly scene: string,
    /** Cómo se construyó (escena base, modelos, sensores del catálogo). */
    readonly construida: EscenaConstruida,
    readonly vehicle: Vehicle | null,
    /** Laboratorio RPO (mesa de aire u órbita), si la escena lo tiene. */
    /** Laboratorios RPO de la escena: uno por caza (dos en orbita_dos). */
    readonly labs: RpoLab[],
    private readonly imu: Imu | null,
    private readonly lidar: Lidar | null,
    private readonly gps: Gps | null,
    private readonly ft: ForceTorque | null = null,
    private readonly tacto: Touch[] = [],
    fallos = new Fallos(),
  ) {
    this.fallos = fallos;
    // marcos fijos de los sensores respecto a base_link, sacados de los sites de la escena
    const rel = (site: string) => {
      const p = sim.sitePos(site);
      const b = sim.bodyPose('robot').p;
      return [p[0] - b[0], p[1] - b[1], p[2] - b[2]];
    };
    const frames: { child: string; p: number[]; q: number[] }[] = [];
    if (sim.bodies.has('robot')) {
      frames.push({ child: 'base_footprint', p: [0, 0, -sim.bodyPose('robot').p[2]], q: [0, 0, 0, 1] }); // REP-105
      if (sim.sites.has('lidar')) frames.push({ child: 'laser', p: rel('lidar'), q: [0, 0, 0, 1] });
      if (sim.sites.has('imu')) frames.push({ child: 'imu_link', p: rel('imu'), q: [0, 0, 0, 1] });
      if (sim.sites.has('lidar3d')) frames.push({ child: topicDe(VLP16_FICHA, 'nube')!.frame_id!, p: rel('lidar3d'), q: [0, 0, 0, 1] });
      // la RGB-D es una D435: base_link → camera_link aquí; el resto de sus marcos, en /tf_static (camara.worker)
      if (sim.sites.has('rgbd')) frames.push({ child: 'camera_link', p: rel('rgbd'), q: [0, 0, 0, 1] });
      if (sim.sites.has('camara')) {
        // cámara de navegación (no es de catálogo): sus marcos no chocan con los de la D435 (camera_link…)
        frames.push({ child: 'camara_link', p: rel('camara'), q: [0, 0, 0, 1] });
        frames.push({ child: 'camara_optical', p: rel('camara'), q: [-0.5, 0.5, -0.5, 0.5] }); // z adelante, x derecha, y abajo
      }
    }
    // robot móvil de la biblioteca: base_link → marco de cada sensor montado (el frame_id de su driver)
    const d = construida.diferencial;
    if (d && sim.bodies.has(d.base)) {
      const b = sim.bodyPose(d.base);
      const [w, x, y, z] = [b.q[0], b.q[1], b.q[2], b.q[3]];
      const Rb = [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y), 2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x), 2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)];
      // base_footprint (REP-105): lo piden el collision_monitor y los costmaps de Nav2; en el URDF es su raíz
      if (sim.bodies.has('base_footprint') && d.base !== 'base_footprint') {
        const f = sim.bodyPose('base_footprint').p;
        const dp = [f[0] - b.p[0], f[1] - b.p[1], f[2] - b.p[2]];
        frames.push({ child: 'base_footprint', p: [0, 1, 2].map((c) => Rb[c] * dp[0] + Rb[3 + c] * dp[1] + Rb[6 + c] * dp[2]), q: [0, 0, 0, 1] });
      }
      for (const m of construida.montajes) {
        const t = m.ficha.ros.topics.find((x) => x.frame_id);
        if (!t || !sim.sites.has(m.site)) continue;
        const p = sim.sitePos(m.site);
        const dp = [p[0] - b.p[0], p[1] - b.p[1], p[2] - b.p[2]];
        frames.push({ child: t.frame_id!, p: [0, 1, 2].map((c) => Rb[c] * dp[0] + Rb[3 + c] * dp[1] + Rb[6 + c] * dp[2]), q: [0, 0, 0, 1] });
      }
    }
    this.staticFrames = frames;
    this.vigilante = new Vigilante(sim);
    // 2 = slide, 3 = hinge (las libres y las esféricas no van en JointState); solo en escenas con brazo
    // brazos (el propio y los de la biblioteca de modelos): las articulaciones con actuador, en /joint_states
    this.jointNames = sim.actuators.has('art_1') ? [...sim.joints].filter(([, j]) => j.type >= 2).map(([n]) => n) : construida.conModelos ? [...sim.actuadorDe.keys(), ...Object.keys(construida.alias ?? {})] : [];
  }

  /** Actuador de una articulación (por su nombre, o el de un actuador con el mismo nombre), o null. */
  actuador(n: string): string | null {
    return this.sim.actuators.has(n) ? n : (this.sim.actuadorDe.get(n) ?? null);
  }

  /** Trayectoria articular recibida (por ROS o desde la interfaz): empieza ya, en tiempo simulado. */
  followTrajectory(names: string[], points: TrajectoryPoint[]) {
    const known = names.filter((n) => this.actuador(n));
    if (!known.length) return;
    this.mandoRos();
    this.follower.start(names, points, this.sim.time, (n) => (this.sim.joints.has(n) ? this.sim.joint(n).q : 0));
  }

  /**
   * Simulación de una escena predefinida («diferencial»), un modelo solo («modelo:ur5e»), un escenario guardado
   * («escenario:<nombre>», de escenarios/) o un escenario v2 ya cargado (hito 14).
   */
  static async create(def: string | EscenarioV2, seed = 1): Promise<SimRunner> {
    const c = await construirEscena(def);
    const scene = typeof def === 'string' ? def : def.nombre;
    const sim = await Sim.fromXml(c.xml, c.archivos);
    const montajes: Montaje[] = c.montajes;
    // postura inicial de los modelos que la dan en su ficha (articulación → valor; también su consigna)
    for (const [j, q] of Object.entries(c.posturas ?? {}))
      if (sim.joints.has(j)) {
        sim.qpos[sim.joints.get(j)!.qpos] = q;
        const a = sim.actuadorDe.get(j) ?? (sim.actuators.has(j) ? j : null);
        if (a) sim.setCtrl(a, q);
      }
    if (c.posturas && Object.keys(c.posturas).length) sim.forward();
    if (c.keyframe) {
      // postura inicial: el primer keyframe de los modelos (en Menagerie, «home»), posiciones y consignas
      const m = sim.model as unknown as { nkey: number; nq: number; nu: number; key_qpos: Float64Array; key_ctrl: Float64Array };
      if (m.nkey > 0) {
        // los cuerpos libres conservan la x, y de su colocación en el escenario (el keyframe trae la de su fichero:
        // con dos drones, los dos acabarían en el origen); la altura y la orientación, las del keyframe
        const mj = sim.model as unknown as { njnt: number; jnt_type: Int32Array; jnt_qposadr: Int32Array };
        const xy: [number, number, number][] = [];
        for (let j = 0; j < mj.njnt; j++) if (mj.jnt_type[j] === 0) xy.push([mj.jnt_qposadr[j], sim.qpos[mj.jnt_qposadr[j]], sim.qpos[mj.jnt_qposadr[j] + 1]]);
        sim.qpos.set(m.key_qpos.subarray(0, m.nq));
        for (const [a, x, y] of xy) {
          sim.qpos[a] += x - m.key_qpos[a] === 0 ? 0 : x - m.key_qpos[a];
          sim.qpos[a + 1] += y - m.key_qpos[a + 1] === 0 ? 0 : y - m.key_qpos[a + 1];
        }
        sim.ctrl.set(m.key_ctrl.subarray(0, m.nu));
        sim.forward();
      }
    }
    // velocidades iniciales de los cuerpos libres (escenarios v2): lineal en el mundo, angular en el cuerpo
    for (const x of c.inicial ?? []) {
      const m = sim.model as unknown as { jnt_bodyid: Int32Array; jnt_type: Int32Array };
      const b = sim.bodies.get(x.cuerpo);
      const j = [...sim.joints.values()].find((_, i) => m.jnt_type[i] === 0 && m.jnt_bodyid[i] === b);
      if (b === undefined || !j) throw new Error(`inicial: «${x.cuerpo}» no es un cuerpo libre`);
      if (x.v) sim.qvel.set(x.v, j.dof);
      if (x.w) sim.qvel.set(x.w, j.dof + 3);
    }
    if (c.inicial?.length) sim.forward();
    // postura dada en el escenario (el editor la guarda al mover las articulaciones): tras el keyframe
    if (Object.keys(c.posturasColocadas ?? {}).length) {
      for (const [j, q] of Object.entries(c.posturasColocadas!))
        if (sim.joints.has(j)) {
          sim.qpos[sim.joints.get(j)!.qpos] = q;
          const a = sim.actuadorDe.get(j) ?? (sim.actuators.has(j) ? j : null);
          if (a) sim.setCtrl(a, q);
        }
      sim.forward();
    }
    const rng = new Rng(seed);
    const imu = sim.sensors.has('giro') ? new Imu({ gyro: 'giro', accel: 'acel', rate: 200, ...MEMS_IMU }, rng) : null;
    const lidar = sim.sites.has('lidar')
      ? new Lidar({ site: 'lidar', body: 'robot', rate: 10, beams: 360, fov: 2 * Math.PI, layers: [0], rangeMin: 0.08, rangeMax: 12, sigma: 0.01, dropout: 0.02, resolution: 0.001 }, rng.fork('lidar'))
      : null;
    const gps = sim.sensors.has('gps') ? new Gps({ pos: 'gps', rate: 5, sigmaH: 0.5, sigmaV: 1.0, tau: 30, sigmaBias: 1.0, latency: 0.1 }, rng.fork('gps')) : null;
    const fallos = new Fallos();
    const lab = sim.bodies.has('caza') ? new RpoLab(sim, rng.fork('rpo'), sim.joints.has('caza_x') ? 'mesa' : 'orbita', { fallos, espacio: c.base === 'orbita_real' || c.base === 'orbita_estacion' }) : null;
    // varios cazas (orbita_dos): uno por prefijo, cada uno con su puerto de la estación
    const labs = lab
      ? [lab]
      : ['a', 'b']
          .filter((p) => sim.bodies.has(`${p}_caza`))
          .map((p) => new RpoLab(sim, rng.fork(`rpo/${p}`), 'orbita', { fallos, prefijo: p, puertoGiro: p === 'a' ? -Math.PI / 2 : Math.PI / 2 }));
    const ft = sim.sensors.has('fuerza_muneca') ? new ForceTorque({ force: 'fuerza_muneca', torque: 'par_muneca', ...WRIST_FT }, rng.fork('ft')) : null;
    const tacto = ['tacto_izq', 'tacto_der']
      .filter((n) => sim.sensors.has(n))
      .map((n) => new Touch({ sensor: n, rate: 100, relNoise: 0.05, floorNoise: 0.02, threshold: 0.1, resolution: 0.01 }, rng.fork(n)));
    const runner = new SimRunner(sim, scene, c, vehicleFor(sim, rng.fork('vehiculo'), c.diferencial), labs, imu, lidar, gps, ft, tacto, fallos);
    // política entrenada de la marcha (hito 17): la del Go2, si la ficha la trae y está en la biblioteca
    if (c.politica && runner.vehicle instanceof MarchaGo2) {
      const datos = await lector()(c.politica).catch(() => null);
      if (datos) runner.vehicle.politica = new Politica(JSON.parse(new TextDecoder().decode(datos)) as PesosPolitica);
    }
    for (const l of labs)
      if (l.prefijo) runner.imusExtra.push({ imu: new Imu({ gyro: l.n('giro'), accel: l.n('acel'), rate: 200, ...MEMS_IMU }, rng.fork(`imu/${l.prefijo}`)), topic: `${l.ns}/caza/imu` });
    // en órbita «de verdad», el giróscopo mide el giro inercial: el del caza en LVLH más el del propio LVLH
    if (imu && lab?.espacio) imu.giroExtra = () => lab.espacio!.giroMarco();
    // el lidar 3D de las escenas es una VLP-16 del catálogo (sensores/vlp16.json): su hoja de datos y su driver
    if (sim.sites.has('lidar3d')) runner.lidar3d = new Lidar3D({ site: 'lidar3d', body: 'robot', ...lidar3dDesdeParametros(VLP16_FICHA.parametros) }, rng.fork('lidar3d'));
    if (montajes.length) runner.montados = new SensoresMontados(sim, montajes, rng.fork('catalogo'));
    if (sim.bodies.has('cubesat')) runner.cubesat = new LabCubesat(sim, rng.fork('cubesat'));
    // Crazyflie (uno o varios, con prefijo): autopiloto y estimador de a bordo (IMU y Lighthouse), como el
    // firmware: cada uno vuela con lo que estima
    for (const [nombre] of sim.bodies)
      if (nombre.endsWith('cf2')) {
        const p = nombre.slice(0, -3);
        const d = new AutopilotoCrazyflie(sim, p);
        d.estimador = new EstimadorCrazyflie(sim, nombre, rng.fork(p ? `dron/${p}` : 'dron'));
        runner.drones.push(d);
      }
    runner.dron = runner.drones.find((d) => !d.prefijo) ?? runner.drones[0] ?? null;
    if (c.tarea) runner.tarea = crearTarea(c.tarea, runner);
    if (c.contactos) ajustarContactos(sim, c.contactos);
    if (c.imperfecciones) runner.hardware = new HardwareImperfecto(c.imperfecciones, rng.fork('hardware'));
    if (sim.bodies.has('servicio') && sim.bodies.has('cliente')) runner.servicio = new LabServicio(sim, rng.fork('servicio'));
    return runner;
  }

  /** Mando desde el teclado o la interfaz. */
  setCommand(c: Command) {
    this.cmd = c;
    this.cmdFromRos = false;
    // en el laboratorio RPO el teclado abre válvulas: fuerza en el marco del caza y par en z
    this.lab?.ordenar(valvulasPara(c.v[0], c.v[1], c.w), false);
  }

  /** Empieza a grabar medidas y verdad en CSV. */
  startRecording() {
    this.registro = ['t,sensor,medida_1,medida_2,medida_3,medida_4,medida_5,medida_6,verdad_1,verdad_2,verdad_3,verdad_4,verdad_5,verdad_6'];
  }

  /** Termina la grabación y devuelve el CSV. */
  stopRecording(): string {
    const csv = (this.registro ?? []).join('\n') + '\n';
    this.registro = null;
    return csv;
  }

  private row(t: number, sensor: string, medida: ArrayLike<number>, verdad: ArrayLike<number>) {
    if (!this.registro) return;
    const pad = (a: ArrayLike<number>) => Array.from({ length: 6 }, (_, i) => (i < a.length && Number.isFinite(a[i]) ? Number(a[i].toPrecision(8)) : ''));
    this.registro.push([Number(t.toFixed(4)), sensor, ...pad(medida), ...pad(verdad)].join(','));
  }

  /** Activa (periodo en s) o desactiva (null) el lockstep. El primer periodo no espera: aún no hay sensores. */
  setLockstep(periodo: number | null) {
    this.lock = periodo ? { periodo, siguiente: this.sim.time + periodo, mandos: 0 } : null;
  }

  /** En lockstep: false si el periodo de control actual ya ha llegado y aún falta su mando. */
  puedeAvanzar(): boolean {
    const l = this.lock;
    if (!l || this.sim.time + 1e-12 < l.siguiente) return true;
    if (l.mandos === 0) return false;
    l.mandos--;
    this.frontera = [];
    l.siguiente += l.periodo;
    return true;
  }

  /**
   * Cuenta un mando recibido de ROS (para el lockstep). Como mucho uno por frontera: un duplicado (respuesta a
   * un reenvío) no debe dejar pasar la frontera siguiente sin su propio mando.
   */
  private mandoRos() {
    if (this.lock) this.lock.mandos = 1;
  }

  /**
   * En lockstep, reenvía lo publicado en la frontera actual (mismo sello). Sirve cuando un mensaje no salió (al
   * principio, Dársena aún no conoce el hash del tipo) o se perdió: sin él el controlador no responde nunca.
   */
  reenviarFrontera(): number {
    if (!this.ros) return 0;
    for (const m of this.frontera) void this.ros.publish(m.topic, m.type, m.payload, ns(m.t));
    return this.frontera.length;
  }

  /** ¿Es un mando atrasado (con sello anterior a la frontera que se espera)? Entonces se ignora del todo. */
  /** Vigilante de contactos y estabilidad (hito 17): avisos en /darsena/avisos. */
  readonly vigilante: Vigilante;
  /** Imperfecciones del hardware real en los mandos de ROS (escenario «imperfecciones»), o null. */
  hardware: HardwareImperfecto | null = null;

  private atrasado(stamp?: number) {
    const l = this.lock;
    return !!l && stamp !== undefined && stamp < l.siguiente - l.periodo / 2;
  }

  /**
   * Mandos articulares desde ROS (/joint_commands, sensor_msgs/JointState, como topic_based_ros2_control):
   * posición si viene; si no, velocidad integrada sobre la consigna actual. Cancela la trayectoria en curso.
   */
  setJointCommands(names: string[], position: number[], velocity: number[] = [], stamp?: number) {
    if (this.atrasado(stamp)) return;
    this.follower.stop();
    const s = this.sim;
    if (this.hardware) {
      // por el bus imperfecto: llegará (o no) más tarde, y pasará por los actuadores en cada paso
      this.hardware.enviar(s.time, names, position);
      this.mandoRos();
      return;
    }
    names.forEach((j, i) => {
      // alias (p. ej. la articulación de la pinza Robotiq con el nombre de su driver): consigna escalada
      const a = this.construida.alias?.[j];
      if (a && i < position.length && Number.isFinite(position[i])) return s.setCtrl(a.actuador, position[i] * a.escala);
      const n = this.actuador(j);
      if (!n) return;
      if (i < position.length && Number.isFinite(position[i])) s.setCtrl(n, position[i]);
      else if (i < velocity.length && Number.isFinite(velocity[i])) s.setCtrl(n, s.ctrl[s.actuators.get(n)!] + velocity[i] * (this.lock?.periodo ?? s.dt));
    });
    this.mandoRos();
  }

  /** Válvulas del caza desde ROS (/caza/valvulas o /<prefijo>/caza/valvulas): una máscara de bits, con watchdog. */
  setRosValves(mask: number, prefijo = '') {
    this.labDe(prefijo)?.ordenar(mask, true);
    this.mandoRos();
  }

  /** Mando desde ROS (/cmd_vel): caduca si deja de llegar. */
  setRosCommand(c: Command) {
    this.cmd = c;
    this.cmdFromRos = true;
    this.lastCmd = this.sim.time;
    this.mandoRos();
  }

  /** Programa un fallo (texto, ver fallos.ts). Devuelve el error si no se entiende. */
  inyectarFallo(texto: string): string | null {
    try {
      this.fallos.programar(texto, this.sim.time);
      return null;
    } catch (e) {
      return (e as Error).message;
    }
  }

  /** Dipolo de los magnetopares del caza (escena orbita_real) [A·m², cuerpo]. */
  setMagnetopar(m: ArrayLike<number>) {
    if (this.lab?.espacio) this.lab.espacio.magnetopar = [m[0], m[1], m[2]];
    if (this.cubesat) this.cubesat.magnetopar = [m[0], m[1], m[2]];
    this.mandoRos();
  }

  /** Impulso (Δv en el marco del caza) desde ROS (/caza/impulso): para maniobras finas como una órbita de inspección. */
  setImpulso(dv: ArrayLike<number>, prefijo = '') {
    this.labDe(prefijo)?.impulso(dv);
    this.mandoRos();
  }

  /** Consigna de posición del Crazyflie desde ROS (/crazyflie/objetivo): posición y guiñada. */
  setObjetivoDron(p: ArrayLike<number>, q: ArrayLike<number>) {
    if (this.dron) this.dron.objetivo = { p: [p[0], p[1], p[2]], yaw: Math.atan2(2 * (q[3] * q[2] + q[0] * q[1]), 1 - 2 * (q[1] * q[1] + q[2] * q[2])) };
    this.mandoRos();
  }

  /** Velocidad del efector del servicio en órbita desde ROS (/servicio/velocidad_efector), en la base. */
  setVelocidadEfector(v: ArrayLike<number>, w: ArrayLike<number>) {
    if (this.servicio) this.servicio.velocidad = { v: [v[0], v[1], v[2]], w: [w[0], w[1], w[2]] };
    this.mandoRos();
  }
  /** Cerrar el pestillo del efector (/servicio/capturar): devuelve por qué no, o null si ha capturado. */
  capturarServicio(): string | null {
    this.mandoRos();
    return this.servicio ? this.servicio.capturar() : 'no hay servicio en órbita en la escena';
  }

  /** Cuerpos de cada zona vigilada del escenario que tienen su centro dentro (ver EscenarioV2.zonas). */
  enZona(nombre: string): number {
    const z = this.construida.zonas?.find((x) => x.nombre === nombre);
    if (!z) return 0;
    let n = 0;
    for (const [b] of this.sim.bodies)
      if (b.startsWith(z.prefijo)) {
        const p = this.sim.bodyPose(b).p;
        if ([0, 1, 2].every((i) => p[i] >= z.min[i] && p[i] <= z.max[i])) n++;
      }
    return n;
  }
  private siguienteZonas = 0;

  private siguienteServicio = 0;
  /** Servicio en órbita: cámara (10 Hz), efector, momento del conjunto y estado del pestillo (10 Hz). */
  private publicarServicio() {
    const l = this.servicio!;
    const s = this.sim;
    const cam = l.camara(); // la cámara se mide aquí, una vez por paso; el guiado usa la última
    const q = (R: number[]) => matAQuatXyzw(R);
    if (cam) this.publish('/servicio/agarradera', TYPES.PoseStamped, encodePoseStamped({ stamp: toTime(s.time), frame: 'servicio', p: cam.p, q: q(cam.R) }), s.time);
    if (s.time + 1e-9 < this.siguienteServicio) return;
    this.siguienteServicio = s.time + 0.1;
    const st = toTime(s.time);
    const e = l.efector;
    this.publish('/servicio/efector', TYPES.PoseStamped, encodePoseStamped({ stamp: st, frame: 'servicio', p: e.p, q: q(e.R) }), s.time);
    this.publish('/servicio/momento', TYPES.Vector3Stamped, encodeVector3Stamped({ stamp: st, frame: 'inercial', v: l.momento().L }), s.time);
    this.publish('/servicio/capturado', TYPES.Bool, encodeBool(l.capturado), s.time);
  }

  /** Par de las ruedas de reacción del CubeSat desde ROS (/cubesat/ruedas) [N·m]. */
  setRuedasCubesat(t: ArrayLike<number>) {
    if (this.cubesat) this.cubesat.ruedas = [t[0], t[1], t[2]];
    this.mandoRos();
  }

  /** Rueda de reacción del caza desde ROS (/caza/rueda). */
  setRosWheel(v: number, prefijo = '') {
    const l = this.labDe(prefijo);
    if (l) l.rueda = v;
    this.mandoRos();
  }

  /** Escucha de todo lo que se publica (tests y comprobador de la autodescripción); sin ROS. */
  escucha: ((topic: string, type: string, payload: Uint8Array) => void) | null = null;

  /**
   * Autodescripción ROS (hito 17): el contrato de lo que esta escena publica, generado de las fichas de sus sensores
   * (topics, tipos, frame_id, QoS y frecuencia del driver real) y de sus modelos (/joint_states, /odom y /tf de los
   * móviles, zonas). Es lo que comprueba ejemplos/contrato/comprobar.py contra el grafo vivo, y lo que necesita un
   * launch para conectarse sin configurar nada a mano.
   */
  autodescripcion(): Contrato {
    const topics: Contrato['topics'] = [{ nombre: '/clock', tipo: 'rosgraph_msgs/msg/Clock', qos: 'reliable', hz: 50 }];
    if (this.jointNames.length) topics.push({ nombre: '/joint_states', tipo: 'sensor_msgs/msg/JointState', qos: 'reliable', hz: Math.round(1 / this.jointStatePeriod) });
    if (this.vehicle?.odometry) {
      topics.push({ nombre: '/odom', tipo: 'nav_msgs/msg/Odometry', frame_id: 'odom', qos: 'reliable' });
      topics.push({ nombre: '/tf', tipo: 'tf2_msgs/msg/TFMessage', qos: 'reliable' });
    }
    for (const z of this.construida.zonas ?? []) topics.push({ nombre: `/darsena/zona/${z.nombre}`, tipo: 'std_msgs/msg/UInt16', qos: 'reliable', hz: 2 });
    // sensores propios de las escenas predefinidas
    if (this.imu) topics.push({ nombre: this.lab ? '/caza/imu' : '/imu', tipo: 'sensor_msgs/msg/Imu', frame_id: 'imu_link', qos: 'sensor_data' });
    for (const x of this.imusExtra) topics.push({ nombre: x.topic, tipo: 'sensor_msgs/msg/Imu', frame_id: 'imu_link', qos: 'sensor_data' });
    if (this.lidar) topics.push({ nombre: '/scan', tipo: 'sensor_msgs/msg/LaserScan', frame_id: 'laser', qos: 'sensor_data' });
    if (this.gps) topics.push({ nombre: '/gps/fix', tipo: 'sensor_msgs/msg/NavSatFix', frame_id: 'imu_link', qos: 'sensor_data' });
    if (this.ft) topics.push({ nombre: '/ft_muneca', tipo: 'geometry_msgs/msg/WrenchStamped', frame_id: 'mano', qos: 'sensor_data' });
    if (this.lidar3d) {
      const t = topicDe(VLP16_FICHA, 'nube')!;
      topics.push({ nombre: t.nombre, tipo: t.tipo, frame_id: t.frame_id, qos: t.qos, hz: t.hz });
    }
    // laboratorios RPO (la API de docs/api-rpo.md): cámara cenital, ToF, acople y telemetría de actuadores; en la
    // órbita de verdad, también los sensores de espacio
    for (const l of this.labs) {
      const marco = l.modo === 'mesa' ? 'mesa' : 'lvlh';
      for (const cuerpo of ['caza', 'objetivo']) topics.push({ nombre: `${l.ns}/${cuerpo}/pose_cenital`, tipo: 'geometry_msgs/msg/PoseStamped', frame_id: marco, hz: 30 });
      topics.push({ nombre: `${l.ns}/caza/tof`, tipo: 'sensor_msgs/msg/Range', frame_id: 'tof', hz: 50 });
      topics.push({ nombre: `${l.ns}/caza/actuadores`, tipo: 'geometry_msgs/msg/Vector3Stamped', frame_id: 'caza' });
      topics.push({ nombre: `${l.ns}/acople`, tipo: 'std_msgs/msg/Bool', obligatorio: false, motivo: 'solo al acoplar o soltarse' });
      if (l.espacio)
        for (const [n, tipo, frame_id] of [
          ['star_tracker', 'geometry_msgs/msg/QuaternionStamped', 'eci'],
          ['sol', 'geometry_msgs/msg/Vector3Stamped', 'caza'],
          ['magnetometro', 'sensor_msgs/msg/MagneticField', 'caza'],
          ['gnss', 'nav_msgs/msg/Odometry', 'eci'],
          ['propelente', 'std_msgs/msg/Float32', undefined],
        ] as [string, string, string | undefined][])
          topics.push({ nombre: `${l.ns}/caza/${n}`, tipo, frame_id, obligatorio: false, motivo: 'sensor de espacio: según la órbita (eclipse, visibilidad) y su tasa' });
    }
    for (const t of this.montados?.publicados ?? []) topics.push({ nombre: t.nombre, tipo: t.tipo, frame_id: t.frame_id, encoding: t.encoding, qos: t.qos, hz: t.hz });
    topics.push({ nombre: '/darsena/avisos', tipo: 'std_msgs/msg/String', qos: 'reliable', obligatorio: false, motivo: 'solo si el vigilante ve algo' });
    const marcos = this.vehicle?.odometry ? ['odom', 'base_link', ...this.staticFrames.map((f) => f.child)] : undefined;
    return {
      driver: `Dársena: ${this.scene}`,
      fuente: ['generado de las fichas de modelos/ y sensores/ (SimRunner.autodescripcion)'],
      topics,
      marcos,
      servicios: [
        { nombre: '/darsena/pausa', tipo: 'std_srvs/srv/SetBool' },
        { nombre: '/darsena/paso', tipo: 'std_srvs/srv/Trigger' },
      ],
    };
  }

  /**
   * Lo que se ha publicado, por topic (para el panel de la página): tipo, mensajes y bytes, e instantes del último
   * segundo simulado (su frecuencia).
   */
  readonly monitor = new Map<string, { tipo: string; n: number; bytes: number; t: number[] }>();

  /** Frecuencia [Hz, tiempo simulado] y tamaño medio de cada topic publicado. */
  resumenTopics(): { nombre: string; tipo: string; hz: number; bytes: number; n: number }[] {
    const ahora = this.sim.time;
    return [...this.monitor].map(([nombre, m]) => {
      while (m.t.length && m.t[0] < ahora - 1) m.t.shift();
      return { nombre, tipo: m.tipo, hz: m.t.length, bytes: m.n ? Math.round(m.bytes / m.n) : 0, n: m.n };
    });
  }

  /**
   * Lo que la simulación escucha de ROS en esta escena: el topic, su tipo y qué mueve (solo lo que aplica: /cmd_vel
   * si hay un vehículo, /joint_commands si hay articulaciones con actuador…).
   */
  entradas(): { nombre: string; tipo: string; para: string }[] {
    const out: { nombre: string; tipo: string; para: string }[] = [];
    const v = this.vehicle;
    if (v) out.push({ nombre: '/cmd_vel', tipo: 'geometry_msgs/msg/Twist', para: this.dron ? 'velocidad del dron' : 'mueve el robot: linear.x (avance), angular.z (giro)' + (this.construida.diferencial ? '' : '; linear.y/z en los que pueden') });
    if (this.jointNames.length) {
      out.push({ nombre: '/joint_commands', tipo: 'sensor_msgs/msg/JointState', para: `consigna de posición de las articulaciones (${this.jointNames.length}: ${this.jointNames.slice(0, 3).join(', ')}${this.jointNames.length > 3 ? '…' : ''}), como topic_based_ros2_control` });
      out.push({ nombre: '/darsena/trayectoria', tipo: 'trajectory_msgs/msg/JointTrajectory', para: 'trayectoria articular (se interpola en tiempo simulado)' });
    }
    for (const l of this.labs) {
      out.push({ nombre: `${l.ns}/caza/valvulas`, tipo: 'std_msgs/msg/UInt16', para: 'válvulas del caza (máscara de 8 bits)' });
      out.push({ nombre: `${l.ns}/caza/rueda`, tipo: 'std_msgs/msg/Float32', para: 'par de la rueda de reacción [N·m]' });
      out.push({ nombre: `${l.ns}/caza/impulso`, tipo: 'geometry_msgs/msg/Vector3', para: 'impulso Δv en el marco del caza [m/s]' });
      if (l.espacio) out.push({ nombre: `${l.ns}/caza/magnetopar`, tipo: 'geometry_msgs/msg/Vector3', para: 'dipolo de los magnetopares [A·m²]' });
    }
    if (this.dron) out.push({ nombre: '/crazyflie/objetivo', tipo: 'geometry_msgs/msg/PoseStamped', para: 'consigna de posición y guiñada del Crazyflie' });
    if (this.cubesat) {
      out.push({ nombre: '/cubesat/magnetopar', tipo: 'geometry_msgs/msg/Vector3', para: 'dipolo de los magnetopares [A·m²]' });
      out.push({ nombre: '/cubesat/ruedas', tipo: 'geometry_msgs/msg/Vector3', para: 'par de las ruedas de reacción [N·m]' });
    }
    if (this.servicio) {
      out.push({ nombre: '/servicio/velocidad_efector', tipo: 'geometry_msgs/msg/Twist', para: 'velocidad del efector del brazo, en la base' });
      out.push({ nombre: '/servicio/capturar', tipo: 'std_msgs/msg/Bool', para: 'cierra el pestillo del efector' });
    }
    if (this.labs.length) out.push({ nombre: '/darsena/fallo', tipo: 'std_msgs/msg/String', para: 'inyecta un fallo («en 30 valvula 2 abierta»)' });
    return out;
  }

  /** Los fallos que se pueden inyectar en esta escena (solo los laboratorios RPO tienen válvulas, rueda y sensores de espacio). */
  fallosAplicables(): { valvulas: number; rueda: boolean; sensores: string[] } | null {
    const l = this.lab;
    if (!l) return null;
    return { valvulas: 8, rueda: true, sensores: ['imu', 'camara', 'tof', ...(l.espacio ? ['star_tracker', 'sol', 'magnetometro', 'gnss'] : [])] };
  }

  private publish(topic: string, type: string, payload: Uint8Array, t: number) {
    this.escucha?.(topic, type, payload);
    let m = this.monitor.get(topic);
    if (!m) this.monitor.set(topic, (m = { tipo: type, n: 0, bytes: 0, t: [] }));
    m.n++;
    m.bytes += payload.length;
    m.t.push(t);
    if (m.t.length > 2000) m.t.splice(0, 1000);
    if (this.ros) void this.ros.publish(topic, type, payload, ns(t));
    if (this.lock && this.sim.time + 1e-12 >= this.lock.siguiente) this.frontera.push({ topic, type, payload, t });
  }

  /** Avanza n pasos de física, con sensores y publicación. */
  step(n: number) {
    const s = this.sim;
    for (let k = 0; k < n; k++) {
      if (this.cmdFromRos && s.time - this.lastCmd > CMD_TIMEOUT) this.cmd = STOP;
      this.vehicle?.apply(s, this.cmd);
      for (const f of this.fallos.actualizar(s.time)) if (f.tipo === 'sesgo_imu') this.imu?.saltoSesgo(f.eje, f.valor);
      for (const l of this.labs) {
        l.aplicar();
        // telemetría de actuadores: lo que el caza aplica y en qué instante (el espejo la usa en vez de las órdenes)
        const a = l.actuadoresNuevos(s.time);
        if (a) this.publish(`${l.ns}/caza/actuadores`, TYPES.Vector3Stamped, encodeVector3Stamped({ stamp: toTime(s.time), frame: 'caza', v: [a[0], a[1], 0] }), s.time);
      }
      if (this.hardware)
        for (const [j, q] of this.hardware.paso(s.time, s.dt, (n) => (s.joints.has(this.construida.alias?.[n]?.articulacion ?? n) ? s.joint(this.construida.alias?.[n]?.articulacion ?? n).q : 0))) {
          const a = this.construida.alias?.[j];
          if (a) s.setCtrl(a.actuador, q * a.escala);
          else {
            const n = this.actuador(j);
            if (n) s.setCtrl(n, q);
          }
        }
      const targets = this.follower.sample(s.time);
      if (targets)
        for (const [j, q] of targets) {
          const a = this.construida.alias?.[j];
          if (a) {
            s.setCtrl(a.actuador, q * a.escala);
            continue;
          }
          const n = this.actuador(j);
          if (n) s.setCtrl(n, q);
        }
      this.cubesat?.aplicar();
      this.servicio?.aplicar();
      this.tarea?.paso(this);
      for (const d of this.drones) d.aplicar();
      s.step();
      for (const d of this.drones) d.estimador?.paso();
      if (this.drones.length && s.time + 1e-9 >= this.siguienteDron) {
        // pose y odometría a 100 Hz, como las del Crazyflie con crazyswarm2 (marco «world»); con varios, cada uno
        // en su espacio de nombres (prefijo «b_» → /b/crazyflie/…)
        this.siguienteDron = s.time + 0.01;
        const st = toTime(s.time);
        for (const d of this.drones) {
          const ns = d.prefijo ? `/${d.prefijo.replace(/_+$/, '')}` : '';
          const [w, x, y, z] = d.cuaternion;
          this.publish(`${ns}/crazyflie/pose`, TYPES.PoseStamped, encodePoseStamped({ stamp: st, frame: 'world', p: d.posicion, q: [x, y, z, w] }), s.time);
          this.publish(`${ns}/crazyflie/odom`, TYPES.Odometry, encodeOdometry({ stamp: st, frame: 'world', child: `${d.prefijo}cf2`, p: d.posicion, q: [x, y, z, w], v: d.velocidad, w: d.omega, poseVar: 1e-4, twistVar: 1e-3 }), s.time);
        }
      }
      if (this.servicio) this.publicarServicio();
      if (this.cubesat)
        for (const m of this.cubesat.medir()) {
          this.ultimasCubesat.set(m.tipo, m);
          const st = toTime(m.stamp);
          if (m.tipo === 'imu') this.publish('/cubesat/imu', TYPES.Imu, encodeImu({ stamp: st, frame: 'cubesat', gyro: m.gyro, accel: m.accel, gyroCov: 1e-8, accelCov: 1e-6 }), m.stamp);
          else if (m.tipo === 'mag') this.publish('/cubesat/mag', TYPES.MagneticField, encodeMagneticField({ stamp: st, frame: 'cubesat', b: m.b, varianza: 2.25e-16 }), m.stamp);
          else if (m.tipo === 'sol' && m.s) this.publish('/cubesat/sol', TYPES.Vector3Stamped, encodeVector3Stamped({ stamp: st, frame: 'cubesat', v: m.s }), m.stamp);
          else if (m.tipo === 'sol_grueso' && m.s) this.publish('/cubesat/sol_grueso', TYPES.Vector3Stamped, encodeVector3Stamped({ stamp: st, frame: 'cubesat', v: m.s }), m.stamp);
        }
      // referencias a bordo (efemérides del Sol e IGRF en la posición del GPS), en ECI, a 1 Hz
      if (this.cubesat && Math.round(s.time / s.dt) % Math.max(1, Math.round(1 / s.dt)) === 0) {
        const ref = this.cubesat.referencias;
        const st = toTime(s.time);
        this.publish('/cubesat/ref_sol', TYPES.Vector3Stamped, encodeVector3Stamped({ stamp: st, frame: 'eci', v: ref.sol }), s.time);
        this.publish('/cubesat/ref_campo', TYPES.Vector3Stamped, encodeVector3Stamped({ stamp: st, frame: 'eci', v: ref.campo }), s.time);
      }
      this.montados?.poll(s, (topic, dds, payload, t) => this.publish(topic, dds, payload, t));
      for (const a of this.vigilante.revisar()) {
        console.warn(`aviso (t = ${a.t.toFixed(2)} s): ${a.mensaje}`);
        this.publish('/darsena/avisos', TYPES.String, encodeString(`[${a.tipo}] t = ${a.t.toFixed(2)} s: ${a.mensaje}`), s.time);
      }
      const im = this.imu?.poll(s);
      if (im) {
        this.ultimaImu = { stamp: im.stamp, ...im.value };
        this.ultimasImu.set(this.lab ? '/caza/imu' : '/imu', this.ultimaImu);
      }
      if (im) this.row(im.stamp, 'imu', [...im.value.gyro, ...im.value.accel], [...s.sensor('giro'), ...s.sensor('acel')]);
      for (const x of this.imusExtra) {
        const m = x.imu.poll(s);
        if (m) this.ultimasImu.set(x.topic, { stamp: m.stamp, ...m.value });
        if (m && !this.fallos.perdido('imu')) this.publish(x.topic, TYPES.Imu, encodeImu({ stamp: toTime(m.stamp), frame: 'imu_link', gyro: m.value.gyro, accel: m.value.accel, gyroCov: 1e-6, accelCov: 1e-4 }), m.stamp);
      }
      if (im && !this.fallos.perdido('imu')) this.publish(this.lab ? '/caza/imu' : '/imu', TYPES.Imu, encodeImu({ stamp: toTime(im.stamp), frame: 'imu_link', gyro: im.value.gyro, accel: im.value.accel, gyroCov: 1e-6, accelCov: 1e-4 }), im.stamp);
      const w = this.ft?.poll(s);
      if (w) {
        this.row(w.stamp, 'fuerza_par', [...w.value.force, ...w.value.torque], [...s.sensor('fuerza_muneca'), ...s.sensor('par_muneca')]);
        this.publish('/ft_muneca', TYPES.WrenchStamped, encodeWrenchStamped({ stamp: toTime(w.stamp), frame: 'mano', force: w.value.force, torque: w.value.torque }), w.stamp);
      }
      for (const t of this.tacto) {
        const m = t.poll(s);
        if (!m) continue;
        const lado = t === this.tacto[0] ? 'izq' : 'der';
        this.row(m.stamp, `tacto_${lado}`, [m.value], s.sensor(`tacto_${lado}`));
        this.publish(`/pinza/tacto_${lado}`, TYPES.Float32, encodeFloat32(m.value), m.stamp);
      }
      const sc = this.lidar?.poll(s);
      if (sc) {
        this.lastScan = sc.value.ranges;
        this.publish('/scan', TYPES.LaserScan, encodeLaserScan({ stamp: toTime(sc.stamp), frame: 'laser', angleMin: sc.value.angleMin, angleInc: sc.value.angleInc, ranges: sc.value.ranges, rangeMin: 0.08, rangeMax: 12, scanTime: 0.1, intensidades: sc.value.intensidades }), sc.stamp);
      }
      const nube = this.lidar3d?.poll(s);
      if (nube) {
        this.ultimaNube = { stamp: nube.stamp, xyz: nube.value.xyz };
        const t = topicDe(VLP16_FICHA, 'nube')!;
        this.publish(t.nombre, TYPES.PointCloud2, encodePointCloud2({ stamp: toTime(nube.stamp), frame: t.frame_id!, xyz: nube.value.xyz, canal: nube.value.canal, intensidad: nube.value.intensidad }), nube.stamp);
      }
      const gp = this.gps?.poll(s);
      if (gp) {
        this.row(gp.stamp, 'gps', gp.value, s.sensor('gps'));
        // ENU local → latitud/longitud/altitud alrededor del origen (aproximación plana, válida para unos km)
        const R = 6378137;
        const lat = GEO_ORIGIN.lat + (gp.value[1] / R) * (180 / Math.PI);
        const lon = GEO_ORIGIN.lon + (gp.value[0] / (R * Math.cos((GEO_ORIGIN.lat * Math.PI) / 180))) * (180 / Math.PI);
        this.publish('/gps/fix', TYPES.NavSatFix, encodeNavSatFix({ stamp: toTime(gp.stamp), frame: 'imu_link', lat, lon, alt: GEO_ORIGIN.alt + gp.value[2], varH: 0.25 + 1, varV: 1 + 1 }), gp.stamp);
      }
      const od = this.vehicle?.odometry(s);
      if (od) {
        if (this.registro && s.bodies.has('robot')) {
          const b = s.bodyPose('robot');
          const yaw = (q: ArrayLike<number>, w: number) => Math.atan2(2 * (w * q[2]), 1 - 2 * q[2] * q[2]);
          this.row(s.time, 'odom', [od.x, od.y, yaw(od.q, od.q[3])], [b.p[0], b.p[1], Math.atan2(2 * (b.q[0] * b.q[3] + b.q[1] * b.q[2]), 1 - 2 * (b.q[2] ** 2 + b.q[3] ** 2))]);
        }
        const st = toTime(s.time);
        this.publish('/odom', TYPES.Odometry, encodeOdometry({ stamp: st, frame: 'odom', child: 'base_link', p: [od.x, od.y, od.z], q: od.q, v: od.v, w: od.w, poseVar: 0.01, twistVar: 0.001 }), s.time);
        // odom → base_link y los marcos fijos de los sensores, en el mismo mensaje
        const tfs: Tf[] = [{ stamp: st, parent: 'odom', child: 'base_link', p: [od.x, od.y, od.z], q: od.q }, ...this.staticFrames.map((f) => ({ stamp: st, parent: 'base_link', child: f.child, p: f.p, q: f.q }))];
        this.publish('/tf', TYPES.TFMessage, encodeTf(tfs), s.time);
      }
      for (const lab of this.labs)
        for (const o of lab.medir()) {
          this.ultimas.set(o.topic, o);
          const st = toTime(o.stamp);
          if (o.tipo === 'pose') {
            const cuerpo = o.cuerpo ?? o.topic.split('/')[1];
            const v = s.bodyPose(cuerpo);
            this.row(o.stamp, `pose_${cuerpo}`, [o.p![0], o.p![1], 2 * Math.atan2(o.q![2], o.q![3])], [v.p[0], v.p[1], 2 * Math.atan2(v.q[3], v.q[0])]);
          }
          if (o.tipo === 'pose') this.publish(o.topic, TYPES.PoseStamped, encodePoseStamped({ stamp: st, frame: lab.modo === 'mesa' ? 'mesa' : 'lvlh', p: o.p!, q: o.q! }), o.stamp);
          else if (o.tipo === 'tof') this.publish(o.topic, TYPES.Range, encodeRange({ stamp: st, frame: 'tof', fov: 0.44, min: 0.02, max: 1.2, range: o.range! }), o.stamp);
          else if (o.tipo === 'acople') this.publish(o.topic, TYPES.Bool, encodeBool(!!o.acoplado), o.stamp);
          // sensores espaciales (escena orbita_real); el cuaternión de ROS va como x, y, z, w
          else if (o.tipo === 'cuaternion') this.publish(o.topic, TYPES.QuaternionStamped, encodeQuaternionStamped({ stamp: st, frame: 'eci', q: [o.q[1], o.q[2], o.q[3], o.q[0]] }), o.stamp);
          else if (o.tipo === 'vector') this.publish(o.topic, TYPES.Vector3Stamped, encodeVector3Stamped({ stamp: st, frame: 'caza', v: o.v }), o.stamp);
          else if (o.tipo === 'magnetico') this.publish(o.topic, TYPES.MagneticField, encodeMagneticField({ stamp: st, frame: 'caza', b: o.v, varianza: 1e-14 }), o.stamp);
          else if (o.tipo === 'gnss') this.publish(o.topic, TYPES.Odometry, encodeOdometry({ stamp: st, frame: 'eci', child: 'caza', p: o.r, q: [0, 0, 0, 1], v: o.vel, w: [0, 0, 0], poseVar: 25, twistVar: 0.0025 }), o.stamp);
          else if (o.tipo === 'escalar') this.publish(o.topic, TYPES.Float32, encodeFloat32(o.valor), o.stamp);
        }
      if (this.construida.zonas?.length && s.time + 1e-9 >= this.siguienteZonas) {
        this.siguienteZonas = s.time + 0.5;
        for (const z of this.construida.zonas) this.publish(`/darsena/zona/${z.nombre}`, TYPES.UInt16, encodeUInt16(this.enZona(z.nombre)), s.time);
      }
      if (this.jointNames.length && s.time + 1e-12 >= this.nextJointState) {
        this.nextJointState += this.jointStatePeriod;
        const js = this.jointNames.map((n) => s.joint(this.construida.alias?.[n]?.articulacion ?? n));
        this.publish('/joint_states', TYPES.JointState, encodeJointState({ stamp: toTime(s.time), names: this.jointNames, position: js.map((j) => j.q), velocity: js.map((j) => j.v), effort: [] }), s.time);
      }
      // /clock a 50 Hz sea cual sea el paso (antes, cada 10 pasos: 5 Hz en órbita, con pasos de 20 ms, y los
      // temporizadores de ROS con tiempo simulado no podían ir más rápido que eso)
      if (Math.round(s.time / s.dt) % Math.max(1, Math.round(0.02 / s.dt)) === 0) this.publish('/clock', TYPES.Clock, encodeClock(toTime(s.time)), s.time);
    }
  }

  dispose() {
    this.sim.dispose();
  }
}

/** Matriz de rotación (por filas) → cuaternión (x, y, z, w) de ROS. */
function matAQuatXyzw(R: ArrayLike<number>): [number, number, number, number] {
  const t = R[0] + R[4] + R[8];
  let w, x, y, z;
  if (t > 0) {
    const s = Math.sqrt(t + 1) * 2;
    [w, x, y, z] = [s / 4, (R[7] - R[5]) / s, (R[2] - R[6]) / s, (R[3] - R[1]) / s];
  } else if (R[0] > R[4] && R[0] > R[8]) {
    const s = Math.sqrt(1 + R[0] - R[4] - R[8]) * 2;
    [w, x, y, z] = [(R[7] - R[5]) / s, s / 4, (R[1] + R[3]) / s, (R[2] + R[6]) / s];
  } else if (R[4] > R[8]) {
    const s = Math.sqrt(1 + R[4] - R[0] - R[8]) * 2;
    [w, x, y, z] = [(R[2] - R[6]) / s, (R[1] + R[3]) / s, s / 4, (R[5] + R[7]) / s];
  } else {
    const s = Math.sqrt(1 + R[8] - R[0] - R[4]) * 2;
    [w, x, y, z] = [(R[3] - R[1]) / s, (R[2] + R[6]) / s, (R[5] + R[7]) / s, s / 4];
  }
  return [x, y, z, w];
}
