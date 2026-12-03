// Suscripciones a los mandos que llegan de ROS, comunes al Worker y al modo sin interfaz.
import type { SimRunner } from '../core/runner';
import type { RosBridge } from './bridge';
import { decodePoseStamped, decodeFloat32, decodeJointState, decodeJointTrajectory, decodeString, decodeUInt16, decodeVector3, TYPES } from './msgs';

/**
 * Conecta los mandos de ROS con la simulación. `runner()` devuelve la simulación actual (puede cambiar al
 * cargar otra escena). `alMandoArticular` recibe el sello de cada /joint_commands, para medir el lazo.
 */
export async function conectarMandos(ros: RosBridge, runner: () => SimRunner | null, alMandoArticular?: (stamp: number) => void) {
  await ros.onTwist('/cmd_vel', (t) => runner()?.setRosCommand({ v: [t.linear[0], t.linear[1], t.linear[2]], w: t.angular[2] }));
  await ros.subscribe('/darsena/trayectoria', TYPES.JointTrajectory, (b) => {
    const t = decodeJointTrajectory(b);
    runner()?.followTrajectory(t.names, t.points);
  });
  // ros2_control (topic_based_ros2_control): consignas articulares como sensor_msgs/JointState
  await ros.subscribe('/joint_commands', TYPES.JointState, (b) => {
    const j = decodeJointState(b);
    alMandoArticular?.(j.stamp);
    // tras una recarga en caliente los sellos de ROS van adelantados relojBase (ver desfase.ts)
    const r = runner();
    r?.setJointCommands(j.names, j.position, j.velocity, j.stamp - r.relojBase);
  });
  await ros.subscribe('/caza/valvulas', TYPES.UInt16, (b) => runner()?.setRosValves(decodeUInt16(b)));
  await ros.subscribe('/caza/rueda', TYPES.Float32, (b) => runner()?.setRosWheel(decodeFloat32(b)));
  // varios cazas (orbita_dos): cada uno en su espacio de nombres
  for (const p of ['a', 'b']) {
    await ros.subscribe(`/${p}/caza/valvulas`, TYPES.UInt16, (b) => runner()?.setRosValves(decodeUInt16(b), p));
    await ros.subscribe(`/${p}/caza/rueda`, TYPES.Float32, (b) => runner()?.setRosWheel(decodeFloat32(b), p));
  }
  // escena orbita_real: magnetopares del caza (dipolo en A·m², en el cuerpo)
  // impulso al controlador de propulsión (Δv en el marco del caza, m/s): maniobras de mm/s (inspección)
  await ros.subscribe('/caza/impulso', TYPES.Vector3, (b) => runner()?.setImpulso(decodeVector3(b)));
  await ros.subscribe('/caza/magnetopar', TYPES.Vector3, (b) => runner()?.setMagnetopar(decodeVector3(b)));
  // CubeSat (hito 13): dipolo de los magnetopares [A·m²] y par de las ruedas [N·m], en el cuerpo
  await ros.subscribe('/cubesat/magnetopar', TYPES.Vector3, (b) => runner()?.setMagnetopar(decodeVector3(b)));
  // Crazyflie (hito 13): consigna de posición y guiñada, como el go_to / cmd_position de crazyswarm2
  await ros.subscribe('/crazyflie/objetivo', TYPES.PoseStamped, (b) => {
    const m = decodePoseStamped(b);
    runner()?.setObjetivoDron(m.p, m.q);
  });
  // servicio en órbita (hito 13): velocidad del efector (geometry_msgs/Twist, en la base) y cierre del pestillo
  await ros.onTwist('/servicio/velocidad_efector', (t) => runner()?.setVelocidadEfector(t.linear, t.angular));
  await ros.subscribe('/servicio/capturar', TYPES.Bool, () => {
    const motivo = runner()?.capturarServicio();
    if (motivo) console.warn(`/servicio/capturar: ${motivo}`);
  });
  await ros.subscribe('/cubesat/ruedas', TYPES.Vector3, (b) => runner()?.setRuedasCubesat(decodeVector3(b)));
  // fallos programados (texto, ver src/core/fallos.ts): «en 30 valvula 2 abierta»
  await ros.subscribe('/darsena/fallo', TYPES.String, (b) => {
    const error = runner()?.inyectarFallo(decodeString(b));
    if (error) console.warn(`/darsena/fallo: ${error}`);
  });
}
