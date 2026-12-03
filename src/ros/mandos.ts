// Suscripciones a los mandos que llegan de ROS, comunes al Worker y al modo sin interfaz.
import type { SimRunner } from '../core/runner';
import type { RosBridge } from './bridge';
import { decodeFloat32, decodeJointState, decodeJointTrajectory, decodeUInt16, TYPES } from './msgs';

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
    runner()?.setJointCommands(j.names, j.position, j.velocity, j.stamp);
  });
  await ros.subscribe('/caza/valvulas', TYPES.UInt16, (b) => runner()?.setRosValves(decodeUInt16(b)));
  await ros.subscribe('/caza/rueda', TYPES.Float32, (b) => runner()?.setRosWheel(decodeFloat32(b)));
}
