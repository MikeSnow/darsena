// Recarga en caliente (hito 14): cambiar el escenario sin tirar ROS. La simulación nueva hereda el reloj (sus
// sellos siguen donde iban, ver src/ros/desfase.ts), el estado de las articulaciones que se llamen igual (el robot
// sigue donde estaba, con su velocidad) y la odometría integrada del vehículo. Los nodos ROS (Nav2, MoveIt…) no
// ven ni un salto de tiempo ni un salto de pose.
import type { SimRunner } from '../core/runner';

/** Tamaño en qpos y qvel de cada tipo de articulación de MuJoCo (libre, rótula, deslizante, bisagra). */
const TAM: Record<number, [number, number]> = { 0: [7, 6], 1: [4, 3], 2: [1, 1], 3: [1, 1] };

export interface Traspaso {
  articulaciones: string[];
  odometria: boolean;
  relojBase: number;
}

export function traspasar(antes: SimRunner, nuevo: SimRunner, conservarEstado = true): Traspaso {
  nuevo.relojBase = antes.relojBase + antes.sim.time;
  const articulaciones: string[] = [];
  if (conservarEstado) {
    const a = antes.sim;
    const n = nuevo.sim;
    for (const [nombre, j] of n.joints) {
      const k = a.joints.get(nombre);
      if (!k || k.type !== j.type) continue;
      const [nq, nv] = TAM[j.type];
      n.qpos.set(a.qpos.subarray(k.qpos, k.qpos + nq), j.qpos);
      n.qvel.set(a.qvel.subarray(k.dof, k.dof + nv), j.dof);
      articulaciones.push(nombre);
    }
    // consignas de los actuadores que se llaman igual (un brazo sigue sujetando su postura)
    for (const nombre of n.actuators.keys()) if (a.actuators.has(nombre)) n.setCtrl(nombre, a.ctrl[a.actuators.get(nombre)!]);
    n.forward();
  }
  const e = conservarEstado ? antes.vehicle?.estadoOdometria?.() : undefined;
  const odometria = !!(e && nuevo.vehicle?.fijarOdometria && nuevo.vehicle.kind === antes.vehicle?.kind);
  if (odometria) nuevo.vehicle!.fijarOdometria!(e!);
  nuevo.cmd = antes.cmd;
  return { articulaciones, odometria, relojBase: nuevo.relojBase };
}
