"""Mueve el UR5e por tres posturas con MoveIt 2 (hito 16): el mismo script con Dársena y con el robot o el URSim.

  python3 ejemplos/ur5e/mover.py            # entorno:=sim (tiempo simulado)
  python3 ejemplos/ur5e/mover.py --real     # entorno:=real (reloj del sistema)
Sale con 0 si MoveIt planifica y ejecuta las tres (OMPL y PTP de Pilz) y el brazo llega a cada una (±0,01 rad).

  python3 ejemplos/ur5e/mover.py --real --solo-planificar
Con el robot apagado o con frenos (el URSim sin encender): mide /joint_states del driver y planifica las cuatro
posturas sin ejecutarlas. Sale con 0 si llegan los estados de las 6 articulaciones y MoveIt planifica todas.
"""
import argparse
import sys
import time

import rclpy
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint, MotionPlanRequest
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState

ARTICULACIONES = ['shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint', 'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint']
POSTURAS = [
    [0.0, -1.5708, 1.5708, -1.5708, -1.5708, 0.0],
    [0.6, -1.2, 1.3, -1.7, -1.5708, 0.3],
    [-0.5, -1.8, 1.9, -1.6, -1.5708, -0.4],
    [0.0, -1.5708, 1.5708, -1.5708, -1.5708, 0.0],
]


class Mover(Node):
    def __init__(self, real):
        super().__init__('ur5e_mover', parameter_overrides=[Parameter('use_sim_time', value=not real)])
        self.accion = ActionClient(self, MoveGroup, '/move_action')
        self.q = {}
        self.n_estados = 0
        self.create_subscription(JointState, '/joint_states', self.estado, 10)

    def estado(self, m):
        self.q.update(zip(m.name, m.position))
        self.n_estados += 1

    def ir(self, q, planner, solo_planificar=False):
        req = MotionPlanRequest()
        req.group_name = 'ur_manipulator'
        req.pipeline_id, req.planner_id = planner
        req.max_velocity_scaling_factor = req.max_acceleration_scaling_factor = 0.3
        c = Constraints()
        c.joint_constraints = [JointConstraint(joint_name=n, position=v, tolerance_above=0.001, tolerance_below=0.001, weight=1.0) for n, v in zip(ARTICULACIONES, q)]
        req.goal_constraints = [c]
        meta = MoveGroup.Goal()
        meta.request = req
        meta.planning_options.plan_only = solo_planificar
        f = self.accion.send_goal_async(meta)
        rclpy.spin_until_future_complete(self, f)
        r = f.result().get_result_async()
        rclpy.spin_until_future_complete(self, r)
        return r.result().result.error_code.val


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--real', action='store_true')
    ap.add_argument('--solo-planificar', action='store_true')
    a = ap.parse_args()
    rclpy.init()
    n = Mover(a.real)
    if not n.accion.wait_for_server(timeout_sec=90):
        print('✗ no aparece /move_action')
        sys.exit(1)
    if a.solo_planificar:
        # estados del driver durante 5 s; luego las cuatro posturas, solo planificadas (el brazo no se mueve)
        n.n_estados = 0
        t0 = time.monotonic()
        while time.monotonic() - t0 < 5.0:
            rclpy.spin_once(n, timeout_sec=0.05)
        hz = n.n_estados / (time.monotonic() - t0)
        q0 = [n.q.get(j) for j in ARTICULACIONES]
        print(f"· /joint_states: {hz:.0f} Hz, articulaciones {'completas' if None not in q0 else 'incompletas'}; postura {[round(x, 3) for x in q0 if x is not None]}", flush=True)
        ok = None not in q0 and hz > 50
        for i, q in enumerate(POSTURAS):
            planner = ('ompl', '') if i % 2 == 0 else ('pilz_industrial_motion_planner', 'PTP')
            codigo = n.ir(q, planner, solo_planificar=True)
            print(f'· postura {i + 1} ({planner[0]}): planificada, código {codigo}', flush=True)
            ok = ok and codigo == 1
        quieto = max(abs(n.q[j] - v) for j, v in zip(ARTICULACIONES, q0)) < 1e-3 if None not in q0 else False
        ok = ok and quieto
        print(f"{'✓' if ok else '✗'} conexión con el robot real: estados a {hz:.0f} Hz y las 4 posturas planificadas; el brazo {'no se ha movido' if quieto else 'se ha movido'}", flush=True)
        rclpy.shutdown()
        sys.exit(0 if ok else 1)
    ok = True
    for i, q in enumerate(POSTURAS):
        planner = ('ompl', '') if i % 2 == 0 else ('pilz_industrial_motion_planner', 'PTP')
        codigo = n.ir(q, planner)
        t = time.monotonic()
        while time.monotonic() - t < 1.0:
            rclpy.spin_once(n, timeout_sec=0.1)
        err = max(abs(n.q.get(j, 99) - v) for j, v in zip(ARTICULACIONES, q))
        print(f'· postura {i + 1} ({planner[0]}): código {codigo}, error {err:.4f} rad', flush=True)
        ok = ok and codigo == 1 and err < 0.01
    print(f"{'✓' if ok else '✗'} MoveIt mueve el UR5e ({'robot o URSim' if a.real else 'Dársena'})", flush=True)
    rclpy.shutdown()
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
