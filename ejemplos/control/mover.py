"""Manda una trayectoria al joint_trajectory_controller de ros2_control y comprueba en Dársena que se cumple.

  python3 ejemplos/control/mover.py
  DARSENA_MODELO=ur5e python3 ejemplos/control/mover.py     # un modelo de la biblioteca (hito 12)
Sale con 0 si las 6 articulaciones acaban a menos de 0,02 rad de su objetivo (medido en /joint_states de Dársena).
"""
import json
import os
import sys
import time

import rclpy
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint

MODELO = os.environ.get('DARSENA_MODELO', '')
if MODELO:
    with open(os.path.join(os.path.dirname(__file__), '..', '..', 'modelos', MODELO, 'modelo.json'), encoding='utf-8') as f:
        ARTICULACIONES = json.load(f)['ros']['articulaciones']
    # UR5e: de «home» a dos posturas de trabajo (mismas que el test de cinemática)
    OBJETIVOS = [[0.5, -1.2, 1.0, -0.8, -1.4, 0.3], [-0.7, -2.0, 1.8, -1.1, 1.0, -0.5]]
else:
    ARTICULACIONES = ['art_1', 'art_2', 'art_3', 'art_4', 'art_5', 'art_6']
    OBJETIVOS = [[0.6, -0.3, 0.9, 0.2, 0.8, -0.4], [-0.5, 0.2, 1.2, -0.3, 0.6, 0.5]]


class Mover(Node):
    def __init__(self):
        super().__init__('darsena_mover', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
        self.accion = ActionClient(self, FollowJointTrajectory, '/brazo_controller/follow_joint_trajectory')
        self.q = {}
        self.create_subscription(JointState, '/joint_states', self.estado, qos_profile_sensor_data)

    def estado(self, m: JointState):
        self.q.update(zip(m.name, m.position))

    def ir(self, objetivo, segundos):
        meta = FollowJointTrajectory.Goal()
        meta.trajectory.joint_names = ARTICULACIONES
        p = JointTrajectoryPoint(positions=objetivo, velocities=[0.0] * 6, time_from_start=Duration(sec=segundos))
        meta.trajectory.points = [p]
        # el servidor de la acción aparece al configurar el controlador, un poco antes de activarlo: reintenta
        for _ in range(40):
            f = self.accion.send_goal_async(meta)
            rclpy.spin_until_future_complete(self, f)
            h = f.result()
            if h.accepted:
                break
            time.sleep(0.25)
        else:
            raise RuntimeError('trayectoria rechazada')
        r = h.get_result_async()
        rclpy.spin_until_future_complete(self, r)
        return r.result().result.error_code


def main():
    rclpy.init()
    n = Mover()
    if not n.accion.wait_for_server(timeout_sec=60):
        print('✗ no aparece /brazo_controller/follow_joint_trajectory')
        sys.exit(1)
    ok = True
    for obj in OBJETIVOS:
        t0 = time.monotonic()
        codigo = n.ir(obj, 3)
        fin = time.monotonic() + 1.0
        while time.monotonic() < fin:
            rclpy.spin_once(n, timeout_sec=0.05)
        err = max(abs(n.q.get(j, 99) - o) for j, o in zip(ARTICULACIONES, obj))
        print(f'objetivo {obj}: código {codigo}, error máximo {err:.2e} rad ({time.monotonic() - t0:.1f} s de pared)')
        ok = ok and codigo == 0 and err < 0.02
    print(f'✓ ros2_control mueve el {MODELO or "brazo"} de Dársena' if ok else '✗ no se alcanzó algún objetivo')
    n.destroy_node()
    rclpy.shutdown()
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
