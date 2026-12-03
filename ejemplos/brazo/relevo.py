"""Relevo de trayectorias entre MoveIt y Dársena.

MoveIt manda las trayectorias a un servidor de acciones `FollowJointTrajectory` (como haría un
joint_trajectory_controller de ros2_control). Este nodo lo implementa para el brazo y para la pinza: reenvía cada
trayectoria a Dársena por el topic /darsena/trayectoria y da la acción por terminada cuando /joint_states llega al
último punto (o por error si no llega a tiempo).
"""
import threading
import time

import rclpy
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory

TOLERANCIA = 0.02  # rad (o m en la pinza)
MARGEN = 2.0  # s de más sobre la duración de la trayectoria


class Relevo(Node):
    def __init__(self):
        super().__init__('darsena_relevo', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.pub = self.create_publisher(JointTrajectory, '/darsena/trayectoria', 10)
        self.estado = {}
        self.lock = threading.Lock()
        grupo = ReentrantCallbackGroup()
        self.create_subscription(JointState, '/joint_states', self.joint_states, 50, callback_group=grupo)
        for nombre in ('brazo_controller', 'pinza_controller'):
            ActionServer(
                self, FollowJointTrajectory, f'/{nombre}/follow_joint_trajectory', self.ejecutar,
                goal_callback=lambda _g: GoalResponse.ACCEPT, cancel_callback=lambda _g: CancelResponse.ACCEPT,
                callback_group=grupo,
            )
        self.get_logger().info('relevo listo: /brazo_controller y /pinza_controller → /darsena/trayectoria')

    def joint_states(self, m: JointState):
        with self.lock:
            self.estado = dict(zip(m.name, m.position))

    def ejecutar(self, goal):
        tr = goal.request.trajectory
        self.pub.publish(tr)
        duracion = tr.points[-1].time_from_start.sec + tr.points[-1].time_from_start.nanosec * 1e-9 if tr.points else 0
        objetivo = dict(zip(tr.joint_names, tr.points[-1].positions)) if tr.points else {}
        res = FollowJointTrajectory.Result()
        t0 = self.get_clock().now()
        while rclpy.ok():
            if goal.is_cancel_requested:
                goal.canceled()
                return res
            with self.lock:
                err = max((abs(self.estado.get(j, 1e9) - q) for j, q in objetivo.items()), default=0)
            transcurrido = (self.get_clock().now() - t0).nanoseconds * 1e-9
            if transcurrido >= duracion and err < TOLERANCIA:
                goal.succeed()
                res.error_code = FollowJointTrajectory.Result.SUCCESSFUL
                return res
            if transcurrido > duracion + MARGEN:
                # la pinza que aprieta un objeto no llega a su consigna: eso es un éxito (lo ha cogido)
                if set(objetivo) == {'dedo_izq'}:
                    goal.succeed()
                    res.error_code = FollowJointTrajectory.Result.SUCCESSFUL
                    return res
                goal.abort()
                res.error_code = FollowJointTrajectory.Result.GOAL_TOLERANCE_VIOLATED
                res.error_string = f'error final {err:.3f} tras {transcurrido:.1f} s'
                return res
            time.sleep(0.02)
        return res


def main():
    rclpy.init()
    nodo = Relevo()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(nodo)
    ex.spin()


if __name__ == '__main__':
    main()
