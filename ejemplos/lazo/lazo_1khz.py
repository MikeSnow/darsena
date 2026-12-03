"""Lazo cerrado a 1 kHz con Dársena (hito 6), versión en Python: por cada /joint_states, un /joint_commands.

Versión didáctica. rclpy no aguanta bien 1 kHz: su latencia p99 ronda los 10 ms aunque Dársena responda en
microsegundos (medido con Python a los dos lados, sin Dársena). La prueba del hito usa el mismo controlador en
C++ (darsena_lazo/src/lazo.cpp): p99 ≈ 1,4 ms.

Dársena (modo sin interfaz, escena «brazo», --js-hz 1000) publica el estado articular a 1 kHz y mide cuánto
tarda en volver cada mando y cuántos no vuelven. Este nodo hace de controlador: mueve art_1 con una senoide
lenta y deja el resto quietos. Copia el sello de la medida en su mando para que Dársena pueda emparejarlos.

  source /opt/ros/jazzy/setup.bash && export RMW_IMPLEMENTATION=rmw_zenoh_cpp
  python3 ejemplos/lazo/lazo_1khz.py [segundos=65]
"""
import math
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import JointState

ARTICULACIONES = ['art_1', 'art_2', 'art_3', 'art_4', 'art_5', 'art_6']


class Lazo(Node):
    def __init__(self):
        super().__init__('darsena_lazo')
        # profundidad holgada: a 1 kHz no se quiere descartar nada por una ráfaga
        qos = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST)
        self.pub = self.create_publisher(JointState, '/joint_commands', qos)
        self.create_subscription(JointState, '/joint_states', self.estado, qos)
        self.n = 0
        self.t0 = time.monotonic()
        self.create_timer(1.0, self.informe)

    def estado(self, m: JointState):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        cmd = JointState()
        cmd.header.stamp = m.header.stamp  # el mismo sello: así se empareja ida y vuelta
        cmd.name = ARTICULACIONES
        cmd.position = [0.5 * math.sin(0.5 * t), -0.4, 1.0, 0.0, 0.9, 0.0]
        self.pub.publish(cmd)
        self.n += 1

    def informe(self):
        s = time.monotonic() - self.t0
        self.get_logger().info(f'{self.n} mandos en {s:.0f} s ({self.n / max(s, 1e-9):.0f} Hz)')


def main():
    segundos = float(sys.argv[1]) if len(sys.argv) > 1 else 65.0
    rclpy.init()
    nodo = Lazo()
    fin = time.monotonic() + segundos
    while rclpy.ok() and time.monotonic() < fin:
        rclpy.spin_once(nodo, timeout_sec=0.1)
    nodo.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
