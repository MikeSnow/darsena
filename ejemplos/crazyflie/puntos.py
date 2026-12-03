"""Crazyflie en ROS 2 (hito 13): recorre puntos de paso mandando consignas de posición al autopiloto de Dársena
(/crazyflie/objetivo, como el go_to de crazyswarm2) y comprobando con /crazyflie/pose que llega a cada uno.

  python3 ejemplos/crazyflie/puntos.py
Los puntos son los del escenario (escenarios/crazyflie-puntos.json). Sale con 0 si pasa por todos (a menos de
10 cm, 0,5 s seguidos) en menos de 60 s.
"""
import json
import math
import os
import sys
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

ESCENARIO = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'escenarios', 'crazyflie-puntos.json')
TOL = 0.1


class Puntos(Node):
    def __init__(self):
        super().__init__('crazyflie_puntos', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
        self.p = None
        self.create_subscription(PoseStamped, '/crazyflie/pose', self.pose, qos_profile_sensor_data)
        self.pub = self.create_publisher(PoseStamped, '/crazyflie/objetivo', 10)

    def pose(self, m):
        self.p = (m.pose.position.x, m.pose.position.y, m.pose.position.z)

    def objetivo(self, p, yaw):
        m = PoseStamped()
        m.header.frame_id = 'world'
        m.header.stamp = self.get_clock().now().to_msg()
        m.pose.position.x, m.pose.position.y, m.pose.position.z = map(float, p)
        m.pose.orientation.z, m.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self.pub.publish(m)


def main():
    puntos = json.load(open(ESCENARIO, encoding='utf-8'))['puntosDePaso']
    rclpy.init()
    n = Puntos()
    t0 = time.monotonic()
    while n.p is None and time.monotonic() - t0 < 30:
        rclpy.spin_once(n, timeout_sec=0.1)
    ok = n.p is not None
    for i, pt in enumerate(puntos):
        dentro = None
        t1 = time.monotonic()
        while ok:
            n.objetivo(pt['p'], pt.get('yaw', 0.0))  # se repite a 10 Hz, como un go_to que se refresca
            rclpy.spin_once(n, timeout_sec=0.1)
            d = math.dist(n.p, pt['p'])
            if d < TOL:
                dentro = dentro or time.monotonic()
                if time.monotonic() - dentro >= 0.5:
                    print(f'· punto {i + 1}/{len(puntos)} {pt["p"]}: a {d * 100:.1f} cm en {time.monotonic() - t1:.1f} s', flush=True)
                    break
            else:
                dentro = None
            if time.monotonic() - t0 > 60:
                print(f'✗ punto {i + 1}: a {d * 100:.1f} cm después de 60 s', flush=True)
                ok = False
    print(f"{'✓' if ok else '✗'} Crazyflie: {len(puntos)} puntos de paso en {time.monotonic() - t0:.1f} s", flush=True)
    rclpy.shutdown()
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
