"""Unitree Go2 en ROS 2 (hito 13): de pie, trote hacia delante y giro con /cmd_vel (como el «sport mode» del
robot real) y comprobación con /odom.

  python3 ejemplos/go2/andar.py
Sale con 0 si avanza lo pedido (3,2 m) y gira lo pedido (206°) a ±15 % y sigue de pie (cuerpo a más de 20 cm del suelo):
la marcha va en lazo cerrado con la velocidad del cuerpo (hito 17).
"""
import math
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data


class Andar(Node):
    def __init__(self):
        super().__init__('go2_andar', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
        self.odom = None
        self.rumbo = None  # acumulado, sin envolver a ±180°
        self.create_subscription(Odometry, '/odom', self.al_odom, qos_profile_sensor_data)
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)

    def al_odom(self, m):
        q = m.pose.pose.orientation
        th = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        if self.rumbo is None:
            self.rumbo = th
        else:
            prev = math.atan2(math.sin(self.rumbo), math.cos(self.rumbo))
            self.rumbo += math.atan2(math.sin(th - prev), math.cos(th - prev))
        self.odom = m

    def pose(self):
        p = self.odom.pose.pose
        q = p.orientation
        return p.position.x, p.position.y, p.position.z, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

    def mandar(self, vx, wz, segundos):
        t = Twist()
        t.linear.x, t.angular.z = vx, wz
        fin = time.monotonic() + segundos
        while time.monotonic() < fin:
            self.pub.publish(t)
            rclpy.spin_once(self, timeout_sec=0.1)


def main():
    rclpy.init()
    n = Andar()
    t0 = time.monotonic()
    while n.odom is None and time.monotonic() - t0 < 30:
        rclpy.spin_once(n, timeout_sec=0.1)
    if n.odom is None:
        print('✗ no llega /odom')
        sys.exit(1)
    n.mandar(0.0, 0.0, 2.0)
    x0, y0, z0, th0 = n.pose()
    print(f'· de pie: cuerpo a {z0:.3f} m', flush=True)
    n.mandar(0.4, 0.0, 8.0)
    x1, y1, z1, th1 = n.pose()
    r1 = n.rumbo
    avance = math.hypot(x1 - x0, y1 - y0)
    print(f'· trote 8 s a 0,4 m/s: {avance:.2f} m (cuerpo a {z1:.3f} m)', flush=True)
    n.mandar(0.2, 0.6, 6.0)
    x2, y2, z2, th2 = n.pose()
    r2 = n.rumbo
    giro = math.degrees(abs(r2 - r1))
    print(f'· giro 6 s a 0,6 rad/s: {giro:.0f}° (cuerpo a {z2:.3f} m)', flush=True)
    n.mandar(0.0, 0.0, 2.0)
    _, _, z3, _ = n.pose()
    ok = abs(avance - 3.2) < 0.15 * 3.2 and abs(giro - 206) < 0.15 * 206 and min(z1, z2, z3) > 0.2
    print(f"{'✓' if ok else '✗'} Go2: avanza {avance:.2f} m, gira {giro:.0f}° y {'sigue de pie' if min(z1, z2, z3) > 0.2 else 'se ha caído'}", flush=True)
    rclpy.shutdown()
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
