"""Inspección de un satélite cooperativo en ROS 2 (hito 13): el caza da una vuelta alrededor del objetivo en una
órbita relativa natural (la elipse 2:1 de Clohessy-Wiltshire) con la cámara del morro apuntándole. El mismo
guiado que src/control/inspeccion.ts:

- en cada punto (x, y) de LVLH, la elipse centrada en el objetivo pide ẋ = n·y/2 y ẏ = −2n·x; el caza entra con
  un impulso de mm/s (/caza/impulso, Δv en su marco: el controlador de propulsión lo temporiza) y cada 1/8 de
  órbita corrige la diferencia con su velocidad medida (arrastre diferencial, J2);
- la rueda (/caza/rueda) mantiene el morro hacia el objetivo (PD a 1 Hz).

Con Dársena en lockstep a 1 s (una órbita, ~93 min simulados, en un par de minutos):
  python3 ejemplos/rpo/inspeccion.py [--hasta 6200]
Sale con 0 si da la vuelta completa sin acercarse a menos de 1 m y apuntando (±10°) más del 90 % del tiempo.
"""
import argparse
import math
import sys

import rclpy
from geometry_msgs.msg import PoseStamped, Vector3
from rclpy.node import Node
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Imu
from std_msgs.msg import Float32

N = math.sqrt(398600.4418e9 / (6378137 + 400e3) ** 3)  # movimiento medio del objetivo (400 km)
CADA = math.pi / 4 / N


def rumbo(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def angulo(a):
    return math.atan2(math.sin(a), math.cos(a))


class Inspeccion(Node):
    def __init__(self, hasta):
        super().__init__('inspeccion', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
        self.hasta = hasta
        self.caza = self.obj = None
        self.t_caza = self.t_obj = -1.0
        self.pendiente = None
        self.w = 0.0
        self.historia = []
        self.siguiente_control = 1.0
        self.siguiente_correccion = 0.0
        self.recorrido, self.marcacion, self.d_min, self.apuntadas, self.medidas, self.dv = 0.0, None, 1e9, 0, 0, 0.0
        self.fin = False
        self.create_subscription(PoseStamped, '/caza/pose_cenital', lambda m: self.pose(m, 'caza'), 50)
        self.create_subscription(PoseStamped, '/objetivo/pose_cenital', lambda m: self.pose(m, 'obj'), 50)
        self.create_subscription(Imu, '/caza/imu', lambda m: setattr(self, 'w', m.angular_velocity.z), 50)
        self.create_subscription(Clock, '/clock', self.reloj, 10)
        self.pub_rueda = self.create_publisher(Float32, '/caza/rueda', 10)
        self.pub_imp = self.create_publisher(Vector3, '/caza/impulso', 10)

    def pose(self, m, cual):
        setattr(self, cual, m.pose)
        setattr(self, f't_{cual}', m.header.stamp.sec + m.header.stamp.nanosec / 1e9)
        self.intentar()

    def reloj(self, m):
        t = m.clock.sec + m.clock.nanosec / 1e9
        if self.pendiente is None and t + 1e-6 >= self.siguiente_control:
            self.pendiente = math.floor(t + 1e-6)
        self.intentar()

    def intentar(self):
        """Un paso de control por segundo simulado, con las poses de ese segundo (los topics no llegan ordenados
        entre sí: la cámara, a 30 Hz con 50 ms de latencia, puede llegar después del /clock de la frontera)."""
        t = self.pendiente
        if t is None or self.caza is None or self.obj is None or min(self.t_caza, self.t_obj) < t - 0.1:
            return
        self.pendiente = None
        self.siguiente_control = t + 1.0
        x = self.caza.position.x - self.obj.position.x
        y = self.caza.position.y - self.obj.position.y
        self.historia = [h for h in self.historia if t - h[0] <= 30] + [(t, x, y)]
        psi = rumbo(self.caza.orientation)
        if t >= self.siguiente_correccion:
            t0, x0, y0 = self.historia[0]
            v = ((x - x0) / (t - t0), (y - y0) / (t - t0)) if t - t0 > 10 else (0.0, 0.0)
            dv = (N * y / 2 - v[0], -2 * N * x - v[1])
            c, s = math.cos(psi), math.sin(psi)
            self.pub_imp.publish(Vector3(x=c * dv[0] + s * dv[1], y=-s * dv[0] + c * dv[1], z=0.0))
            self.dv += math.hypot(*dv)
            self.siguiente_correccion = t + CADA
            print(f't = {t:6.0f} s · a {math.hypot(x, y):.2f} m · corrección de {math.hypot(*dv) * 1000:.2f} mm/s', flush=True)
        e = angulo(psi - math.atan2(-y, -x))
        self.pub_rueda.publish(Float32(data=4e-4 * e + 2.5e-3 * self.w))
        mk = math.atan2(y, x)
        if self.marcacion is not None:
            self.recorrido += angulo(mk - self.marcacion)
        self.marcacion = mk
        self.d_min = min(self.d_min, math.hypot(x, y))
        if t > 120:
            self.medidas += 1
            self.apuntadas += abs(e) < math.radians(10)
        if t >= self.hasta:
            self.fin = True


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--hasta', type=float, default=6200)
    a = ap.parse_args()
    rclpy.init()
    n = Inspeccion(a.hasta)
    while rclpy.ok() and not n.fin:
        rclpy.spin_once(n, timeout_sec=1.0)
    vuelta = math.degrees(abs(n.recorrido))
    apuntado = n.apuntadas / max(1, n.medidas)
    ok = vuelta >= 360 and n.d_min >= 1.0 and apuntado >= 0.9
    print(f"{'✓' if ok else '✗'} inspección: {vuelta:.0f}° alrededor del objetivo, a {n.d_min:.2f} m como mínimo, apuntándole el {apuntado * 100:.0f} % del tiempo; Δv {n.dv * 1000:.1f} mm/s", flush=True)
    rclpy.shutdown()
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
