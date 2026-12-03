"""Servicio en órbita en ROS 2 (hito 13): el brazo del satélite de servicio captura un satélite que deriva.

Con la cámara de navegación (/servicio/agarradera, pose de la agarradera del cliente en la base) y el efector
(/servicio/efector), manda velocidades cartesianas al servo de Dársena (/servicio/velocidad_efector, como MoveIt
Servo): se acerca a 20 cm delante de la agarradera, entra a 2 cm/s y pide cerrar el pestillo (/servicio/capturar).
Es el mismo guiado que src/control/captura.ts.

  python3 ejemplos/servicio/capturar.py
Sale con 0 si captura y el momento angular del conjunto (/servicio/momento) se conserva a menos del 0,1 %.
"""
import sys
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, Twist, Vector3Stamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Bool


def eje_x(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([1 - 2 * (y * y + z * z), 2 * (x * y + w * z), 2 * (x * z - w * y)])


class Captura(Node):
    def __init__(self):
        super().__init__('servicio_captura', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
        self.agarradera = self.efector = None
        self.t_cam = None
        self.p_ant = None
        self.v_agarradera = np.zeros(3)
        self.L = []
        self.capturado = False
        self.fase = 'acercarse'
        q = qos_profile_sensor_data
        self.create_subscription(PoseStamped, '/servicio/agarradera', self.cb_cam, q)
        self.create_subscription(PoseStamped, '/servicio/efector', lambda m: setattr(self, 'efector', m.pose), q)
        self.create_subscription(Vector3Stamped, '/servicio/momento', lambda m: self.L.append(np.array([m.vector.x, m.vector.y, m.vector.z])), q)
        self.create_subscription(Bool, '/servicio/capturado', lambda m: setattr(self, 'capturado', m.data), q)
        self.pub_v = self.create_publisher(Twist, '/servicio/velocidad_efector', 10)
        self.pub_c = self.create_publisher(Bool, '/servicio/capturar', 10)
        self.create_timer(0.05, self.paso)

    def cb_cam(self, m):
        t = m.header.stamp.sec + m.header.stamp.nanosec / 1e9
        p = np.array([m.pose.position.x, m.pose.position.y, m.pose.position.z])
        if self.p_ant is not None and t > self.t_cam:
            self.v_agarradera = 0.9 * self.v_agarradera + 0.1 * (p - self.p_ant) / (t - self.t_cam)
        self.p_ant, self.t_cam, self.agarradera = p, t, m.pose

    def paso(self):
        if self.agarradera is None or self.efector is None:
            return
        if self.capturado:
            self.fase = 'capturado'
            self.pub_v.publish(Twist())
            return
        a = self.agarradera
        pa = np.array([a.position.x, a.position.y, a.position.z])
        xa = eje_x(a.orientation)
        e = self.efector
        pe = np.array([e.position.x, e.position.y, e.position.z])
        objetivo = pa + (0.2 if self.fase == 'acercarse' else 0.0) * xa
        err = objetivo - pe
        vmax = 0.1 if self.fase == 'acercarse' else 0.02
        v = 0.6 * err + self.v_agarradera
        if np.linalg.norm(v) > vmax:
            v *= vmax / np.linalg.norm(v)
        w = 0.8 * np.cross(eje_x(e.orientation), -xa)
        t = Twist()
        t.linear.x, t.linear.y, t.linear.z = map(float, v)
        t.angular.x, t.angular.y, t.angular.z = map(float, w)
        self.pub_v.publish(t)
        if self.fase == 'acercarse' and np.linalg.norm(err) < 0.02:
            self.fase = 'aproximacion'
            self.get_logger().info('a 20 cm de la agarradera y alineado: aproximación final')
        if self.fase == 'aproximacion' and np.linalg.norm(pa - pe) < 0.04:
            self.pub_c.publish(Bool(data=True))


def main():
    rclpy.init()
    n = Captura()
    t0 = time.monotonic()
    while rclpy.ok() and time.monotonic() - t0 < 150 and not (n.capturado and len(n.L) > 50 and time.monotonic() - n.t_fin > 10 if hasattr(n, 't_fin') else False):
        rclpy.spin_once(n, timeout_sec=0.05)
        if n.capturado and not hasattr(n, 't_fin'):
            n.t_fin = time.monotonic()
            print(f'✓ capturado (t = {n.t_cam:.1f} s simulados); 10 s más para ver el conjunto girar', flush=True)
    err = max(np.linalg.norm(L - n.L[0]) for L in n.L) / np.linalg.norm(n.L[0]) if n.L else float('nan')
    ok = n.capturado and err < 1e-3
    print(f"{'✓' if ok else '✗'} servicio en órbita: {'capturado' if n.capturado else 'sin capturar'}; momento angular del conjunto conservado al {err * 100:.4f} % (máx. 0,1 %)", flush=True)
    rclpy.shutdown()
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
