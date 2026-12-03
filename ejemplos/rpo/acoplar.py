"""Hito 4: acoplamiento del caza con el objetivo en la mesa de aire, solo con lo que tendrá el robot real
(API de Dársena = API del subproyecto 04-robot-rpo).

Entradas:  /caza/pose_cenital, /objetivo/pose_cenital (webcam cenital + ArUco), /caza/imu (giróscopo)
Salidas:   /caza/valvulas (std_msgs/UInt16, una válvula por bit), /caza/rueda (std_msgs/Float32, par en N·m)
Final:     /acople (std_msgs/Bool)

Guiado en dos fases:
  1. ir al punto de espera, 12 cm delante del puerto, apuntando a él (PD en posición con válvulas todo/nada;
     el rumbo lo lleva la rueda de reacción);
  2. aproximación final por el eje del puerto a 2 cm/s hasta que la sonda entra.

  python3 ejemplos/rpo/acoplar.py
  python3 ejemplos/rpo/acoplar.py --ros-args -r __ns:=/a      # un caza de orbita_dos (topics relativos: /a/caza/…)
"""
import math
import sys
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool, Float32, UInt16

SONDA = 0.116  # del centro del caza a la punta de la sonda [m]
PUERTO = 0.095  # del centro del objetivo a la boca del puerto [m]
ESPERA = 0.12  # punto de espera delante del puerto [m]
V_FINAL = 0.02  # velocidad de la aproximación final [m/s]


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def angulo(a):
    return math.atan2(math.sin(a), math.cos(a))


def mascara(fx, fy, umbral):
    """Válvulas por signos (mismo reparto que valvulasPara de Dársena)."""
    m = 0
    if fx > umbral:
        m |= (1 << 2) | (1 << 3)
    elif fx < -umbral:
        m |= (1 << 0) | (1 << 1)
    if fy > umbral:
        m |= (1 << 6) | (1 << 7)
    elif fy < -umbral:
        m |= (1 << 4) | (1 << 5)
    return m


class Acople(Node):
    def __init__(self):
        super().__init__('darsena_acople', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.caza = self.obj = None
        self.prev = None  # (t, x, y) para estimar la velocidad
        self.vel = (0.0, 0.0)
        self.w = 0.0
        self.fase = 1
        self.acoplado = False
        self.t_fase2 = None
        self.create_subscription(PoseStamped, 'caza/pose_cenital', self.pose_caza, 10)
        self.create_subscription(PoseStamped, 'objetivo/pose_cenital', lambda m: setattr(self, 'obj', m), 10)
        self.create_subscription(Imu, 'caza/imu', lambda m: setattr(self, 'w', m.angular_velocity.z), 50)
        self.create_subscription(Bool, 'acople', self.al_acoplar, 10)
        self.valv = self.create_publisher(UInt16, 'caza/valvulas', 10)
        self.rueda = self.create_publisher(Float32, 'caza/rueda', 10)
        self.create_timer(0.05, self.control)  # 20 Hz (tiempo simulado)

    def pose_caza(self, m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        x, y = m.pose.position.x, m.pose.position.y
        if self.prev and t > self.prev[0]:
            dt = t - self.prev[0]
            a = 0.3  # filtro paso bajo: la cámara tiene 2 mm de ruido
            self.vel = ((1 - a) * self.vel[0] + a * (x - self.prev[1]) / dt, (1 - a) * self.vel[1] + a * (y - self.prev[2]) / dt)
        self.prev = (t, x, y)
        self.caza = m

    def al_acoplar(self, m):
        # solo vale en la aproximación final: un /acople que llegue antes (p. ej. de una simulación anterior)
        # no cuadra con el estado del guiado y se ignora
        if m.data and not self.acoplado and self.fase == 2:
            self.acoplado = True
            self.get_logger().info('¡ACOPLADO!')

    def control(self):
        if self.caza is None or self.obj is None:
            return
        if self.acoplado:
            self.valv.publish(UInt16(data=0))
            self.rueda.publish(Float32(data=0.0))
            return
        cx, cy, cpsi = self.caza.pose.position.x, self.caza.pose.position.y, yaw(self.caza.pose.orientation)
        ox, oy, opsi = self.obj.pose.position.x, self.obj.pose.position.y, yaw(self.obj.pose.orientation)
        ax, ay = math.cos(opsi), math.sin(opsi)  # eje del puerto (hacia fuera)
        px, py = ox + PUERTO * ax, oy + PUERTO * ay
        # distancia deseada de la punta de la sonda a la boca del puerto
        if self.fase == 1:
            d = ESPERA
        else:
            d = max(-0.02, ESPERA - V_FINAL * (self.get_clock().now().nanoseconds * 1e-9 - self.t_fase2))
        dx, dy = px + (SONDA + d) * ax - cx, py + (SONDA + d) * ay - cy
        vdx, vdy = (-V_FINAL * ax, -V_FINAL * ay) if self.fase == 2 else (0.0, 0.0)
        # PD en el marco del mundo → marco del caza
        kp, kd = 4.0, 6.0
        fx_w = kp * dx + kd * (vdx - self.vel[0])
        fy_w = kp * dy + kd * (vdy - self.vel[1])
        c, s = math.cos(cpsi), math.sin(cpsi)
        fx, fy = c * fx_w + s * fy_w, -s * fx_w + c * fy_w
        self.valv.publish(UInt16(data=mascara(fx, fy, 0.03)))
        # rumbo: apuntar la sonda al puerto (rumbo deseado = eje del puerto + 180°) con la rueda de reacción
        e = angulo(cpsi - (opsi + math.pi))
        par_cuerpo = -(0.03 * e + 0.02 * self.w)
        self.rueda.publish(Float32(data=-par_cuerpo))  # la rueda gira al revés que el cuerpo
        if self.fase == 1 and math.hypot(dx, dy) < 0.01 and math.hypot(*self.vel) < 0.01 and abs(e) < 0.05:
            self.fase = 2
            self.t_fase2 = self.get_clock().now().nanoseconds * 1e-9
            self.get_logger().info('en el punto de espera: aproximación final')


def main():
    rclpy.init()
    n = Acople()
    t0 = time.time()
    args = rclpy.utilities.remove_ros_args(sys.argv)  # sin --ros-args (p. ej. -r __ns:=/a)
    limite = float(args[1]) if len(args) > 1 else 240.0  # s; en órbita la aproximación de 3 m tarda ~1,5 min
    while rclpy.ok() and not n.acoplado and time.time() - t0 < limite:
        rclpy.spin_once(n, timeout_sec=0.05)
    for _ in range(10):
        rclpy.spin_once(n, timeout_sec=0.05)
    print(f'{"✓ acoplado" if n.acoplado else "✗ sin acoplar"} en {time.time() - t0:.1f} s', flush=True)
    rclpy.shutdown()
    sys.exit(0 if n.acoplado else 1)


if __name__ == '__main__':
    main()
