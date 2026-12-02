"""Ejemplo ROS 2 (hito 1): estima el sesgo del giróscopo de la IMU simulada con el robot parado.

Con el robot quieto, la verdad es ω = 0: la media de /imu es el sesgo y su dispersión, el ruido blanco.
Compáralo con lo que configuraste en Dársena (MEMS_IMU en src/core/sensors.ts).

  source /opt/ros/jazzy/setup.bash && export RMW_IMPLEMENTATION=rmw_zenoh_cpp
  python3 ejemplos/sesgo_imu.py
"""
import math

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import Imu


class SesgoImu(Node):
    def __init__(self):
        # use_sim_time: el nodo usa el /clock de Dársena (y su suscripción le enseña a Dársena el hash del tipo)
        super().__init__('sesgo_imu', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.n = 0
        self.suma = [0.0, 0.0, 0.0]
        self.suma2 = [0.0, 0.0, 0.0]
        self.create_subscription(Imu, '/imu', self.medida, 50)
        self.create_timer(2.0, self.informe)

    def medida(self, m: Imu):
        w = (m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z)
        self.n += 1
        for i in range(3):
            self.suma[i] += w[i]
            self.suma2[i] += w[i] * w[i]

    def informe(self):
        if self.n < 2:
            self.get_logger().info('esperando /imu… (¿está conectado el puente en Dársena?)')
            return
        media = [s / self.n for s in self.suma]
        sigma = [math.sqrt(max(0.0, s2 / self.n - mu * mu)) for s2, mu in zip(self.suma2, media)]
        self.get_logger().info(
            f'{self.n} muestras · sesgo [{media[0]:+.5f} {media[1]:+.5f} {media[2]:+.5f}] rad/s · '
            f'σ [{sigma[0]:.5f} {sigma[1]:.5f} {sigma[2]:.5f}] rad/s'
        )


def main():
    rclpy.init()
    rclpy.spin(SesgoImu())


if __name__ == '__main__':
    main()
