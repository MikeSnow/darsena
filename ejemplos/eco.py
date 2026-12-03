"""Nodo de eco para medir la latencia del puente (hito 0): lo que llega por /darsena/ping (Twist) sale por /darsena/pong.

  source /opt/ros/jazzy/setup.bash && export RMW_IMPLEMENTATION=rmw_zenoh_cpp
  python3 ejemplos/eco.py
"""
import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rosgraph_msgs.msg import Clock


class Eco(Node):
    def __init__(self):
        super().__init__('darsena_eco')
        self.pub = self.create_publisher(Twist, '/darsena/pong', 10)
        self.create_subscription(Twist, '/darsena/ping', self.pub.publish, 10)
        # suscribirse a /clock anuncia su hash de tipo: así Dársena puede publicarlo
        self.relojes = 0
        self.create_subscription(Clock, '/clock', self.reloj, 10)
        self.create_timer(2.0, lambda: self.get_logger().info(f'/clock recibidos: {self.relojes}'))

    def reloj(self, _msg):
        self.relojes += 1


def main():
    rclpy.init()
    rclpy.spin(Eco())


if __name__ == '__main__':
    main()
