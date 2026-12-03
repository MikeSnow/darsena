"""Manda al robot de Dársena a un punto del mapa con Nav2 y dice cuánto tarda y a qué distancia se queda.

  python3 ejemplos/nav2/ir_a.py 2.0 -1.0      (x, y en metros, marco «map»; o varios puntos: x1 y1 x2 y2 …)
"""
import math
import sys
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from rclpy.parameter import Parameter


def main():
    # uno o varios puntos (x y x y …): con SLAM, una meta lejana puede caer fuera del mapa que hay al empezar;
    # los puntos intermedios lo van descubriendo
    v = [float(x) for x in sys.argv[1:]]
    puntos = list(zip(v[0::2], v[1::2]))
    rclpy.init()
    nav = BasicNavigator()
    nav.set_parameters([Parameter('use_sim_time', value=True)])
    # con SLAM no hay AMCL: espera solo a que bt_navigator esté activo
    nav.waitUntilNav2Active(localizer='robot_localization')
    t0 = time.time()
    res = None
    for x, y in puntos:
        meta = PoseStamped()
        meta.header.frame_id = 'map'
        meta.header.stamp = nav.get_clock().now().to_msg()
        meta.pose.position.x = x
        meta.pose.position.y = y
        meta.pose.orientation.w = 1.0
        nav.goToPose(meta)
        while not nav.isTaskComplete():
            fb = nav.getFeedback()
            if fb and int(time.time() - t0) % 5 == 0:
                print(f'  quedan {fb.distance_remaining:.2f} m', flush=True)
            time.sleep(0.5)
        res = nav.getResult()
        print(f'  ({x}, {y}): {res.name if hasattr(res, "name") else res} a los {time.time() - t0:.1f} s', flush=True)
        if res != TaskResult.SUCCEEDED:
            break
    print(f'resultado: {res.name if hasattr(res, "name") else res} en {time.time() - t0:.1f} s', flush=True)
    rclpy.shutdown()
    sys.exit(0 if res == TaskResult.SUCCEEDED else 1)


if __name__ == '__main__':
    main()
