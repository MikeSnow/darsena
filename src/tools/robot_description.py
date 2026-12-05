#!/usr/bin/env python3
"""Lee el URDF de un topic (std_msgs/String, como el /robot_description de robot_state_publisher) y lo deja con sus
mallas en una carpeta, para añadirlo a la biblioteca de Dársena (POST /api/modelos/desde-topic).

    python3 robot_description.py /robot_description /tmp/darsena-urdf/robot

Las rutas package://<paquete>/<ruta> se copian desde el share del paquete (ament_index). Imprime el nombre del robot.
"""
import os
import re
import shutil
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String


def main():
    topic, destino = sys.argv[1], sys.argv[2]
    rclpy.init()
    nodo = Node('darsena_robot_description')
    datos = []
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
    nodo.create_subscription(String, topic, lambda m: datos.append(m.data), qos)
    t0 = time.time()
    while not datos and time.time() - t0 < 10:
        rclpy.spin_once(nodo, timeout_sec=0.2)
    if not datos:
        print(f'ERROR: nadie publica en {topic} (¿robot_state_publisher en marcha?)', file=sys.stderr)
        sys.exit(2)
    urdf = datos[0]
    shutil.rmtree(destino, ignore_errors=True)
    os.makedirs(destino, exist_ok=True)
    from ament_index_python.packages import get_package_share_directory

    copiados = 0
    for paquete, ruta in sorted(set(re.findall(r'package://([^/"\s]+)/([^"\s]+)', urdf))):
        try:
            origen = os.path.join(get_package_share_directory(paquete), ruta)
        except Exception:
            print(f'aviso: no encuentro el paquete {paquete}', file=sys.stderr)
            continue
        if os.path.isfile(origen):
            final = os.path.join(destino, 'mallas', paquete, ruta)
            os.makedirs(os.path.dirname(final), exist_ok=True)
            shutil.copy(origen, final)
            copiados += 1
    nombre = re.search(r'<robot[^>]*\bname="([^"]+)"', urdf)
    nombre = re.sub(r'[^a-z0-9_]', '_', (nombre.group(1) if nombre else 'robot').lower())
    with open(os.path.join(destino, f'{nombre}.urdf'), 'w') as f:
        f.write(urdf)
    print(nombre)
    print(f'{copiados} mallas', file=sys.stderr)
    nodo.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
