"""Modo espejo en vivo (hito 17): mide cómo sigue el gemelo (npm run espejo, en /gemelo/…) al robot.

  python3 ejemplos/rpo/espejo.py [--segundos 40]

Escucha /gemelo/error durante `--segundos` y comprueba que el gemelo no pisa al robot: un solo publicador de /clock y
de /caza/pose_cenital (los del robot). Sale con 0 si el gemelo publica a la tasa de la cámara (≥ 25 Hz) y su error
mediano es < 2 cm.
"""
import argparse
import statistics
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped, Vector3Stamped
from std_msgs.msg import Float32


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--segundos', type=float, default=40.0)
    a = ap.parse_args()
    rclpy.init()
    n = Node('darsena_espejo_monitor')
    errores = []
    n.create_subscription(Float32, '/gemelo/error', lambda m: errores.append(m.data), 50)
    n.create_subscription(PoseStamped, '/gemelo/caza/pose_cenital', lambda m: None, qos_profile_sensor_data)
    # la telemetría de actuadores del robot (lo aplicado y cuándo): con esta suscripción su tipo está en el grafo y el
    # puente de Dársena (que aprende los hashes de tipo de lo que hay en el grafo) la publica
    actuadores = []
    n.create_subscription(Vector3Stamped, '/caza/actuadores', lambda m: actuadores.append(1), 50)
    t0 = time.monotonic()
    while time.monotonic() - t0 < a.segundos:
        rclpy.spin_once(n, timeout_sec=0.05)
    pub_reloj = n.count_publishers('/clock')
    pub_pose = n.count_publishers('/caza/pose_cenital')
    hz = len(errores) / a.segundos
    if not errores:
        print('✗ no llega /gemelo/error: ¿está en marcha npm run espejo?')
        sys.exit(1)
    cm = sorted(e * 100 for e in errores)
    med, p95, mx = statistics.median(cm), cm[int(0.95 * (len(cm) - 1))], cm[-1]
    print(f'· /gemelo/error: {len(errores)} medidas ({hz:.1f} Hz); mediana {med:.2f} cm, p95 {p95:.2f} cm, máximo {mx:.2f} cm', flush=True)
    print(f'· publicadores: /clock {pub_reloj}, /caza/pose_cenital {pub_pose} (los del robot); /caza/actuadores: {len(actuadores) / a.segundos:.0f} Hz', flush=True)
    ok = hz >= 25 and med < 2 and pub_reloj == 1 and pub_pose == 1
    print(f"{'✓' if ok else '✗'} espejo en vivo: el gemelo sigue al robot a {hz:.0f} Hz con {med:.2f} cm de error mediano, sin pisar sus topics", flush=True)
    rclpy.shutdown()
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
