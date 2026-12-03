"""Pausa y paso a paso de Dársena desde ROS 2 (hito 17), con Nav2 o MoveIt en marcha:

  python3 ejemplos/servicios/pausa_paso.py [--a-los 8] [--pausa 5] [--pasos 50]

A los `--a-los` segundos pausa la simulación (/darsena/pausa true) y comprueba que /clock se para; la avanza
`--pasos` pasos (/darsena/paso) y comprueba que /clock avanza exactamente eso; tras `--pausa` segundos, la
reanuda. Sale con 0 si todo se cumple (el ejemplo de Nav2 o MoveIt tiene que acabar bien igualmente).
"""
import argparse
import sys
import time

import rclpy
from rclpy.node import Node
from rosgraph_msgs.msg import Clock
from std_srvs.srv import SetBool, Trigger


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--a-los', type=float, default=8.0)
    ap.add_argument('--pausa', type=float, default=5.0)
    ap.add_argument('--pasos', type=int, default=50)
    a = ap.parse_args()
    rclpy.init()
    n = Node('darsena_pausa_paso')
    reloj = {'t': None}
    n.create_subscription(Clock, '/clock', lambda m: reloj.__setitem__('t', m.clock.sec + m.clock.nanosec / 1e9), 10)
    pausa = n.create_client(SetBool, '/darsena/pausa')
    paso = n.create_client(Trigger, '/darsena/paso')
    if not pausa.wait_for_service(timeout_sec=60) or not paso.wait_for_service(timeout_sec=10):
        print('✗ no aparecen /darsena/pausa ni /darsena/paso')
        sys.exit(1)

    def llamar(cliente, req):
        f = cliente.call_async(req)
        rclpy.spin_until_future_complete(n, f, timeout_sec=5)
        return f.result()

    def esperar(s):
        fin = time.monotonic() + s
        while time.monotonic() < fin:
            rclpy.spin_once(n, timeout_sec=0.05)

    esperar(a.a_los)
    r = llamar(pausa, SetBool.Request(data=True))
    print(f'· pausa: {r.message}', flush=True)
    esperar(1.0)
    t1 = reloj['t']
    esperar(1.5)
    quieto = reloj['t'] == t1
    print(f"· /clock {'parado' if quieto else 'sigue'} en {t1:.3f} s", flush=True)
    for _ in range(a.pasos):
        r = llamar(paso, Trigger.Request())
    esperar(0.5)
    avance = reloj['t'] - t1
    print(f'· {a.pasos} pasos: /clock avanza {avance * 1000:.1f} ms ({r.message})', flush=True)
    esperar(max(0.0, a.pausa - 3))
    r = llamar(pausa, SetBool.Request(data=False))
    print(f'· {r.message}', flush=True)
    esperar(1.5)
    sigue = reloj['t'] > t1 + avance + 0.5
    ok = quieto and avance > 0 and sigue
    print(f"{'✓' if ok else '✗'} pausa y paso desde ROS: /clock {'se para' if quieto else 'no se para'}, avanza {avance * 1000:.1f} ms con {a.pasos} pasos y {'sigue' if sigue else 'no sigue'} al reanudar", flush=True)
    rclpy.shutdown()
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
