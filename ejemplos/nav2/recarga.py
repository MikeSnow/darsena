"""Recarga en caliente con Nav2 en marcha (hito 14): edita el escenario que está corriendo Dársena y comprueba
que /clock nunca va hacia atrás y que la simulación sigue.

  python3 ejemplos/nav2/recarga.py bench/.recarga-nav2.json [--a-los 6] [--durante 25]

A los `--a-los` segundos añade una mesa al escenario (lejos del camino del robot); Dársena (npm run headless --
--escenario …) lo vuelve a cargar en caliente. Sale con 0 si /clock no retrocede y avanza después de la recarga.
"""
import argparse
import json
import time

import rclpy
from rclpy.node import Node
from rosgraph_msgs.msg import Clock


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('escenario')
    ap.add_argument('--a-los', type=float, default=6.0)
    ap.add_argument('--durante', type=float, default=25.0)
    a = ap.parse_args()
    rclpy.init()
    n = Node('darsena_recarga')
    estado = {'ultimo': None, 'atras': 0.0, 'n': 0}

    def reloj(m: Clock):
        t = m.clock.sec + m.clock.nanosec / 1e9
        if estado['ultimo'] is not None and t < estado['ultimo']:
            estado['atras'] = max(estado['atras'], estado['ultimo'] - t)
        estado['ultimo'] = t
        estado['n'] += 1
    n.create_subscription(Clock, '/clock', reloj, 10)
    t0 = time.monotonic()
    recargado = None
    while time.monotonic() - t0 < a.durante:
        rclpy.spin_once(n, timeout_sec=0.1)
        if recargado is None and time.monotonic() - t0 > a.a_los:
            e = json.load(open(a.escenario, encoding='utf-8'))
            e.setdefault('modelos', []).append({'id': 'mesa_trabajo', 'pos': [-2.2, -1.4, 0]})
            with open(a.escenario, 'w', encoding='utf-8') as f:
                json.dump(e, f, ensure_ascii=False, indent=2)
            recargado = estado['ultimo']
            print(f'· escenario cambiado (una mesa más) con /clock en {recargado:.2f} s', flush=True)
    ok = recargado is not None and estado['atras'] == 0 and estado['ultimo'] > recargado + 5
    print(f"{'✓' if ok else '✗'} /clock: {estado['n']} mensajes, de nunca atrás (máx. {estado['atras']:.3f} s) y en {estado['ultimo']:.2f} s al final", flush=True)
    rclpy.shutdown()
    raise SystemExit(0 if ok else 1)


if __name__ == '__main__':
    main()
