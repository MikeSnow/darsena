"""Comprueba en el grafo ROS 2 que lo que se publica cumple el contrato de un driver real (hitos 15 y 16).

  python3 ejemplos/contrato/comprobar.py contratos/ouster-ros-os1.json [contratos/otro.json …] [--segundos 6]

Para cada topic del contrato: que existe con ese tipo, el frame_id de la cabecera y la codificación (imágenes) del
primer mensaje, la QoS de quien lo publica y la tasa medida. Sirve igual con Dársena que con el sensor real: así
se comprueba que cambiar de uno a otro es cambiar de launch. Sale con 0 si cumple todos los contratos.
"""
import argparse
import json
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSReliabilityPolicy, qos_profile_sensor_data
from rosidl_runtime_py.utilities import get_message


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('contratos', nargs='+')
    ap.add_argument('--segundos', type=float, default=6.0)
    a = ap.parse_args()
    rclpy.init()
    n = Node('darsena_contrato', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
    contratos = [json.load(open(c, encoding='utf-8')) for c in a.contratos]
    topics = [t for c in contratos for t in c['topics']]

    # suscripciones desde el principio, con el tipo del contrato: así el topic aparece en el grafo con su tipo (y el
    # puente de Dársena, que aprende los hashes de tipo de lo que hay en el grafo, puede publicarlo)
    vistos = {}
    subs = []
    for t in topics:
        vistos[t['nombre']] = {'n': 0, 'primero': None}

        def cb(m, nombre=t['nombre']):
            v = vistos[nombre]
            v['n'] += 1
            if v['primero'] is None:
                v['primero'] = m
        try:
            msg = get_message(t['tipo'])
        except (ModuleNotFoundError, AttributeError, ValueError):
            # tipo propio del fabricante sin su paquete instalado (p. ej. realsense2_camera_msgs)
            if t.get('obligatorio', True):
                raise
            continue
        subs.append(n.create_subscription(msg, t['nombre'], cb, qos_profile_sensor_data))

    # espera a que haya quien publique cada topic obligatorio (la simulación tarda unos segundos en arrancar)
    fin = time.monotonic() + 60
    obligatorios = [t['nombre'] for t in topics if t.get('obligatorio', True)]
    while time.monotonic() < fin and not all(n.count_publishers(x) for x in obligatorios):
        rclpy.spin_once(n, timeout_sec=0.5)
    for v in vistos.values():
        v['n'] = 0
    t0 = time.monotonic()
    while time.monotonic() - t0 < a.segundos:
        rclpy.spin_once(n, timeout_sec=0.05)
    pared = time.monotonic() - t0

    ok_total = True
    for c in contratos:
        ok = True
        lineas = []
        for t in c['topics']:
            pubs = n.get_publishers_info_by_topic(t['nombre'])
            v = vistos[t['nombre']]
            v['tipo'] = pubs[0].topic_type if pubs else None
            if not pubs:
                if t.get('obligatorio', True):
                    ok = False
                    lineas.append(f"  ✗ {t['nombre']}: no se publica")
                else:
                    lineas.append(f"  · {t['nombre']}: no se publica (opcional: {t.get('motivo', '')})")
                continue
            errores = []
            if v['tipo'] != t['tipo']:
                errores.append(f"tipo {v['tipo']} (el driver: {t['tipo']})")
            m = v['primero']
            if m is None:
                errores.append('no llega ningún mensaje')
            else:
                if 'frame_id' in t and hasattr(m, 'header') and m.header.frame_id != t['frame_id']:
                    errores.append(f"frame_id {m.header.frame_id} (el driver: {t['frame_id']})")
                if 'encoding' in t and getattr(m, 'encoding', None) != t['encoding']:
                    errores.append(f"encoding {getattr(m, 'encoding', None)} (el driver: {t['encoding']})")
            qos = ''
            if 'qos' in t:
                be = any(p.qos_profile.reliability == QoSReliabilityPolicy.BEST_EFFORT for p in pubs)
                real = 'sensor_data' if be else 'reliable'
                qos = f", QoS {real}"
                if real != t['qos']:
                    errores.append(f"QoS {real} (el driver: {t['qos']})")
            hz = v['n'] / pared
            if errores:
                ok = False
                lineas.append(f"  ✗ {t['nombre']}: " + '; '.join(errores))
            else:
                lineas.append(f"  ✓ {t['nombre']} {v['tipo']}" + (f" [{m.header.frame_id}]" if hasattr(m, 'header') else '') + f", {hz:.1f} Hz de pared{qos}")
        print(f"{'✓' if ok else '✗'} contrato de {c['driver']}")
        print('\n'.join(lineas))
        ok_total = ok_total and ok
    n.destroy_node()
    rclpy.shutdown()
    sys.exit(0 if ok_total else 1)


if __name__ == '__main__':
    main()
