"""Captura el contrato de un grafo ROS 2 en marcha (hito 16): la simulación o el robot real.

  python3 ejemplos/contrato/capturar.py salida.json [--topics /camera/camera/color/image_raw …] [--prefijo /camera] [--segundos 6]

Para cada topic: tipo, frame_id y codificación (imágenes) del primer mensaje, tasa (medida con los sellos de las
cabeceras: en tiempo simulado si es la simulación) y QoS de quien lo publica; y el use_sim_time de cada nodo que
responda a sus parámetros. El resultado es un contrato como los de contratos/: se compara con
ejemplos/contrato/comprobar.py (p. ej. la captura del robot real contra la simulación).
"""
import argparse
import json
import time

import rclpy
from rcl_interfaces.srv import GetParameters
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSReliabilityPolicy, qos_profile_sensor_data
from rosidl_runtime_py.utilities import get_message


def sello(m):
    h = getattr(m, 'header', None)
    return h.stamp.sec + h.stamp.nanosec / 1e9 if h is not None else None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('salida')
    ap.add_argument('--topics', nargs='*', default=[])
    ap.add_argument('--prefijo', default='')
    ap.add_argument('--segundos', type=float, default=6.0)
    ap.add_argument('--driver', default='capturado')
    a = ap.parse_args()
    rclpy.init()
    n = Node('darsena_captura')
    time.sleep(1.0)
    for _ in range(10):
        rclpy.spin_once(n, timeout_sec=0.1)
    grafo = dict(n.get_topic_names_and_types())
    nombres = a.topics or sorted(t for t in grafo if t.startswith(a.prefijo) and t not in ('/rosout', '/parameter_events'))
    vistos = {}
    for t in nombres:
        if t not in grafo:
            continue
        vistos[t] = {'tipo': grafo[t][0], 'primero': None, 'sellos': []}

        def cb(m, t=t):
            v = vistos[t]
            if v['primero'] is None:
                v['primero'] = m
            s = sello(m)
            if s is not None:
                v['sellos'].append(s)
        try:
            n.create_subscription(get_message(grafo[t][0]), t, cb, qos_profile_sensor_data)
        except (ModuleNotFoundError, AttributeError, ValueError):
            pass
    fin = time.monotonic() + a.segundos
    while time.monotonic() < fin:
        rclpy.spin_once(n, timeout_sec=0.05)
    topics = []
    for t, v in vistos.items():
        e = {'nombre': t, 'tipo': v['tipo']}
        m = v['primero']
        if m is not None and hasattr(m, 'header'):
            e['frame_id'] = m.header.frame_id
        if m is not None and hasattr(m, 'encoding'):
            e['encoding'] = m.encoding
        s = sorted(v['sellos'])
        if len(s) > 2 and s[-1] > s[0]:
            e['hz'] = round((len(s) - 1) / (s[-1] - s[0]), 2)
        pubs = n.get_publishers_info_by_topic(t)
        if pubs:
            q = pubs[0].qos_profile
            e['qos'] = 'sensor_data' if q.reliability == QoSReliabilityPolicy.BEST_EFFORT else 'reliable'
            if q.durability == QoSDurabilityPolicy.TRANSIENT_LOCAL:
                e['durabilidad'] = 'transient_local'
        topics.append(e)
    # use_sim_time de los nodos (los que tienen el servicio de parámetros; el puente de Dársena no)
    nodos = []
    for nombre, ns in n.get_node_names_and_namespaces():
        completo = (ns.rstrip('/') + '/' + nombre) if ns != '/' else '/' + nombre
        if nombre == 'darsena_captura':
            continue
        c = n.create_client(GetParameters, f'{completo}/get_parameters')
        if not c.wait_for_service(timeout_sec=0.3):
            continue
        f = c.call_async(GetParameters.Request(names=['use_sim_time']))
        rclpy.spin_until_future_complete(n, f, timeout_sec=1.0)
        if f.result() and f.result().values:
            nodos.append({'nombre': completo, 'use_sim_time': bool(f.result().values[0].bool_value)})
    json.dump({'driver': a.driver, 'fuente': [f'capturado del grafo ROS ({time.strftime("%Y-%m-%d")})'], 'topics': topics, 'nodos': nodos}, open(a.salida, 'w', encoding='utf-8'), ensure_ascii=False, indent=2)
    print(f'· {len(topics)} topics y {len(nodos)} nodos en {a.salida}')
    rclpy.shutdown()


if __name__ == '__main__':
    main()
