"""Comprueba en el grafo ROS 2 que lo que se publica cumple el contrato de un driver real (hitos 15 y 16).

  python3 ejemplos/contrato/comprobar.py contratos/ouster-ros-os1.json [contratos/otro.json …] [--segundos 6]
  python3 ejemplos/contrato/comprobar.py contratos/ouster-ros-os1.json --captura captura.json   # sin ROS: un
      grafo capturado (capturar.py, p. ej. del robot real o de la simulación) frente al contrato

Para cada topic del contrato: que existe con ese tipo, el frame_id de la cabecera y la codificación (imágenes) del
primer mensaje, la QoS de quien lo publica y, si el contrato la da, la tasa (con los sellos: en tiempo simulado si
es la simulación; ±20 %); y, si el contrato tiene «nodos», el use_sim_time de cada uno. Sirve igual con Dársena
que con el robot real, y el contrato puede ser una captura del otro (ejemplos/contrato/capturar.py): así se ve
qué cambia de la simulación al robot. Sale con 0 si cumple todos los contratos.
"""
import argparse
import json
import sys
import time

import rclpy
from rclpy.node import Node
from rcl_interfaces.srv import GetParameters
from rclpy.qos import QoSReliabilityPolicy, qos_profile_sensor_data
from rosidl_runtime_py.utilities import get_message


def diferencias(contrato, captura):
    """Qué cambia de un contrato a una captura (sin ROS): topics, tipos, marcos, codificaciones, tasas, QoS y
    use_sim_time de los nodos."""
    cap = {t['nombre']: t for t in captura['topics']}
    out = []
    for t in contrato['topics']:
        c = cap.get(t['nombre'])
        if c is None:
            if t.get('obligatorio', True):
                out.append(f"{t['nombre']}: no está")
            continue
        for campo in ('tipo', 'frame_id', 'encoding', 'qos'):
            if campo in t and c.get(campo) != t[campo]:
                out.append(f"{t['nombre']}: {campo} {c.get(campo)} (el contrato: {t[campo]})")
        if 'hz' in t and 'hz' in c and abs(c['hz'] / t['hz'] - 1) > 0.2:
            out.append(f"{t['nombre']}: {c['hz']} Hz (el contrato: {t['hz']} Hz)")
    nodos = {x['nombre']: x for x in captura.get('nodos', [])}
    for x in contrato.get('nodos', []):
        y = nodos.get(x['nombre'])
        if y is None:
            out.append(f"nodo {x['nombre']}: no está")
        elif y['use_sim_time'] != x['use_sim_time']:
            out.append(f"nodo {x['nombre']}: use_sim_time {y['use_sim_time']} (el contrato: {x['use_sim_time']})")
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('contratos', nargs='+')
    ap.add_argument('--segundos', type=float, default=6.0)
    ap.add_argument('--captura', help='comparar con un grafo capturado (capturar.py) en vez de con el grafo vivo')
    a = ap.parse_args()
    if a.captura:
        captura = json.load(open(a.captura, encoding='utf-8'))
        ok = True
        for ruta in a.contratos:
            c = json.load(open(ruta, encoding='utf-8'))
            d = diferencias(c, captura)
            ok = ok and not d
            print(f"{'✓' if not d else '✗'} {c['driver']} frente a {captura['driver']}: {'sin diferencias' if not d else f'{len(d)} diferencias'}")
            for x in d:
                print(f'  ✗ {x}')
        sys.exit(0 if ok else 1)
    rclpy.init()
    n = Node('darsena_contrato', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
    contratos = [json.load(open(c, encoding='utf-8')) for c in a.contratos]
    topics = [t for c in contratos for t in c['topics']]

    # suscripciones desde el principio, con el tipo del contrato: así el topic aparece en el grafo con su tipo (y el
    # puente de Dársena, que aprende los hashes de tipo de lo que hay en el grafo, puede publicarlo)
    vistos = {}
    subs = []
    for t in topics:
        vistos[t['nombre']] = {'n': 0, 'primero': None, 'sellos': []}

        def cb(m, nombre=t['nombre']):
            v = vistos[nombre]
            v['n'] += 1
            if v['primero'] is None:
                v['primero'] = m
            # el sello de la cabecera; /clock (rosgraph_msgs/Clock) no tiene: su propio campo clock
            h = getattr(m, 'header', None) or (type('H', (), {'stamp': m.clock}) if hasattr(m, 'clock') else None)
            if h is not None:
                v['sellos'].append(h.stamp.sec + h.stamp.nanosec / 1e9)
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
        v['sellos'] = []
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
            # tasa con los sellos (tiempo de la fuente: simulado en Dársena), si el contrato la da
            st = sorted(v['sellos'])
            hz_sellos = (len(st) - 1) / (st[-1] - st[0]) if len(st) > 2 and st[-1] > st[0] else None
            if 'hz' in t:
                if hz_sellos is None:
                    errores.append(f"sin sellos para medir la tasa (el driver: {t['hz']} Hz)")
                elif abs(hz_sellos / t['hz'] - 1) > 0.2:
                    errores.append(f"{hz_sellos:.1f} Hz (el driver: {t['hz']} Hz, ±20 %)")
            if errores:
                ok = False
                lineas.append(f"  ✗ {t['nombre']}: " + '; '.join(errores))
            else:
                tasa = f", {hz_sellos:.1f} Hz" if hz_sellos else ''
                lineas.append(f"  ✓ {t['nombre']} {v['tipo']}" + (f" [{m.header.frame_id}]" if hasattr(m, 'header') else '') + f"{tasa} ({hz:.1f} Hz de pared){qos}")
        # use_sim_time de los nodos del contrato
        for nodo in c.get('nodos', []):
            cli = n.create_client(GetParameters, f"{nodo['nombre']}/get_parameters")
            if not cli.wait_for_service(timeout_sec=1.0):
                ok = False
                lineas.append(f"  ✗ nodo {nodo['nombre']}: no está")
                continue
            f = cli.call_async(GetParameters.Request(names=['use_sim_time']))
            rclpy.spin_until_future_complete(n, f, timeout_sec=2.0)
            real = bool(f.result().values[0].bool_value) if f.result() and f.result().values else None
            if real != nodo['use_sim_time']:
                ok = False
                lineas.append(f"  ✗ nodo {nodo['nombre']}: use_sim_time {real} (el contrato: {nodo['use_sim_time']})")
            else:
                lineas.append(f"  ✓ nodo {nodo['nombre']}: use_sim_time {real}")
        print(f"{'✓' if ok else '✗'} contrato de {c['driver']}")
        print('\n'.join(lineas))
        ok_total = ok_total and ok
    n.destroy_node()
    rclpy.shutdown()
    sys.exit(0 if ok_total else 1)


if __name__ == '__main__':
    main()
