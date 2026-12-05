"""Genera src/ros/definiciones.json: la definición «ros2msg» de cada tipo que publica Dársena, con sus dependencias,
como la escribe rosbag2 en los MCAP (Foxglove y `ros2 bag` la necesitan para descodificar el CDR).

  En WSL, con ROS 2 Jazzy:  python3 src/tools/definiciones_ros.py > src/ros/definiciones.json
"""
import json
import os
import re

COMPARTIDO = '/opt/ros/jazzy/share'
TIPOS = [
    'rosgraph_msgs/Clock', 'sensor_msgs/Imu', 'sensor_msgs/LaserScan', 'tf2_msgs/TFMessage', 'nav_msgs/Odometry',
    'geometry_msgs/Twist', 'geometry_msgs/TwistStamped', 'geometry_msgs/PointStamped', 'sensor_msgs/Image',
    'sensor_msgs/CameraInfo', 'sensor_msgs/NavSatFix', 'sensor_msgs/JointState', 'geometry_msgs/PoseStamped',
    'geometry_msgs/WrenchStamped', 'sensor_msgs/Range', 'std_msgs/Bool', 'std_msgs/UInt16', 'std_msgs/Float32',
    'trajectory_msgs/JointTrajectory', 'geometry_msgs/QuaternionStamped', 'geometry_msgs/Vector3Stamped',
    'geometry_msgs/Vector3', 'sensor_msgs/MagneticField', 'std_msgs/String', 'sensor_msgs/PointCloud2',
    'sensor_msgs/FluidPressure', 'sensor_msgs/Temperature',
]
PRIMITIVOS = {'bool', 'byte', 'char', 'float32', 'float64', 'int8', 'uint8', 'int16', 'uint16', 'int32', 'uint32',
              'int64', 'uint64', 'string', 'wstring'}


def leer(paquete, tipo):
    with open(os.path.join(COMPARTIDO, paquete, 'msg', f'{tipo}.msg'), encoding='utf-8') as f:
        return f.read()


def dependencias(paquete, texto):
    """Tipos compuestos que usa una definición, como «paquete/Tipo»."""
    out = []
    for linea in texto.splitlines():
        linea = linea.split('#', 1)[0].strip()
        if not linea:
            continue
        campo = linea.split()[0]
        if '=' in linea.split()[1] if len(linea.split()) > 1 else False:
            continue  # constante
        base = re.sub(r'\[.*\]$', '', campo)
        base = re.sub(r'<=\d+$', '', base)  # string<=N
        if base in PRIMITIVOS or base.startswith('string<=') or base.startswith('wstring<='):
            continue
        out.append(base if '/' in base else f'{paquete}/{base}')
    return out


def definicion(nombre):
    paquete, tipo = nombre.split('/')
    principal = leer(paquete, tipo)
    vistos, orden, pila = set(), [], dependencias(paquete, principal)
    while pila:
        d = pila.pop(0)
        if d in vistos:
            continue
        vistos.add(d)
        p, t = d.split('/')
        texto = leer(p, t)
        orden.append((d, texto))
        pila.extend(dependencias(p, texto))
    partes = [principal.rstrip('\n')]
    for d, texto in orden:
        partes.append('=' * 80 + f'\nMSG: {d}\n' + texto.rstrip('\n'))
    return '\n'.join(partes) + '\n'


print(json.dumps({f'{t.split("/")[0]}/msg/{t.split("/")[1]}': definicion(t) for t in TIPOS}, indent=1, ensure_ascii=False))
