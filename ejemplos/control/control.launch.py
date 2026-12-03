"""ros2_control con el brazo de Dársena (hito 6): controller_manager a 500 Hz y topic_based_ros2_control.

Dársena publica /joint_states (modo sin interfaz con --js-hz 500) y aplica los /joint_commands que manda el
hardware «por topics». El joint_trajectory_controller de ros2_control ejecuta las trayectorias.

  source ~/darsena_ws/install/setup.bash   # topic_based_ros2_control (puente/instalar_wsl.sh, SOLO=control)
  ros2 launch ejemplos/control/control.launch.py
  DARSENA_MODELO=ur5e ros2 launch ejemplos/control/control.launch.py   # un modelo de la biblioteca (hito 12)
"""
import json
import os

from launch import LaunchDescription
from launch_ros.actions import Node

AQUI = os.path.dirname(os.path.abspath(__file__))
URDF = os.path.join(AQUI, '..', 'brazo', 'brazo.urdf')
MODELO = os.environ.get('DARSENA_MODELO', '')


def ficha() -> dict:
    with open(os.path.join(AQUI, '..', '..', 'modelos', MODELO, 'modelo.json'), encoding='utf-8') as f:
        return json.load(f)


ARTICULACIONES = ficha()['ros']['articulaciones'] if MODELO else ['art_1', 'art_2', 'art_3', 'art_4', 'art_5', 'art_6']


def cadena() -> str:
    """URDF mínimo de un modelo de la biblioteca: la cadena de sus articulaciones (a ros2_control le basta)."""
    links = ''.join(f'<link name="l{i}"/>' for i in range(len(ARTICULACIONES) + 1))
    juntas = ''.join(
        f'<joint name="{j}" type="revolute"><parent link="l{i}"/><child link="l{i + 1}"/><axis xyz="0 0 1"/>'
        f'<limit lower="-6.3" upper="6.3" effort="150" velocity="3.2"/></joint>' for i, j in enumerate(ARTICULACIONES))
    return f'<robot name="{MODELO}">{links}{juntas}</robot>'


def descripcion() -> str:
    """El URDF del brazo (el mismo que usa MoveIt) con su bloque <ros2_control> por topics."""
    if MODELO:
        urdf = cadena()
    else:
        with open(URDF, encoding='utf-8') as f:
            urdf = f.read()
    juntas = ''.join(
        f'<joint name="{j}"><command_interface name="position"/>'
        f'<state_interface name="position"><param name="initial_value">0.0</param></state_interface>'
        f'<state_interface name="velocity"/></joint>' for j in ARTICULACIONES)
    bloque = (
        '<ros2_control name="darsena" type="system"><hardware>'
        '<plugin>topic_based_ros2_control/TopicBasedSystem</plugin>'
        '<param name="joint_commands_topic">/joint_commands</param>'
        '<param name="joint_states_topic">/joint_states</param>'
        '<param name="trigger_joint_command_threshold">-1</param>'  # mandar siempre: Dársena cuenta los periodos
        f'</hardware>{juntas}</ros2_control>')
    return urdf.replace('</robot>', bloque + '</robot>')


def controladores() -> str:
    """controladores.yaml con las articulaciones del modelo (en un fichero temporal si no es el brazo de Dársena)."""
    base = os.path.join(AQUI, 'controladores.yaml')
    if not MODELO:
        return base
    with open(base, encoding='utf-8') as f:
        texto = f.read().replace('joints: [art_1, art_2, art_3, art_4, art_5, art_6]', f"joints: [{', '.join(ARTICULACIONES)}]")
    ruta = f'/tmp/darsena_controladores_{MODELO}.yaml'
    with open(ruta, 'w', encoding='utf-8') as f:
        f.write(texto)
    return ruta


def generate_launch_description():
    rd = {'robot_description': descripcion(), 'use_sim_time': True}
    return LaunchDescription([
        # en Jazzy el controller_manager lee el URDF del topic /robot_description, que publica este nodo
        Node(package='robot_state_publisher', executable='robot_state_publisher', output='screen', parameters=[rd]),
        Node(package='controller_manager', executable='ros2_control_node', output='screen',
             parameters=[controladores()],
             # su broadcaster no debe pisar el /joint_states de Dársena
             remappings=[('/joint_states', '/control/joint_states')]),
        Node(package='controller_manager', executable='spawner', output='screen',
             arguments=['brazo_controller', '--controller-manager', '/controller_manager']),
    ])
