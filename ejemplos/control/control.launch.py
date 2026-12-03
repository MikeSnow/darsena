"""ros2_control con el brazo de Dársena (hito 6): controller_manager a 500 Hz y topic_based_ros2_control.

Dársena publica /joint_states (modo sin interfaz con --js-hz 500) y aplica los /joint_commands que manda el
hardware «por topics». El joint_trajectory_controller de ros2_control ejecuta las trayectorias.

  source ~/darsena_ws/install/setup.bash   # topic_based_ros2_control (puente/instalar_wsl.sh, SOLO=control)
  ros2 launch ejemplos/control/control.launch.py
"""
import os

from launch import LaunchDescription
from launch_ros.actions import Node

AQUI = os.path.dirname(os.path.abspath(__file__))
URDF = os.path.join(AQUI, '..', 'brazo', 'brazo.urdf')
ARTICULACIONES = ['art_1', 'art_2', 'art_3', 'art_4', 'art_5', 'art_6']


def descripcion() -> str:
    """El URDF del brazo (el mismo que usa MoveIt) con su bloque <ros2_control> por topics."""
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


def generate_launch_description():
    rd = {'robot_description': descripcion(), 'use_sim_time': True}
    return LaunchDescription([
        # en Jazzy el controller_manager lee el URDF del topic /robot_description, que publica este nodo
        Node(package='robot_state_publisher', executable='robot_state_publisher', output='screen', parameters=[rd]),
        Node(package='controller_manager', executable='ros2_control_node', output='screen',
             parameters=[os.path.join(AQUI, 'controladores.yaml')],
             # su broadcaster no debe pisar el /joint_states de Dársena
             remappings=[('/joint_states', '/control/joint_states')]),
        Node(package='controller_manager', executable='spawner', output='screen',
             arguments=['brazo_controller', '--controller-manager', '/controller_manager']),
    ])
