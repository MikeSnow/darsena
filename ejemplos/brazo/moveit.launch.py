"""MoveIt 2 (move_group) + robot_state_publisher + relevo de trayectorias para el brazo de Dársena.

  ros2 launch ejemplos/brazo/moveit.launch.py
"""
import os
import sys

from launch import LaunchDescription
from launch_ros.actions import Node

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from configuracion import AQUI, parametros  # noqa: E402


def generate_launch_description():
    p = parametros()
    return LaunchDescription([
        Node(package='robot_state_publisher', executable='robot_state_publisher', output='screen',
             parameters=[{'robot_description': p['robot_description'], 'use_sim_time': True}]),
        Node(package='moveit_ros_move_group', executable='move_group', output='screen', parameters=[p]),
        Node(executable=sys.executable, arguments=[os.path.join(AQUI, 'relevo.py')], output='screen', name='darsena_relevo'),
    ])
