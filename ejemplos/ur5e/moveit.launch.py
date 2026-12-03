"""UR5e con Robotiq en Dársena (hito 13): ros2_control (topic_based_ros2_control, 500 Hz), MoveIt 2 con la
configuración oficial de ur_moveit_config (SRDF, cinemática, límites, OMPL y Pilz) y robot_state_publisher.

  source ~/darsena_ws/install/setup.bash     # topic_based_ros2_control
  ros2 launch ejemplos/ur5e/moveit.launch.py

Con el robot real se cambia el bloque de ros2_control (ur_robot_driver y el driver de la pinza) y nada más: los
nombres de los controladores, de las articulaciones y de las acciones son los mismos.
"""
import os

import xacro
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

AQUI = os.path.dirname(os.path.abspath(__file__))
UR_MOVEIT = get_package_share_directory('ur_moveit_config')
BRAZO = ['shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint', 'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint']
PINZA = 'robotiq_85_left_knuckle_joint'


def yaml_de(ruta):
    with open(ruta, encoding='utf-8') as f:
        return yaml.safe_load(f)


def descripcion():
    urdf = xacro.process_file(os.path.join(AQUI, 'ur5e_robotiq.urdf.xacro')).toxml()
    juntas = ''.join(
        f'<joint name="{j}"><command_interface name="position"/>'
        f'<state_interface name="position"/><state_interface name="velocity"/></joint>' for j in BRAZO + [PINZA])
    bloque = (
        '<ros2_control name="darsena" type="system"><hardware>'
        '<plugin>topic_based_ros2_control/TopicBasedSystem</plugin>'
        '<param name="joint_commands_topic">/joint_commands</param>'
        '<param name="joint_states_topic">/joint_states</param>'
        '<param name="trigger_joint_command_threshold">-1</param>'
        f'</hardware>{juntas}</ros2_control>')
    return urdf.replace('</robot>', bloque + '</robot>')


def semantica(urdf):
    """SRDF de UR (grupo ur_manipulator) más las colisiones que no hay que comprobar dentro de la pinza."""
    srdf = xacro.process_file(os.path.join(get_package_share_directory('ur_moveit_config'), 'srdf', 'ur.srdf.xacro'), mappings={'name': 'ur'}).toxml()
    import re
    pinza = [n for n in re.findall(r'<link name="([^"]+)"', urdf) if 'robotiq' in n]
    vecinos = pinza + ['wrist_3_link', 'wrist_2_link', 'tool0', 'flange']
    pares = {(a, b) for a in pinza for b in vecinos if a != b}
    extra = ''.join(f'<disable_collisions link1="{a}" link2="{b}" reason="Pinza"/>' for a, b in sorted(pares))
    return srdf.replace('</robot>', extra + '</robot>')


def generate_launch_description():
    urdf = descripcion()
    rd = {'robot_description': urdf, 'use_sim_time': True}
    ompl = yaml_de(os.path.join(UR_MOVEIT, 'config', 'ompl_planning.yaml'))
    pilz = yaml_de(os.path.join(UR_MOVEIT, 'config', 'pilz_industrial_motion_planner_planning.yaml'))
    mg = {
        **rd,
        'robot_description_semantic': semantica(urdf),
        'robot_description_kinematics': yaml_de(os.path.join(UR_MOVEIT, 'config', 'kinematics.yaml')),
        'robot_description_planning': {**yaml_de(os.path.join(UR_MOVEIT, 'config', 'joint_limits.yaml')), **yaml_de(os.path.join(UR_MOVEIT, 'config', 'pilz_cartesian_limits.yaml'))},
        'planning_pipelines': {'pipeline_names': ['ompl', 'pilz_industrial_motion_planner']},
        'default_planning_pipeline': 'ompl',
        'ompl': ompl,
        'pilz_industrial_motion_planner': pilz,
        **yaml_de(os.path.join(UR_MOVEIT, 'config', 'moveit_controllers.yaml')),
        'moveit_manage_controllers': False,
        'publish_robot_description_semantic': True,
    }
    return LaunchDescription([
        Node(package='robot_state_publisher', executable='robot_state_publisher', output='screen', parameters=[rd]),
        Node(package='controller_manager', executable='ros2_control_node', output='screen',
             parameters=[os.path.join(AQUI, 'controladores.yaml')],
             remappings=[('/joint_states', '/control/joint_states')]),
        Node(package='controller_manager', executable='spawner', output='screen',
             arguments=['scaled_joint_trajectory_controller', 'robotiq_gripper_controller', '--controller-manager', '/controller_manager']),
        Node(package='moveit_ros_move_group', executable='move_group', output='screen', parameters=[mg]),
    ])
