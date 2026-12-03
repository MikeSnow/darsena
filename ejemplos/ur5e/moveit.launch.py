"""UR5e con Robotiq (hitos 13 y 16): ros2_control, MoveIt 2 con la configuración oficial de ur_moveit_config (SRDF,
cinemática, límites, OMPL y Pilz) y robot_state_publisher. Un solo argumento cambia de la simulación al robot:

  ros2 launch ejemplos/ur5e/moveit.launch.py                                # entorno:=sim (Dársena)
  ros2 launch ejemplos/ur5e/moveit.launch.py entorno:=real robot_ip:=…      # el UR (o el URSim) con ur_robot_driver

En sim el ros2_control es darsena_hardware (Dársena publica /joint_states); en real, el de ur_robot_driver y el de la
pinza, y un joint_state_broadcaster. Los controladores (controladores.yaml), la configuración de MoveIt y los
scripts (pick_place.py) son los mismos.
"""
import os

import xacro
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

AQUI = os.path.dirname(os.path.abspath(__file__))
UR_MOVEIT = get_package_share_directory('ur_moveit_config')


def yaml_de(ruta):
    with open(ruta, encoding='utf-8') as f:
        return yaml.safe_load(f)


def descripcion(entorno, robot_ip, pinza_simulada):
    return xacro.process_file(os.path.join(AQUI, 'ur5e_robotiq.urdf.xacro'), mappings={
        'entorno': entorno, 'robot_ip': robot_ip, 'pinza_simulada': pinza_simulada}).toxml()


def semantica(urdf):
    """SRDF de UR (grupo ur_manipulator) más las colisiones que no hay que comprobar dentro de la pinza."""
    srdf = xacro.process_file(os.path.join(get_package_share_directory('ur_moveit_config'), 'srdf', 'ur.srdf.xacro'), mappings={'name': 'ur'}).toxml()
    import re
    pinza = [n for n in re.findall(r'<link name="([^"]+)"', urdf) if 'robotiq' in n]
    vecinos = pinza + ['wrist_3_link', 'wrist_2_link', 'tool0', 'flange']
    pares = {(a, b) for a in pinza for b in vecinos if a != b}
    extra = ''.join(f'<disable_collisions link1="{a}" link2="{b}" reason="Pinza"/>' for a, b in sorted(pares))
    return srdf.replace('</robot>', extra + '</robot>')


def nodos(contexto):
    entorno = LaunchConfiguration('entorno').perform(contexto)
    if entorno not in ('sim', 'real'):
        raise RuntimeError(f'entorno:={entorno}: sim o real')
    urdf = descripcion(entorno, LaunchConfiguration('robot_ip').perform(contexto), LaunchConfiguration('pinza_simulada').perform(contexto))
    rd = {'robot_description': urdf, 'use_sim_time': entorno == 'sim'}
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
    sim = entorno == 'sim'
    controladores = ['scaled_joint_trajectory_controller', 'robotiq_gripper_controller'] + ([] if sim else ['joint_state_broadcaster'])
    return [
        Node(package='robot_state_publisher', executable='robot_state_publisher', output='screen', parameters=[rd]),
        # en sim, /joint_states los publica Dársena (el broadcaster del controller_manager no debe pisarlos)
        Node(package='controller_manager', executable='ros2_control_node', output='screen',
             parameters=[os.path.join(AQUI, 'controladores.yaml'), {'use_sim_time': sim}],
             remappings=[('/joint_states', '/control/joint_states')] if sim else []),
        Node(package='controller_manager', executable='spawner', output='screen',
             arguments=controladores + ['--controller-manager', '/controller_manager']),
        Node(package='moveit_ros_move_group', executable='move_group', output='screen', parameters=[mg]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('entorno', default_value='sim', description='sim (Dársena) o real (ur_robot_driver)'),
        DeclareLaunchArgument('robot_ip', default_value='127.0.0.1', description='IP del UR (o del URSim) en entorno:=real'),
        DeclareLaunchArgument('pinza_simulada', default_value='true', description='en real: pinza simulada (el URSim no la tiene)'),
        OpaqueFunction(function=nodos),
    ])
