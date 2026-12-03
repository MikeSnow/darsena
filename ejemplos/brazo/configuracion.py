"""Parámetros de MoveIt 2 para el brazo de Dársena, sin paquete de configuración: todo sale de los ficheros de
esta carpeta (brazo.urdf, brazo.srdf, config.yaml) más los valores por defecto de OMPL de moveit_configs_utils.
Lo usan moveit.launch.py (move_group) y coger.py (MoveItPy)."""
import os

import yaml
from ament_index_python.packages import get_package_share_directory

AQUI = os.path.dirname(os.path.abspath(__file__))


def _leer(nombre):
    with open(os.path.join(AQUI, nombre), encoding='utf-8') as f:
        return f.read()


def _urdf():
    """brazo.urdf, o el de DARSENA_URDF (p. ej. brazo_mallas.urdf, con las colisiones como mallas STL). Las mallas se
    buscan en ejemplos/brazo/mallas/: la ruta se resuelve aquí, para no guardar rutas de ningún ordenador."""
    texto = _leer(os.environ.get('DARSENA_URDF', 'brazo.urdf'))
    return texto.replace('package://darsena/mallas/', 'file://' + os.path.join(AQUI, 'mallas') + '/')


def parametros():
    cfg = yaml.safe_load(_leer('config.yaml'))
    ompl = yaml.safe_load(open(os.path.join(get_package_share_directory('moveit_configs_utils'), 'default_configs', 'ompl_planning.yaml')))
    return {
        'robot_description': _urdf(),
        'robot_description_semantic': _leer('brazo.srdf'),
        'robot_description_kinematics': cfg['kinematics'],
        'robot_description_planning': cfg['joint_limits'],
        'planning_pipelines': {'pipeline_names': ['ompl']},
        'default_planning_pipeline': 'ompl',
        'ompl': ompl,
        **cfg['controllers'],
        'moveit_manage_controllers': False,
        'trajectory_execution': {
            'allowed_execution_duration_scaling': 2.0,
            'allowed_goal_duration_margin': 2.0,
            'allowed_start_tolerance': 0.05,
        },
        'publish_robot_description_semantic': True,
        'use_sim_time': True,
    }


def moveit_py():
    """Parámetros extra que necesita MoveItPy (planificación desde Python)."""
    p = parametros()
    p.update({
        'planning_scene_monitor_options': {
            'name': 'planning_scene_monitor',
            'robot_description': 'robot_description',
            'joint_state_topic': '/joint_states',
            'attached_collision_object_topic': '/attached_collision_object',
            'publish_planning_scene_topic': '/moveit_cpp/publish_planning_scene',
            'monitored_planning_scene_topic': '/moveit_cpp/monitored_planning_scene',
            'wait_for_initial_state_timeout': 10.0,
        },
        'plan_request_params': {
            'planning_attempts': 3,
            'planning_pipeline': 'ompl',
            'max_velocity_scaling_factor': 0.5,
            'max_acceleration_scaling_factor': 0.5,
        },
    })
    return p
