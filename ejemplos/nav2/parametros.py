"""Genera los parámetros de Nav2 para cada vehículo de Dársena a partir de los de nav2_bringup.

  python3 parametros.py diferencial > /tmp/nav2_diferencial.yaml
  python3 parametros.py ackermann   > /tmp/nav2_ackermann.yaml
  python3 parametros.py turtlebot3  > /tmp/nav2_turtlebot3.yaml

- diferencial: los de serie (MPPI + NavFn).
- ackermann: no puede girar sobre sí mismo, así que planificador Smac Hybrid-A* (respeta el radio de giro
  mínimo: batalla 0,32 m y dirección máxima 0,45 rad → R ≈ 0,66 m) y controlador Regulated Pure Pursuit.
"""
import os
import sys

import yaml
from ament_index_python.packages import get_package_share_directory

vehiculo = sys.argv[1] if len(sys.argv) > 1 else 'diferencial'
base = os.path.join(get_package_share_directory('nav2_bringup'), 'params', 'nav2_params.yaml')
p = yaml.safe_load(open(base))


def ros(nodo):
    return p[nodo]['ros__parameters']


if vehiculo == 'ackermann':
    ros('planner_server')['GridBased'] = {
        'plugin': 'nav2_smac_planner::SmacPlannerHybrid',
        'motion_model_for_search': 'DUBIN',
        'minimum_turning_radius': 0.75,
        'angle_quantization_bins': 72,
        'analytic_expansion_ratio': 3.5,
        'analytic_expansion_max_length': 3.0,
        'tolerance': 0.25,
        'downsample_costmap': False,
        'allow_unknown': True,
        'max_planning_time': 3.0,
        'smooth_path': True,
    }
    ros('controller_server')['FollowPath'] = {
        'plugin': 'nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController',
        'desired_linear_vel': 0.5,
        'lookahead_dist': 0.7,
        'min_lookahead_dist': 0.4,
        'max_lookahead_dist': 1.2,
        'use_velocity_scaled_lookahead_dist': True,
        'use_rotate_to_heading': False,
        'allow_reversing': False,
        'use_regulated_linear_velocity_scaling': True,
        'regulated_linear_scaling_min_radius': 0.9,
        'use_collision_detection': True,
        'max_allowed_time_to_collision_up_to_carrot': 1.0,
    }
    ros('controller_server')['general_goal_checker']['xy_goal_tolerance'] = 0.3
    ros('controller_server')['general_goal_checker']['yaw_goal_tolerance'] = 3.14
    for cm in ('local_costmap', 'global_costmap'):
        p[cm][cm]['ros__parameters']['robot_radius'] = 0.3

if vehiculo == 'turtlebot3':
    # TurtleBot3 Burger: 10,5 cm de radio y 0,22 m/s (los de su configuración de Nav2 en turtlebot3_navigation2)
    for cm in ('local_costmap', 'global_costmap'):
        p[cm][cm]['ros__parameters']['robot_radius'] = 0.12
    fp = ros('controller_server')['FollowPath']
    if 'vx_max' in fp:
        fp['vx_max'], fp['vx_min'], fp['wz_max'] = 0.22, -0.22, 2.0
    vs = ros('velocity_smoother')
    vs['max_velocity'], vs['min_velocity'] = [0.22, 0.0, 2.0], [-0.22, 0.0, -2.0]

yaml.safe_dump(p, sys.stdout, sort_keys=False)
