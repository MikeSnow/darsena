#!/usr/bin/env bash
# Hito 2: Nav2 + slam_toolbox sobre el robot diferencial de Dársena (con el puente en marcha y Dársena conectada,
# en el navegador o con `npm run headless`).
#   bash ejemplos/nav2/lanzar.sh        y, en otra terminal:   python3 ejemplos/nav2/ir_a.py 2.0 -1.0
set -eo pipefail
cd "$(dirname "$0")"
source /opt/ros/jazzy/setup.bash
export RMW_IMPLEMENTATION=rmw_zenoh_cpp

trap 'kill 0 2>/dev/null || true' EXIT INT TERM
ros2 launch slam_toolbox online_async_launch.py slam_params_file:="$PWD/slam.yaml" use_sim_time:=true &
ros2 launch nav2_bringup navigation_launch.py use_sim_time:=true autostart:=true &
wait
