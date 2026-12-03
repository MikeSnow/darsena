#!/usr/bin/env bash
# Hito 2: Nav2 + slam_toolbox sobre un vehículo de Dársena (con el puente en marcha y Dársena conectada,
# en el navegador o con `npm run headless -- --escena <vehículo>`).
#   bash ejemplos/nav2/lanzar.sh [diferencial|ackermann|turtlebot3] [sim|real]      y, en otra terminal:   python3 ejemplos/nav2/ir_a.py 2.0 -1.0
# El segundo argumento (hito 16): «sim» (por defecto) usa el reloj de Dársena; «real», el del sistema (el robot).
set -eo pipefail
cd "$(dirname "$0")"
VEHICULO="${1:-diferencial}"
ENTORNO="${2:-sim}"
case "$ENTORNO" in sim) SIM_TIME=true ;; real) SIM_TIME=false ;; *) echo "entorno: sim o real"; exit 2 ;; esac
source /opt/ros/jazzy/setup.bash
export RMW_IMPLEMENTATION=rmw_zenoh_cpp

PARAMS="/tmp/nav2_${VEHICULO}.yaml"
python3 parametros.py "$VEHICULO" > "$PARAMS"
echo "· parámetros de Nav2 para $VEHICULO en $PARAMS"

trap 'kill 0 2>/dev/null || true' EXIT INT TERM
ros2 launch slam_toolbox online_async_launch.py slam_params_file:="$PWD/slam.yaml" use_sim_time:=$SIM_TIME &
ros2 launch nav2_bringup navigation_launch.py use_sim_time:=$SIM_TIME autostart:=true params_file:="$PARAMS" &
wait
