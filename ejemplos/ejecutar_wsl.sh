#!/usr/bin/env bash
# Parte ROS de cada ejemplo (la llama ejecutar.cmd desde Windows). Espera al puente y a Dársena y lanza el ejemplo.
set -eo pipefail
cd "$(dirname "$0")/.."
EJEMPLO="${1:?uso: ejecutar_wsl.sh <imu|eco|nav2|nav2-ackermann|brazo|brazo-mallas|acople|acople-orbita|acople-real|acople-fallo|dos-cazas|control|ur5e|sensores|lazo-1khz>}"
set +u
source /opt/ros/jazzy/setup.bash
set -u
export RMW_IMPLEMENTATION=rmw_zenoh_cpp

echo "· esperando al puente (ws://localhost:10000) y a Dársena…"
for _ in $(seq 1 90); do
  if grep -qE "[:.]10000([^0-9]|$)" <<<"$(ss -ltn 2>/dev/null)" && ros2 node list 2>/dev/null | grep -q darsena; then break; fi
  sleep 1
done
ros2 node list 2>/dev/null | grep -q darsena || { echo "✗ Dársena no aparece en ROS: ¿ha arrancado el modo sin interfaz?"; exit 1; }
echo "· Dársena conectada"

# al salir, parar solo lo que se lanzó en segundo plano (no el propio script: el código de salida es el del ejemplo)
trap 'jobs -p | xargs -r kill 2>/dev/null || true' EXIT INT TERM
RES=0
case "$EJEMPLO" in
  imu) timeout -k 5 30 python3 ejemplos/sesgo_imu.py || true ;; # rclpy no siempre atiende SIGTERM: a los 5 s, SIGKILL
  eco) python3 ejemplos/eco.py ;;
  nav2 | nav2-ackermann)
    VEH=diferencial
    [ "$EJEMPLO" = nav2-ackermann ] && VEH=ackermann
    bash ejemplos/nav2/lanzar.sh "$VEH" > /tmp/darsena_nav2.log 2>&1 &
    until grep -q "Managed nodes are active" /tmp/darsena_nav2.log 2>/dev/null; do sleep 1; done
    python3 ejemplos/nav2/ir_a.py 2.2 1.5 || RES=$?
    ;;
  brazo | brazo-mallas)
    # brazo-mallas: MoveIt con el URDF cuyas colisiones son mallas STL (las mismas que usa Dársena)
    [ "$EJEMPLO" = brazo-mallas ] && export DARSENA_URDF=brazo_mallas.urdf
    ros2 launch ejemplos/brazo/moveit.launch.py > /tmp/darsena_moveit.log 2>&1 &
    until grep -q "relevo listo" /tmp/darsena_moveit.log 2>/dev/null && grep -q "You can start planning now" /tmp/darsena_moveit.log; do sleep 1; done
    python3 ejemplos/brazo/coger.py || RES=$?
    ;;
  acople | acople-orbita | acople-real) python3 ejemplos/rpo/acoplar.py || RES=$? ;;
  dos-cazas)
    # un guiado por caza, cada uno en su espacio de nombres; los dos deben acoplar
    python3 ejemplos/rpo/acoplar.py 240 --ros-args -r __ns:=/a > /tmp/darsena_a.log 2>&1 &
    A=$!
    python3 ejemplos/rpo/acoplar.py 240 --ros-args -r __ns:=/b > /tmp/darsena_b.log 2>&1 &
    B=$!
    wait $A || RES=1
    wait $B || RES=1
    echo "a: $(tail -1 /tmp/darsena_a.log)"
    echo "b: $(tail -1 /tmp/darsena_b.log)"
    ;;
  acople-fallo) python3 ejemplos/rpo/acoplar_fdir.py "en 12 valvula 5 abierta" || RES=$? ;;
  control | ur5e)
    # ur5e: el mismo ros2_control con el UR5e de la biblioteca (hito 12), con los nombres de articulación de UR
    [ "$EJEMPLO" = ur5e ] && export DARSENA_MODELO=ur5e
    # topic_based_ros2_control se compila aparte (puente/instalar_wsl.sh, SOLO=control)
    set +u
    source "$HOME/darsena_ws/install/setup.bash"
    set -u
    ros2 launch ejemplos/control/control.launch.py > /tmp/darsena_control.log 2>&1 &
    python3 ejemplos/control/mover.py || RES=$?
    ;;
  lazo-1khz)
    # controlador en C++ (darsena_lazo): rclpy a 1 kHz tiene colas de ~10 ms por sí solo
    set +u
    source "$HOME/darsena_ws/install/setup.bash"
    set -u
    timeout -k 5 80 ros2 run darsena_lazo lazo 62 || RES=$?
    ;;
  sensores)
    # hito 15: los sensores del catálogo del mástil cumplen el contrato de sus drivers (ouster-ros, ublox_dgnss)
    python3 ejemplos/contrato/comprobar.py contratos/ouster-ros-os1.json contratos/ublox_dgnss-f9p.json || RES=$?
    ;;
  *) echo "ejemplo desconocido: $EJEMPLO"; exit 2 ;;
esac
exit $RES
