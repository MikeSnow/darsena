#!/usr/bin/env bash
# Parte ROS de cada ejemplo (la llama ejecutar.cmd desde Windows). Espera al puente y a Dársena y lanza el ejemplo.
set -eo pipefail
cd "$(dirname "$0")/.."
EJEMPLO="${1:?uso: ejecutar_wsl.sh <imu|eco|nav2|nav2-ackermann|brazo|acople|acople-orbita>}"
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
  brazo)
    ros2 launch ejemplos/brazo/moveit.launch.py > /tmp/darsena_moveit.log 2>&1 &
    until grep -q "relevo listo" /tmp/darsena_moveit.log 2>/dev/null && grep -q "You can start planning now" /tmp/darsena_moveit.log; do sleep 1; done
    python3 ejemplos/brazo/coger.py || RES=$?
    ;;
  acople | acople-orbita) python3 ejemplos/rpo/acoplar.py || RES=$? ;;
  *) echo "ejemplo desconocido: $EJEMPLO"; exit 2 ;;
esac
exit $RES
