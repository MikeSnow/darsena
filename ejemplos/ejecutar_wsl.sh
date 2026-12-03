#!/usr/bin/env bash
# Parte ROS de cada ejemplo (la llama ejecutar.cmd desde Windows). Espera al puente y a Dársena y lanza el ejemplo.
set -eo pipefail
cd "$(dirname "$0")/.."
EJEMPLO="${1:?uso: ejecutar_wsl.sh <imu|eco|nav2|nav2-ackermann|brazo|brazo-mallas|acople|acople-orbita|acople-real|acople-fallo|dos-cazas|control|ur5e|sensores|nav2-recarga|cubesat|servicio|ur5e-pick|ur5e-mover|crazyflie|pausa-nav2|pausa-moveit|autodescripcion|espejo|go2|turtlebot3|estacion|inspeccion|paridad|lazo-1khz>}"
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
# y los nodos de Nav2 y SLAM que hayan sobrevivido (ros2 launch no siempre se lleva a sus hijos): dos Nav2 a la vez
# se pisan el mapa y el planificador deja de encontrar caminos
NAV2_PROCS='/opt/ros/jazzy/lib/(nav2_|slam_toolbox|opennav_)'
limpiar_nav2() {
  pkill -f "$NAV2_PROCS" 2>/dev/null || true
  # los nodos de ROS tardan en cerrar con SIGTERM: hasta 5 s y, si quedan, SIGKILL
  for _ in 1 2 3 4 5 6 7 8 9 10; do pgrep -f "$NAV2_PROCS" >/dev/null || return 0; sleep 0.5; done
  pkill -9 -f "$NAV2_PROCS" 2>/dev/null || true
}
trap 'jobs -p | xargs -r kill 2>/dev/null || true; limpiar_nav2' EXIT INT TERM
limpiar_nav2
RES=0
case "$EJEMPLO" in
  imu) timeout -k 5 30 python3 ejemplos/sesgo_imu.py || true ;; # rclpy no siempre atiende SIGTERM: a los 5 s, SIGKILL
  eco) python3 ejemplos/eco.py ;;
  nav2 | nav2-ackermann)
    VEH=diferencial
    [ "$EJEMPLO" = nav2-ackermann ] && VEH=ackermann
    # en su propio grupo de procesos: lanzar.sh hace «kill 0» al salir y si no se llevaría por delante a este script
    setsid bash ejemplos/nav2/lanzar.sh "$VEH" > /tmp/darsena_nav2.log 2>&1 &
    until grep -q "Managed nodes are active" /tmp/darsena_nav2.log 2>/dev/null; do sleep 1; done
    python3 ejemplos/nav2/ir_a.py 2.2 1.5 || RES=$?
    ;;
  cubesat) python3 ejemplos/cubesat/control.py --hasta 11400 || RES=$? ;;
  servicio) python3 ejemplos/servicio/capturar.py || RES=$? ;;
  crazyflie) python3 ejemplos/crazyflie/puntos.py || RES=$? ;;
  pausa-nav2)
    # hito 17: pausa y paso a paso desde ROS con Nav2 navegando
    setsid bash ejemplos/nav2/lanzar.sh diferencial > /tmp/darsena_nav2.log 2>&1 &
    until grep -q "Managed nodes are active" /tmp/darsena_nav2.log 2>/dev/null; do sleep 1; done
    python3 ejemplos/servicios/pausa_paso.py --a-los 3 --pausa 6 --pasos 50 &
    PAUSA=$!
    python3 ejemplos/nav2/ir_a.py 2.2 1.5 || RES=$?
    wait $PAUSA || RES=$?
    ;;
  pausa-moveit)
    # hito 17: pausa y paso a paso desde ROS con MoveIt moviendo el UR5e
    set +u
    source "$HOME/darsena_ws/install/setup.bash"
    set -u
    ros2 launch ejemplos/ur5e/moveit.launch.py entorno:=sim > /tmp/darsena_ur5e.log 2>&1 &
    until grep -q "You can start planning now" /tmp/darsena_ur5e.log 2>/dev/null; do sleep 1; done
    python3 ejemplos/servicios/pausa_paso.py --a-los 4 --pausa 6 --pasos 50 &
    PAUSA=$!
    python3 ejemplos/ur5e/mover.py || RES=$?
    wait $PAUSA || RES=$?
    ;;
  go2) python3 ejemplos/go2/andar.py || RES=$? ;;
  inspeccion) python3 ejemplos/rpo/inspeccion.py --hasta 6200 || RES=$? ;;
  turtlebot3)
    # hito 13: TurtleBot3 Burger (URDF oficial) con Nav2 y SLAM en el almacén; meta al otro lado de las estanterías
    setsid bash ejemplos/nav2/lanzar.sh turtlebot3 > /tmp/darsena_nav2.log 2>&1 &
    until grep -q "Managed nodes are active" /tmp/darsena_nav2.log 2>/dev/null; do sleep 1; done
    python3 ejemplos/nav2/ir_a.py 2.6 0.6 4.8 -0.2 5.6 -2.3 || RES=$?
    ;;
  ur5e-pick | ur5e-mover)
    # hito 13: UR5e + Robotiq con MoveIt 2 (configuración de ur_moveit_config) y ros2_control (darsena_hardware,
    # hito 16); ur5e-mover: el mismo launch y el script que también vale con el URSim (ejemplos/ur5e/ursim.sh)
    set +u
    source "$HOME/darsena_ws/install/setup.bash"
    set -u
    ros2 launch ejemplos/ur5e/moveit.launch.py entorno:=sim > /tmp/darsena_ur5e.log 2>&1 &
    until grep -q "You can start planning now" /tmp/darsena_ur5e.log 2>/dev/null; do sleep 1; done
    if [ "$EJEMPLO" = ur5e-pick ]; then python3 ejemplos/ur5e/pick_place.py || RES=$?; else python3 ejemplos/ur5e/mover.py || RES=$?; fi
    ;;
  nav2-recarga)
    # hito 14: Nav2 navegando mientras se cambia el escenario y Dársena lo recarga en caliente
    setsid bash ejemplos/nav2/lanzar.sh diferencial > /tmp/darsena_nav2.log 2>&1 &
    until grep -q "Managed nodes are active" /tmp/darsena_nav2.log 2>/dev/null; do sleep 1; done
    python3 ejemplos/nav2/recarga.py bench/.recarga-nav2.json --a-los 5 --durante 30 &
    RECARGA=$!
    python3 ejemplos/nav2/ir_a.py 2.2 1.5 || RES=$?
    wait $RECARGA || RES=$?
    for nodo in bt_navigator controller_server planner_server; do
      ros2 node list | grep -q "/$nodo" && echo "✓ $nodo sigue vivo" || { echo "✗ $nodo se ha caído"; RES=1; }
    done
    ;;
  brazo | brazo-mallas)
    # brazo-mallas: MoveIt con el URDF cuyas colisiones son mallas STL (las mismas que usa Dársena)
    [ "$EJEMPLO" = brazo-mallas ] && export DARSENA_URDF=brazo_mallas.urdf
    ros2 launch ejemplos/brazo/moveit.launch.py > /tmp/darsena_moveit.log 2>&1 &
    until grep -q "relevo listo" /tmp/darsena_moveit.log 2>/dev/null && grep -q "You can start planning now" /tmp/darsena_moveit.log; do sleep 1; done
    python3 ejemplos/brazo/coger.py || RES=$?
    ;;
  acople | acople-orbita | acople-real | estacion) python3 ejemplos/rpo/acoplar.py || RES=$? ;;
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
  espejo)
    # hito 17: el gemelo (otro proceso, /gemelo/…) sigue al «robot» mientras acoplar.py lo lleva al objetivo
    python3 ejemplos/rpo/espejo.py --segundos 40 &
    ESPEJO=$!
    sleep 2
    timeout 40 python3 ejemplos/rpo/acoplar.py || true
    wait $ESPEJO || RES=$?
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
  autodescripcion)
    # hito 17: el contrato que Dársena genera de sus fichas (npm run modelo -- describir), comprobado contra el grafo vivo
    python3 ejemplos/contrato/comprobar.py bench/.autodescripcion.json --segundos 6 || RES=$?
    ;;
  paridad)
    # hito 16: se captura el grafo de la simulación (como se capturaría el del robot real) y se compara, sin ROS,
    # con los contratos de los drivers: qué cambia de uno a otro
    python3 ejemplos/contrato/comprobar.py contratos/ouster-ros-os1.json contratos/ublox_dgnss-f9p.json >/dev/null || true
    python3 ejemplos/contrato/capturar.py /tmp/darsena_captura.json --prefijo / --segundos 6 --driver "Dársena (mástil de sensores)"
    python3 ejemplos/contrato/comprobar.py contratos/ouster-ros-os1.json contratos/ublox_dgnss-f9p.json --captura /tmp/darsena_captura.json || RES=$?
    ;;
  *) echo "ejemplo desconocido: $EJEMPLO"; exit 2 ;;
esac
exit $RES
