#!/usr/bin/env bash
# Hito 16, entorno:=real contra el URSim sin encender el robot simulado: el driver oficial (ur_robot_driver) conecta
# por RTDE, publica /joint_states, activa los controladores y MoveIt planifica las posturas de mover.py sin ejecutarlas.
# Para moverlo de verdad hay que encenderlo y soltar los frenos: ursim.sh (lo lanza el usuario).
#   bash ejemplos/ur5e/ursim_conexion.sh
set -eo pipefail
cd "$(dirname "$0")/../.."
set +u
source /opt/ros/jazzy/setup.bash
set -u
docker rm -f ursim >/dev/null 2>&1 || true
docker run -d --name ursim --net host -e ROBOT_MODEL=UR5 universalrobots/ursim_e-series >/dev/null
trap 'jobs -p | xargs -r kill 2>/dev/null || true; docker rm -f ursim >/dev/null 2>&1 || true' EXIT
echo "· URSim arrancando (sin encender)…"
for _ in $(seq 1 90); do (echo robotmode; sleep 1) | timeout 4 nc 127.0.0.1 29999 2>/dev/null | grep -q Robotmode && break; sleep 2; done
echo "· $( (echo robotmode; sleep 1) | timeout 4 nc 127.0.0.1 29999 2>/dev/null | tail -1)"
ros2 launch ejemplos/ur5e/moveit.launch.py entorno:=real robot_ip:=127.0.0.1 > /tmp/darsena_ursim.log 2>&1 &
for _ in $(seq 1 120); do grep -q "You can start planning now" /tmp/darsena_ursim.log 2>/dev/null && break; sleep 1; done
sleep 3
echo "· controladores:"
ros2 control list_controllers 2>/dev/null | sed 's/^/    /'
RES=0
python3 ejemplos/ur5e/mover.py --real --solo-planificar || RES=$?
grep -E "Robot connected|Connected to|RTDE|ERROR" /tmp/darsena_ursim.log | head -5 | sed 's/^/    log: /' || true
exit $RES
