#!/usr/bin/env bash
# El mismo ejemplo del UR5e contra el URSim oficial de UR en Docker (hito 16), sin cambios de código: solo
# entorno:=real. Enciende el robot simulado y suelta sus frenos por el dashboard:
#   bash ejemplos/ur5e/ursim.sh
# Usa la imagen universalrobots/ursim_e-series (unos 3 GB), con la red del anfitrión: el driver habla con él en
# 127.0.0.1 (y él con el driver por los puertos 50001–50004). La consola de PolyScope queda en http://localhost:6080.
set -eo pipefail
cd "$(dirname "$0")/../.."
set +u
source /opt/ros/jazzy/setup.bash
set -u
docker rm -f ursim >/dev/null 2>&1 || true
docker run -d --name ursim --net host -e ROBOT_MODEL=UR5 universalrobots/ursim_e-series >/dev/null
echo "· URSim arrancando…"
# el dashboard no cierra la conexión: timeout la corta (código 124, que no es un error)
dash() { { (echo "$1"; sleep 1) | timeout 4 nc 127.0.0.1 29999 2>/dev/null || true; } | tail -1; }
esperar_modo() { for _ in $(seq 1 60); do dash robotmode | grep -q "$1" && return 0; sleep 1; done; echo "✗ el robot no llega a $1: $(dash robotmode)"; exit 1; }
for _ in $(seq 1 90); do dash robotmode | grep -q Robotmode && break; sleep 2; done
echo "· $(dash "power on")"
esperar_modo IDLE
echo "· $(dash "brake release")"
esperar_modo RUNNING
echo "· $(dash robotmode)"
trap 'jobs -p | xargs -r kill 2>/dev/null || true; docker rm -f ursim >/dev/null 2>&1 || true' EXIT
ros2 launch ejemplos/ur5e/moveit.launch.py entorno:=real robot_ip:=127.0.0.1 > /tmp/darsena_ursim.log 2>&1 &
until grep -q "You can start planning now" /tmp/darsena_ursim.log 2>/dev/null; do sleep 1; done
python3 ejemplos/ur5e/mover.py --real
