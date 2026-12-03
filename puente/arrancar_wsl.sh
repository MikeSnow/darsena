#!/usr/bin/env bash
# Arranca el puente de Dársena en WSL:
#   1) router de ROS 2 (rmw_zenohd) en tcp/7447, el que usan todos los nodos ROS con rmw_zenoh
#   2) zenohd con el plugin remote-api: WebSocket en el puerto 10000 para el navegador, conectado al router ROS
# Los nodos ROS que lances después deben usar RMW_IMPLEMENTATION=rmw_zenoh_cpp (ver ejemplos/).
set -euo pipefail
DEST="$HOME/.local/darsena-zenoh"
WS_PORT="${DARSENA_WS_PORT:-10000}"
set +u; source /opt/ros/jazzy/setup.bash; set -u   # el setup de ROS usa variables sin definir
export RMW_IMPLEMENTATION=rmw_zenoh_cpp

if grep -qE "[:.]$WS_PORT([^0-9]|$)" <<<"$(ss -ltn 2>/dev/null)"; then   # sin tubería: con pipefail, grep -q cortaría a ss
  echo "El puente ya está en marcha (ws://localhost:$WS_PORT). Para pararlo: pkill -f zenohd"
  exit 0
fi

cleanup() { kill 0 2>/dev/null || true; }
trap cleanup EXIT INT TERM

echo "· router ROS 2 (rmw_zenohd) en tcp/localhost:7447"
ros2 run rmw_zenoh_cpp rmw_zenohd &
sleep 2

echo "· zenohd + remote-api en ws://localhost:$WS_PORT (conectado al router ROS)"
"$DEST/zenohd" --no-multicast-scouting \
  --listen tcp/127.0.0.1:7448 \
  --connect tcp/127.0.0.1:7447 \
  --plugin-search-dir "$DEST" \
  --cfg "plugins/remote_api/websocket_port:\"$WS_PORT\"" &

echo
echo "Puente listo. En Dársena pulsa «Conectar con zenohd» (ws://localhost:$WS_PORT)."
echo "Prueba en otra terminal WSL:"
echo "  source /opt/ros/jazzy/setup.bash && export RMW_IMPLEMENTATION=rmw_zenoh_cpp"
echo "  ros2 topic hz /clock    ·    ros2 run teleop_twist_keyboard teleop_twist_keyboard"
wait
