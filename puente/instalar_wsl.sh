#!/usr/bin/env bash
# Instala en WSL (Ubuntu 24.04) lo necesario para el puente de Dársena con ROS 2 Jazzy:
#   - ROS 2 Jazzy (base) + rmw_zenoh_cpp (ROS 2 sobre Zenoh, sin DDS)
#   - zenohd + plugin remote-api de la MISMA versión que el cliente del navegador (@eclipse-zenoh/zenoh-ts)
# Ejecútalo tú (pide la contraseña de sudo):   wsl -d Ubuntu-24.04 -- bash puente/instalar_wsl.sh
set -euo pipefail
ZENOH_VERSION="${ZENOH_VERSION:-1.10.2}"   # debe coincidir con la versión de @eclipse-zenoh/zenoh-ts (package.json)

echo "· repositorios de ROS 2"
sudo apt-get update -q
sudo apt-get install -y -q software-properties-common curl gnupg lsb-release unzip
sudo add-apt-repository -y universe
if [ ! -f /usr/share/keyrings/ros-archive-keyring.gpg ]; then
  sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg
fi
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo "$UBUNTU_CODENAME") main" |
  sudo tee /etc/apt/sources.list.d/ros2.list >/dev/null
sudo apt-get update -q

echo "· ROS 2 Jazzy + rmw_zenoh + herramientas de ejemplo"
sudo apt-get install -y -q ros-jazzy-ros-base ros-jazzy-rmw-zenoh-cpp ros-jazzy-teleop-twist-keyboard ros-jazzy-tf2-tools

echo "· zenohd $ZENOH_VERSION con el plugin remote-api (WebSocket para el navegador)"
DEST="$HOME/.local/darsena-zenoh"
mkdir -p "$DEST"
cd "$DEST"
# zenohd está en eclipse-zenoh/zenoh; el plugin remote-api se publica en las Releases de eclipse-zenoh/zenoh-ts
for pkg in zenoh zenoh-ts; do
  url="https://github.com/eclipse-zenoh/$pkg/releases/download/$ZENOH_VERSION/$pkg-$ZENOH_VERSION-x86_64-unknown-linux-gnu-standalone.zip"
  echo "  $url"
  curl -fsSL "$url" -o "$pkg.zip" && unzip -o -q "$pkg.zip" && rm "$pkg.zip"
done
ls -la "$DEST"
echo "Listo. Arranca el puente desde Windows con puente\\arrancar.cmd"
