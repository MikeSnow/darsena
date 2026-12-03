#!/usr/bin/env bash
# Instala en WSL (Ubuntu 24.04) lo necesario para el puente de Dársena con ROS 2 Jazzy:
#   - ROS 2 Jazzy (base) + rmw_zenoh_cpp (ROS 2 sobre Zenoh, sin DDS)
#   - zenohd + plugin remote-api de la MISMA versión que el cliente del navegador (@eclipse-zenoh/zenoh-ts)
# Dos partes, para no necesitar la contraseña de sudo:
#   ROS 2 (como root, sin contraseña):  wsl -d Ubuntu-24.04 -u root -- env SOLO=ros bash puente/instalar_wsl.sh
#   Zenoh (como tu usuario):            wsl -d Ubuntu-24.04 -- env SOLO=zenoh bash puente/instalar_wsl.sh
# Sin SOLO hace las dos (y entonces sudo pide la contraseña).
# ros2_control (hito 6), aparte:
#   paquetes (como root):                 wsl -d Ubuntu-24.04 -u root -- env SOLO=control-apt bash puente/instalar_wsl.sh
#   topic_based_ros2_control (tu usuario): wsl -d Ubuntu-24.04 -- env SOLO=control bash puente/instalar_wsl.sh
# Ejemplos del hito 13 (UR5e con MoveIt, TurtleBot3), como root: wsl -d Ubuntu-24.04 -u root -- env SOLO=ejemplos-apt bash puente/instalar_wsl.sh
set -euo pipefail
SOLO="${SOLO:-todo}"
SUDO=sudo
[ "$(id -u)" = 0 ] && SUDO=""
ZENOH_VERSION="${ZENOH_VERSION:-1.10.2}"   # debe coincidir con la versión de @eclipse-zenoh/zenoh-ts (package.json)
if [ "$SOLO" = control-apt ]; then
  echo "· ros2_control, ros2_controllers y compilador (para topic_based_ros2_control)"
  $SUDO apt-get -o DPkg::Lock::Timeout=900 install -y -q ros-jazzy-ros2-control ros-jazzy-ros2-controllers build-essential cmake python3-colcon-common-extensions git
  exit 0
fi
if [ "$SOLO" = ejemplos-apt ]; then
  # hito 13: descripciones oficiales de UR (URDF, MoveIt), de la pinza Robotiq y del TurtleBot3
  echo "· ur_description, ur_moveit_config, ur_robot_driver, robotiq_description y turtlebot3_description"
  $SUDO apt-get -o DPkg::Lock::Timeout=900 install -y -q ros-jazzy-ur-description ros-jazzy-ur-moveit-config ros-jazzy-robotiq-description ros-jazzy-turtlebot3-description ros-jazzy-ur-robot-driver
  exit 0
fi
if [ "$SOLO" = control ]; then
  echo "· topic_based_ros2_control (PickNik), darsena_hardware y el controlador de 1 kHz de Dársena en ~/darsena_ws"
  REPO="$(cd "$(dirname "$0")/.." && pwd)"
  set +u
  source /opt/ros/jazzy/setup.bash
  set -u
  mkdir -p "$HOME/darsena_ws/src"
  cd "$HOME/darsena_ws/src"
  [ -d topic_based_ros2_control ] || git clone -q --depth 1 https://github.com/PickNikRobotics/topic_based_ros2_control.git
  ln -sfn "$REPO/ejemplos/lazo/darsena_lazo" darsena_lazo
  ln -sfn "$REPO/ros2/darsena_hardware" darsena_hardware
  cd "$HOME/darsena_ws"
  colcon build --packages-select topic_based_ros2_control darsena_lazo darsena_hardware --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
  echo "Listo: source ~/darsena_ws/install/setup.bash"
  exit 0
fi
if [ "$SOLO" != zenoh ]; then

echo "· repositorios de ROS 2"
$SUDO apt-get -o DPkg::Lock::Timeout=900 update -q
$SUDO apt-get -o DPkg::Lock::Timeout=900 install -y -q curl gnupg lsb-release unzip
if [ ! -f /usr/share/keyrings/ros-archive-keyring.gpg ]; then
  $SUDO curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg
fi
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo "$UBUNTU_CODENAME") main" |
  $SUDO tee /etc/apt/sources.list.d/ros2.list >/dev/null
$SUDO apt-get -o DPkg::Lock::Timeout=900 update -q

echo "· ROS 2 Jazzy + rmw_zenoh + herramientas de ejemplo"
$SUDO apt-get -o DPkg::Lock::Timeout=900 install -y -q ros-jazzy-ros-base ros-jazzy-rmw-zenoh-cpp ros-jazzy-teleop-twist-keyboard ros-jazzy-tf2-tools

fi

if [ "$SOLO" != ros ]; then
command -v unzip >/dev/null || { echo "Falta unzip: instala antes la parte de ROS (SOLO=ros, como root)"; exit 1; }
echo "· zenohd $ZENOH_VERSION con el plugin remote-api (WebSocket para el navegador)"
DEST="$HOME/.local/darsena-zenoh"
mkdir -p "$DEST"
cd "$DEST"
# zenohd está en eclipse-zenoh/zenoh; el plugin remote-api se publica en las Releases de eclipse-zenoh/zenoh-ts
for pkg in zenoh zenoh-ts; do
  url="https://github.com/eclipse-zenoh/$pkg/releases/download/$ZENOH_VERSION/$pkg-$ZENOH_VERSION-x86_64-unknown-linux-gnu-standalone.zip"
  echo "  $url"
  curl -fsSL "$url" -o "$pkg.zip"
  unzip -o -q "$pkg.zip"
  rm "$pkg.zip"
done
ls -la "$DEST"
fi
echo "Listo. Arranca el puente desde Windows con puente\\arrancar.cmd"
