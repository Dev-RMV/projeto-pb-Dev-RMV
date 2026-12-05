#!/usr/bin/env bash
# setup.sh — instala TUDO que o seu projeto precisa ALÉM do setup padrão da disciplina.
# (Ubuntu 22.04/WSL2 + ROS 2 Humble + Python 3.10 já instalados — ver tutoriais da disciplina.)
# O professor executa este script num ambiente limpo, antes de reproduzir.sh.
#
# Este projeto: se o ROS 2 Humble NAO estiver instalado, instala também (Ubuntu 22.04 limpo -> tudo).
# Idempotente (pode rodar de novo). Precisa de sudo (ou root) para o apt. reproduzir.sh chama este
# script sozinho quando detecta que falta algo.
# TP2: RViz/URDF/Gazebo Classic pelo apt e o YOLO (ultralytics + torch CPU, versoes fixas em
# requirements.txt) num venv em ros2_ws/.venv — o ROS continua no Python do sistema e o venv entra
# no PYTHONPATH pelo ros2_ws/ambiente.sh.
# TP3: SLAM Toolbox, map_server (salvar o mapa) e teleop_twist_keyboard pelo apt.
# TP4: Nav2 completo (navigation2 + nav2_bringup), rosbag2 e matplotlib (grafico da trajetoria)
# pelo apt; e um segundo venv, ros2_ws/.venv_tp4, para o pacote tp4_extras (MetaDrive + TensorFlow).
# TP5 (pacote tp5_extras): MoveIt 2 com a configuracao do braco Panda e o ros2_control, MAVROS e
# as dependencias de compilacao do PX4 SITL pelo apt; o simple-pid no venv ros2_ws/.venv_tp4; um
# terceiro venv, ros2_ws/.venv_tp5_rl (PyTorch + Stable Baselines3 + highway-env); e o PX4
# Autopilot, baixado e compilado em ~/PX4-Autopilot (scripts/preparar_px4.sh).
# Entrega final: gazebo_ros2_control pelo apt, para a torre pan/tilt do robo girar no Gazebo
# (os controladores usados, joint_state_broadcaster e position_controllers, vem com o
# ros2_controllers, que ja estava na lista).
set -e
cd "$(dirname "$0")/.."

. /etc/os-release
if [ "$VERSION_ID" != "22.04" ]; then
  echo "[setup] este projeto exige Ubuntu 22.04 (ROS 2 Humble). Detectado: $PRETTY_NAME"; exit 1
fi
SUDO=""; [ "$(id -u)" -ne 0 ] && SUDO="sudo"
export DEBIAN_FRONTEND=noninteractive

# 1. Dependências de sistema
echo "[setup] 1/6 pacotes basicos"
$SUDO apt-get update -qq
$SUDO apt-get install -y -qq locales curl gnupg ca-certificates lsb-release software-properties-common >/dev/null
$SUDO locale-gen en_US.UTF-8 >/dev/null
$SUDO add-apt-repository -y universe >/dev/null 2>&1

echo "[setup] 2/6 repositorio apt do ROS 2 (se ainda nao houver)"
if ! dpkg -s ros2-apt-source >/dev/null 2>&1 && [ ! -f /etc/apt/sources.list.d/ros2.list ]; then
  VER=$(curl -fsSL https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -oP '"tag_name": "\K[^"]+' || true)
  if [ -n "$VER" ] && curl -fsSL -o /tmp/ros2-apt-source.deb \
       "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${VER}/ros2-apt-source_${VER}.${VERSION_CODENAME}_all.deb"; then
    $SUDO apt-get install -y -qq /tmp/ros2-apt-source.deb >/dev/null      # metodo oficial atual
  else                                                                     # fallback: chave manual
    $SUDO curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg
    echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu ${VERSION_CODENAME} main" \
      | $SUDO tee /etc/apt/sources.list.d/ros2.list >/dev/null
  fi
  $SUDO apt-get update -qq
fi

# 2. Dependências ROS + OpenCV (as mesmas declaradas nos package.xml)
echo "[setup] 3/6 ROS 2 Humble (ros-base), cv_bridge, OpenCV, colcon, g++; RViz, URDF (xacro, check_urdf),"
echo "              robot/joint_state_publisher, tf2_tools, Gazebo Classic 11, SLAM Toolbox, map_server,"
echo "              teleop_twist_keyboard, Nav2 (navigation2 + nav2_bringup), rosbag2, matplotlib"
echo "              MoveIt 2 + Panda + ros2_control, gazebo_ros2_control (torre do robo no Gazebo),"
echo "              MAVROS, dependencias do PX4 SITL, xvfb"
echo "              (alguns minutos na 1a vez)"
$SUDO apt-get install -y -qq ros-humble-ros-base ros-humble-cv-bridge build-essential \
                             python3-colcon-common-extensions python3-opencv python3-numpy opencv-data \
                             python3-venv ros-humble-rviz2 ros-humble-xacro ros-humble-urdfdom \
                             ros-humble-robot-state-publisher ros-humble-joint-state-publisher \
                             ros-humble-joint-state-publisher-gui ros-humble-tf2-tools \
                             ros-humble-gazebo-ros-pkgs ros-humble-slam-toolbox \
                             ros-humble-nav2-map-server ros-humble-teleop-twist-keyboard \
                             ros-humble-navigation2 ros-humble-nav2-bringup ros-humble-rosbag2 \
                             ros-humble-rosbag2-storage-default-plugins python3-matplotlib \
                             python3-yaml \
                             ros-humble-moveit ros-humble-moveit-resources-panda-moveit-config \
                             ros-humble-ros2-control ros-humble-ros2-controllers \
                             ros-humble-gazebo-ros2-control \
                             ros-humble-mavros ros-humble-mavros-extras ros-humble-mavros-msgs \
                             git cmake ninja-build libxml2-utils libeigen3-dev protobuf-compiler \
                             libprotobuf-dev libgstreamer1.0-dev libgstreamer-plugins-base1.0-dev \
                             gstreamer1.0-plugins-base gstreamer1.0-plugins-good libopencv-dev \
                             python3-dev rsync unzip zip bc xvfb imagemagick >/dev/null
# geoide do GeographicLib: sem ele o MAVROS nao sobe (TP5, drone)
if [ ! -f /usr/share/GeographicLib/geoids/egm96-5.pgm ]; then
  echo "[setup]      geoide do GeographicLib para o MAVROS"
  $SUDO bash /opt/ros/humble/lib/mavros/install_geographiclib_datasets.sh >/dev/null
fi

# 3. Dependências Python do YOLO: venv ros2_ws/.venv (sem sudo; ~1,4 GB com o torch de CPU)
echo "[setup] 4/6 venv ros2_ws/.venv: ultralytics + torch CPU (requirements.txt)"
VENV=ros2_ws/.venv
[ -x "$VENV/bin/python" ] || python3 -m venv "$VENV"
touch "$VENV/COLCON_IGNORE"                  # o colcon nao varre o venv
"$VENV/bin/pip" install -q -U pip
"$VENV/bin/pip" install -q -r requirements.txt

# 4. Dependências Python do tp4_extras (TP4, MetaDrive e CNN): venv ros2_ws/.venv_tp4 (sem sudo;
#    ~3,2 GB, mais ~4,1 GB de bibliotecas CUDA do TensorFlow quando há placa NVIDIA) e os assets
#    do MetaDrive (~170 MB). É um venv separado porque o TensorFlow e o MetaDrive usam numpy 2 e
#    o venv do YOLO precisa ficar no numpy 1.26 (cv_bridge do Humble). O script abaixo só instala
#    o que faltar.
echo "[setup] 5/6 venv ros2_ws/.venv_tp4: MetaDrive + TensorFlow (requirements_tp4_extras.txt)"
bash scripts/reproduzir_tp4_extras.sh --preparar

# 5. Itens do TP5 (pacote tp5_extras): simple-pid no venv acima, venv ros2_ws/.venv_tp5_rl para o
#    PPO (PyTorch com CUDA quando ha placa NVIDIA, ~5,6 GB; so CPU, ~1,5 GB) e o PX4 Autopilot
#    SITL com os plugins do Gazebo Classic (clone raso + compilacao em ~/PX4-Autopilot).
#    O script abaixo so instala o que faltar.
echo "[setup] 6/6 TP5: simple-pid, venv ros2_ws/.venv_tp5_rl (PyTorch + Stable Baselines3) e PX4 SITL"
bash scripts/reproduzir_tp5_extras.sh --preparar

echo "[setup] concluído"
