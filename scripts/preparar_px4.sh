#!/usr/bin/env bash
# preparar_px4.sh — TP5, item 2 (drone): baixa e compila o PX4 Autopilot para a simulacao SITL
# com o Gazebo Classic 11. Nao usa sudo, nao instala nada no sistema e pode ser repetido: quando
# tudo ja esta compilado, sai em menos de 1 s.
#
# O que ele faz:
#   1) confere os pacotes apt de que a compilacao precisa (instalados pelo scripts/setup.sh) e
#      para com o nome do que faltar;
#   2) clona o PX4 na tag v1.16.2 em $PX4_DIR (padrao ~/PX4-Autopilot), raso (--depth 1), e baixa,
#      tambem rasos, so os submodulos que o alvo px4_sitl usa;
#   3) cria o venv $PX4_DIR/.venv com as dependencias Python da compilacao (empy 3.3.4,
#      kconfiglib, jinja2...). E um venv de proposito: um `pip install --user` poria um numpy 2
#      em ~/.local e quebraria o cv_bridge do ROS 2 Humble;
#   4) compila o binario px4 (build/px4_sitl_default/bin/px4) e os plugins do Gazebo Classic
#      (build/px4_sitl_default/build_gazebo-classic), sem abrir a simulacao.
# NAO roda o Tools/setup/ubuntu.sh do PX4: ele instalaria o Gazebo novo (gz), que conflita com o
# gazebo11 do projeto.
#
# A variavel ROS_VERSION=2 vale durante a compilacao porque o modelo da camera de profundidade
# (models/depth_camera/depth_camera.sdf) e gerado a partir de um molde: com ela, o sensor usa o
# plugin libgazebo_ros_camera.so, que publica a imagem de profundidade no ROS 2.
#
# Tempo medido (24 nucleos): ~4,5 min no total com a maquina livre (clone 12 s; o resto sao os
# submodulos, o venv e a compilacao) e 9,5 min com outra carga pesada rodando junto.
# Espaco: 2,0 GB em $PX4_DIR.
#
# Uso: ./scripts/preparar_px4.sh                 (baixa e compila o que faltar)
#      PX4_DIR=/outro/caminho ./scripts/preparar_px4.sh
# Depois: ros2 launch tp5_extras drone.launch.py
set -e

PX4_TAG="v1.16.2"
PX4_DIR="${PX4_DIR:-$HOME/PX4-Autopilot}"
BUILD="$PX4_DIR/build/px4_sitl_default"
CLASSIC="$PX4_DIR/Tools/simulation/gazebo-classic/sitl_gazebo-classic"
VENV="$PX4_DIR/.venv"
# submodulos que o alvo px4_sitl_default + sitl_gazebo-classic usa (os demais, como o NuttX, nao)
SUBMODULOS="src/modules/mavlink/mavlink src/drivers/gps/devices src/lib/events/libevents
  src/lib/heatshrink/heatshrink src/modules/uxrce_dds_client/Micro-XRCE-DDS-Client
  Tools/simulation/gazebo-classic/sitl_gazebo-classic"
PACOTES_PIP="empy==3.3.4 future jinja2 jsonschema kconfiglib lxml numpy packaging pyros-genmsg
  pyyaml setuptools six toml"
# O PYTHONPATH herdado e descartado: com o ros2_ws/ambiente.sh carregado ele traz o venv do YOLO
# e os pacotes do ROS, que entrariam na frente dos do venv da compilacao (o pip dele nem abre).
unset PYTHONPATH

# tudo o que o drone.launch.py usa: o binario, o rcS, os plugins e os modelos gerados
pronto() {
  [ -x "$BUILD/bin/px4" ] && [ -f "$BUILD/etc/init.d-posix/rcS" ] \
    && [ -f "$BUILD/build_gazebo-classic/libgazebo_mavlink_interface.so" ] \
    && [ -f "$CLASSIC/models/iris/iris.sdf" ] \
    && grep -q libgazebo_ros_camera.so "$CLASSIC/models/depth_camera/depth_camera.sdf" 2>/dev/null
}

if pronto; then
  echo "[px4] PX4 $PX4_TAG ja compilado em $PX4_DIR (nada a fazer)"
  exit 0
fi

# ---------- 1. PACOTES APT ----------
FALTANDO=""
for pacote in git make cmake ninja-build g++ python3-venv python3-dev libgazebo-dev \
              protobuf-compiler libprotobuf-dev libeigen3-dev libopencv-dev libxml2-utils \
              libgstreamer1.0-dev libgstreamer-plugins-base1.0-dev; do
  dpkg -s "$pacote" >/dev/null 2>&1 || FALTANDO="$FALTANDO $pacote"
done
if [ -n "$FALTANDO" ]; then
  echo "[px4] faltam pacotes apt:$FALTANDO"
  echo "[px4] instale com: sudo apt install -y$FALTANDO   (ou rode o scripts/setup.sh)"
  exit 1
fi

# ---------- 2. CLONE RASO NA TAG + SUBMODULOS ----------
INICIO=$SECONDS
if [ ! -d "$PX4_DIR/.git" ]; then
  echo "[px4] clonando o PX4 $PX4_TAG em $PX4_DIR (raso, ~640 MB)"
  git clone --quiet --depth 1 --branch "$PX4_TAG" -c advice.detachedHead=false \
    https://github.com/PX4/PX4-Autopilot.git "$PX4_DIR"
fi
cd "$PX4_DIR"
VERSAO="$(git describe --tags --always 2>/dev/null || true)"
echo "[px4] codigo em $PX4_DIR: $VERSAO"
[ "$VERSAO" = "$PX4_TAG" ] || echo "[px4] aviso: o esperado e a tag $PX4_TAG; o launch foi testado so nela"
echo "[px4] submodulos do alvo px4_sitl (rasos)"
# shellcheck disable=SC2086
git submodule --quiet update --init --recursive --depth 1 --jobs 4 -- $SUBMODULOS

# ---------- 3. VENV DA COMPILACAO ----------
if ! "$VENV/bin/python" -c "import em, jinja2, jsonschema, kconfiglib, lxml, numpy, yaml" \
     >/dev/null 2>&1; then
  echo "[px4] criando o venv da compilacao em $VENV"
  [ -x "$VENV/bin/python" ] || python3 -m venv "$VENV"
  "$VENV/bin/pip" install -q -U pip
  # shellcheck disable=SC2086
  "$VENV/bin/pip" install -q $PACOTES_PIP
fi

# ---------- 4. COMPILACAO ----------
# Sem os caminhos do ROS no CMake (com o ros2_ws/ambiente.sh carregado, o CMAKE_PREFIX_PATH
# aponta para /opt/ros) e com o PATH comecando pelo venv, que tem o python3 da compilacao.
compilar() {
  env -u AMENT_PREFIX_PATH -u CMAKE_PREFIX_PATH -u COLCON_PREFIX_PATH \
    PATH="$VENV/bin:$PATH" VIRTUAL_ENV="$VENV" ROS_VERSION=2 make "$@"
}
echo "[px4] compilando o binario px4 (alvo px4_sitl_default)"
compilar px4_sitl_default
echo "[px4] compilando os plugins e os modelos do Gazebo Classic (alvo sitl_gazebo-classic)"
compilar px4_sitl_default sitl_gazebo-classic

if ! pronto; then
  echo "[px4] a compilacao terminou, mas falta algum artefato em $BUILD ou em $CLASSIC/models"
  exit 1
fi
echo "[px4] pronto em $((SECONDS - INICIO)) s: $BUILD/bin/px4"
echo "[px4] agora: ros2 launch tp5_extras drone.launch.py"
