#!/usr/bin/env bash
# reproduzir.sh — reproduz o seu trabalho do zero. O PROFESSOR CORRIGE EXECUTANDO ISTO.
#
# Contrato: executado na raiz do repositório recém-clonado (após ./scripts/setup.sh), deve:
#   1) compilar; 2) obter/gerar todos os artefatos necessários; 3) lançar a demo do TP corrente.
# Todo artefato derivado (modelo, dataset processado, mapa) precisa ter FONTE: ou é gerado
# aqui pelo script que o produz, ou é baixado do link PÚBLICO registrado em ARTEFATOS.md —
# nesse caso, deixe documentado ao lado o comando que o gerou.
#
# Este projeto (TP5): basta ./scripts/reproduzir.sh — se faltar dependência ele chama setup.sh sozinho.
#   Parte 1, o sistema integrado do Robô Sniper, validado em simulação (pacotes projeto_bloco*):
#     ./scripts/reproduzir_tp4.sh com a saída em ros2_ws/log/tp5/. UM comando sobe o
#     navegacao.launch.py: Gazebo Classic 11 + URDF + Nav2 sobre o mapa do SLAM + percepção
#     (detector de alvos) + torre (action de engajamento) + behavior tree + patrulha dos postos
#     de tiro, com a sessão gravada em `ros2 bag`; depois o bag é reproduzido offline e validado
#     (gráfico da trajetória). É o robô do projeto de ponta a ponta: perceber, decidir, navegar
#     e engajar. A navegação usa a odometria de encoder das esteiras, que erra a cada giro, e o
#     AMCL corrige; a análise mede esse erro contra a pose real do Gazebo (odometria_x_amcl.png).
#   Parte 2, os itens do TP5 que não fazem parte do robô (pacote tp5_extras):
#     ./scripts/reproduzir_tp5_extras.sh, com as etapas
#       manipulador  MoveIt 2 no braço Panda: Collision Objects, cinemática inversa, 3 poses
#                    destino desviando do anteparo e pick-and-place com ros2_control;
#       drone        PX4 SITL + Gazebo Classic + MAVROS: missão de waypoints com desvio pela
#                    câmera de profundidade, gravada em ros2 bag e analisada;
#       conducao     MetaDrive: 1000 quadros com piloto automático, Behavioral Cloning (CNN em
#                    Keras) e PID (simple-pid), comparados em 10 episódios;
#       ppo          PPO (Stable Baselines3) no highway-env por 300 mil passos;
#       comparar     tabela e gráfico de barras PID × BC × PPO.
#   Saídas em ros2_ws/log/tp5/ (robô) e ros2_ws/log/tp5_extras/<etapa>/ (itens à parte).
#   Tempo medido (24 núcleos, RTX 4070 Ti SUPER), fora a instalação: parte 1 ~3 min, parte 2
#   ~31 min (o treino do PPO é mais da metade disso). Numa cópia nova, criando o venv do PPO
#   e com a placa de vídeo ocupada por outro programa, o comando inteiro levou 70 min.
#   Uso: ./scripts/reproduzir.sh                 (tudo; sem DISPLAY sobe sem janelas)
#        SEM_EXTRAS=1 ./scripts/reproduzir.sh    (só o sistema integrado do robô)
#        SEM_ROBO=1 ./scripts/reproduzir.sh      (só os itens do tp5_extras)
#        ./scripts/reproduzir.sh gui:=false      (qualquer arg:= vai ao launch da navegação)
#        ./scripts/reproduzir.sh odometria:=real (/odom = pose do Gazebo, sem erro, como no TP5)
#        ./scripts/reproduzir_tp5_extras.sh manipulador drone   (só essas etapas; ver o script)
#        ./scripts/reproduzir_tp4.sh             (demo do TP4, com os itens do tp4_extras)
#        ./scripts/reproduzir_tp3.sh             (demo do TP3: bringup com SLAM e segmentação)
#        ./scripts/reproduzir_tp2.sh             (demo do TP2: vídeo + action + parâmetros)
set -e
cd "$(dirname "$0")/.."

# ---------- 0. DEPENDÊNCIAS (setup.sh, só se faltar algo) ----------
if [ ! -f /opt/ros/humble/setup.bash ] || \
   ! dpkg -s ros-humble-navigation2 ros-humble-nav2-bringup ros-humble-gazebo-ros-pkgs ros-humble-rosbag2 \
             ros-humble-moveit ros-humble-moveit-resources-panda-moveit-config ros-humble-ros2-control \
             ros-humble-ros2-controllers ros-humble-gazebo-ros2-control \
             ros-humble-mavros ros-humble-mavros-extras ninja-build \
             >/dev/null 2>&1 || \
   ! ros2_ws/.venv/bin/python -c "import ultralytics, lap" >/dev/null 2>&1; then
  echo "[reproduzir] faltam dependências: rodando ./scripts/setup.sh (pede sudo; vários minutos)"
  ./scripts/setup.sh
fi

RESULTADO=0
# ---------- 1 a 3. COMPILAR, INSUMOS E DEMO DO ROBÔ ----------
if [ -z "$SEM_ROBO" ]; then
  echo "[reproduzir] ===== PARTE 1: sistema integrado do Robô Sniper (navegação + percepção + engajamento) ====="
  SEM_EXTRAS=1 SAIDA_ROBO=ros2_ws/log/tp5 bash scripts/reproduzir_tp4.sh "$@" || RESULTADO=$?
else
  # a parte 2 também precisa do workspace compilado (MoveIt e drone são nós do ROS 2)
  source /opt/ros/humble/setup.bash
  (cd ros2_ws && colcon build --symlink-install)
fi

# ---------- ITENS DO TP5 FORA DO ROBÔ ----------
if [ -z "$SEM_EXTRAS" ]; then
  echo; echo "[reproduzir] ===== PARTE 2: itens do TP5 no pacote tp5_extras ====="
  bash scripts/reproduzir_tp5_extras.sh || RESULTADO=$?
fi
echo; echo "[reproduzir] concluído (código $RESULTADO)"
exit $RESULTADO
