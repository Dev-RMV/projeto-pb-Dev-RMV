#!/usr/bin/env bash
# reproduzir_tp5_extras.sh — TP5, pacote tp5_extras: os itens que nao fazem parte do Robo Sniper.
#
# A partir de um clone limpo (depois do ./scripts/setup.sh, ou sozinho: ele instala o que faltar
# dos venvs e do PX4, menos os pacotes do apt), roda as etapas:
#
#   manipulador  item 1: MoveIt 2 com o braco Panda (ros2_control com hardware simulado). Sobe o
#                manipulador.launch.py, poe os Collision Objects na cena, valida a cinematica
#                inversa, leva o braco a 3 poses destino com e sem o obstaculo e faz o
#                pick-and-place de 3 pecas por cima da barreira;
#   drone        item 2 (opcao B): PX4 SITL + Gazebo Classic + MAVROS. Missao de waypoints em
#                OFFBOARD com desvio de obstaculo pela camera de profundidade, sessao gravada com
#                `ros2 bag record` e analise do bag (trajetoria 3D);
#   conducao     item 3: no MetaDrive, varredura dos ganhos do PID, coleta de 1000 quadros
#                (piloto automatico PID), histograma das acoes, CNN de Behavioral Cloning em
#                Keras e a regua PID x BC x volante parado em 10 episodios, mais o teste do
#                empurrao e o BC treinado com o piloto sem perturbacao;
#   ppo          item 4: PPO (Stable Baselines3) no highway-fast-v0 por 300 mil passos e a
#                avaliacao contra a politica aleatoria e o IDLE (10 e 50 episodios);
#   comparar     tabela e grafico de barras PID x BC x PPO.
#
# As saidas ficam em ros2_ws/log/tp5_extras/<etapa>/ (datasets e modelos sao GERADOS aqui).
# Tempo medido numa maquina com 24 nucleos e RTX 4070 Ti SUPER, fora a criacao dos venvs e a
# compilacao do PX4: manipulador ~3,5 min, drone ~1,5 min, conducao ~7 min, ppo ~19 min
# (cerca de 31 min no total). Com a placa de video ocupada por outro programa o treino do
# PPO na GPU chegou a 48 min; DISPOSITIVO=cpu nao depende da placa.
#
# Uso: ./scripts/reproduzir_tp5_extras.sh                       (todas as etapas)
#      ./scripts/reproduzir_tp5_extras.sh conducao ppo comparar (so essas)
#      ./scripts/reproduzir_tp5_extras.sh --preparar            (so os venvs e o PX4)
#      DISPOSITIVO=cpu ./scripts/reproduzir_tp5_extras.sh conducao ppo
#        DISPOSITIVO: auto (padrao: GPU se o TensorFlow/PyTorch a encontrar, senao CPU), gpu, cpu
#      PASSOS_PPO=50000 ./scripts/reproduzir_tp5_extras.sh ppo  (treino mais curto, declarado)
#      REFAZER_PPO=1 ...                                        (treina de novo mesmo com modelo)
#      GUI=false ...                                            (sem RViz nem janela do Gazebo)
set -e
cd "$(dirname "$0")/.."
RAIZ="$(pwd)"
WS="$RAIZ/ros2_ws"
SAIDA="$WS/log/tp5_extras"
VENV_MD="$WS/.venv_tp4"          # MetaDrive + TensorFlow + simple-pid (o mesmo do tp4_extras)
VENV_RL="$WS/.venv_tp5_rl"       # PyTorch + Stable Baselines3 + highway-env
DISPOSITIVO="${DISPOSITIVO:-auto}"
PASSOS_PPO="${PASSOS_PPO:-300000}"
TORCH_VERSAO="$(grep -oP '^torch==\K[0-9.]+' requirements_tp5_rl.txt)"
GUI="${GUI:-true}"; [ -z "$DISPLAY" ] && GUI=false

ETAPAS="${*:-manipulador drone conducao ppo comparar}"
PREPARAR=0; [ "$1" = "--preparar" ] && { PREPARAR=1; ETAPAS="manipulador drone conducao ppo"; }
quer() { case " $ETAPAS " in *" $1 "*) return 0 ;; *) return 1 ;; esac; }
tem_gpu() { command -v nvidia-smi >/dev/null 2>&1 && nvidia-smi -L >/dev/null 2>&1; }

# ---------- 0. DEPENDENCIAS (so se faltar algo) ----------
if quer conducao; then
  # venv do MetaDrive e do TensorFlow: o mesmo do tp4_extras (o script dele cria e baixa os assets)
  bash scripts/reproduzir_tp4_extras.sh --preparar
  if ! "$VENV_MD/bin/python" -c "import simple_pid" >/dev/null 2>&1; then
    echo "[tp5_extras] instalando o simple-pid em $VENV_MD (requirements_tp5_extras.txt)"
    "$VENV_MD/bin/pip" install -q -r requirements_tp5_extras.txt
  fi
fi
if quer ppo && ! "$VENV_RL/bin/python" -c "import torch, stable_baselines3, highway_env" >/dev/null 2>&1; then
  echo "[tp5_extras] criando o venv $VENV_RL (requirements_tp5_rl.txt; alguns minutos)"
  if ! python3 -c "import venv, ensurepip" >/dev/null 2>&1; then
    echo "[tp5_extras] falta o python3-venv: sudo apt install -y python3-venv"; exit 1
  fi
  [ -x "$VENV_RL/bin/python" ] || python3 -m venv "$VENV_RL"
  touch "$VENV_RL/COLCON_IGNORE"               # o colcon nao varre o venv
  "$VENV_RL/bin/pip" install -q -U pip
  if tem_gpu; then
    echo "[tp5_extras] placa NVIDIA encontrada: PyTorch com CUDA (~5 GB)"
    "$VENV_RL/bin/pip" install -q "torch==$TORCH_VERSAO"
  else
    echo "[tp5_extras] sem placa NVIDIA: PyTorch so de CPU"
    "$VENV_RL/bin/pip" install -q "torch==$TORCH_VERSAO+cpu" --index-url https://download.pytorch.org/whl/cpu
  fi
  "$VENV_RL/bin/pip" install -q -r requirements_tp5_rl.txt
fi
if quer drone; then
  bash scripts/preparar_px4.sh                 # baixa e compila o PX4 SITL (so na 1a vez)
fi
if [ "$PREPARAR" = "1" ]; then
  echo "[tp5_extras] ambientes prontos: $VENV_MD, $VENV_RL e o PX4"; exit 0
fi

# Os itens de conducao desenham a camera do MetaDrive por OpenGL e precisam de um servidor X
# (no WSL, o WSLg). Sem X: usa o xvfb-run, se estiver instalado (sudo apt install -y xvfb).
RODAR=()
if [ -z "$DISPLAY" ] && [ ! -S /tmp/.X11-unix/X0 ]; then
  if command -v xvfb-run >/dev/null 2>&1; then
    RODAR=(xvfb-run -a -s "-screen 0 1280x1024x24")
  else
    echo "[tp5_extras] aviso: sem servidor X (DISPLAY vazio) e sem xvfb-run; a camera do MetaDrive pode nao abrir"
  fi
fi
# O PYTHONPATH herdado e descartado nos venvs: com o ros2_ws/ambiente.sh carregado ele traz o
# venv do YOLO (numpy 1.26), que entraria na frente do numpy 2 destes venvs.
conducao() { env -u PYTHONPATH PYTHONPATH="$WS/src/tp5_extras" "${RODAR[@]}" "$VENV_MD/bin/python" -m "tp5_extras.conducao.$1" "${@:2}"; }
reforco()  { env -u PYTHONPATH PYTHONPATH="$WS/src/tp5_extras" "$VENV_RL/bin/python" -m "tp5_extras.reforco.$1" "${@:2}"; }

# Os itens com ROS 2 (manipulador e drone) precisam do workspace compilado.
com_ros() {
  set +u
  source /opt/ros/humble/setup.bash
  if [ ! -f "$WS/install/tp5_extras/share/tp5_extras/package.xml" ]; then
    echo "[tp5_extras] compilando o workspace (colcon build)"
    (cd "$WS" && colcon build --symlink-install)
  fi
  source "$WS/ambiente.sh"                     # workspace + perfil Fast-DDS + daemon da CLI
}

mkdir -p "$SAIDA"
for etapa in $ETAPAS; do
  echo; echo "[tp5_extras] ===== $etapa ====="
  case "$etapa" in
    manipulador)
      com_ros
      bash scripts/tp5_manipulador.sh "$SAIDA/manipulador" "$GUI" ;;
    drone)
      com_ros
      bash scripts/tp5_drone.sh "$SAIDA/drone" "$GUI" ;;
    conducao)
      conducao avaliar --varrer
      conducao coletar
      conducao histograma
      conducao treinar_bc --dispositivo "$DISPOSITIVO"
      conducao avaliar --controlador pid
      conducao avaliar --controlador constante --direcao 0.0
      conducao avaliar --controlador bc
      # o empurrao: do passo 40 ao 49 o volante e forcado a +0,06 para os dois
      conducao avaliar --controlador pid --empurrao 0.06 --nome pid_empurrao --trajetoria
      conducao avaliar --controlador bc --empurrao 0.06 --nome bc_empurrao --trajetoria
      # o mesmo BC treinado com o piloto SEM perturbacao (dataset e modelo em sem_perturbacao/)
      conducao coletar --perturbar 0 --saida "$SAIDA/sem_perturbacao"
      conducao histograma --saida "$SAIDA/sem_perturbacao"
      conducao treinar_bc --dispositivo "$DISPOSITIVO" --saida "$SAIDA/sem_perturbacao"
      conducao avaliar --controlador bc --nome bc_sem_perturbacao \
               --modelo "$SAIDA/sem_perturbacao/conducao/bc/bc.keras"
      conducao avaliar --controlador bc --nome bc_sem_perturbacao_empurrao --empurrao 0.06 \
               --trajetoria --modelo "$SAIDA/sem_perturbacao/conducao/bc/bc.keras"
      conducao avaliar --figura pid_empurrao bc_empurrao bc_sem_perturbacao_empurrao ;;
    ppo)
      if [ -f "$SAIDA/ppo/modelo_final.zip" ] && [ -z "$REFAZER_PPO" ]; then
        echo "[tp5_extras] ja existe $SAIDA/ppo/modelo_final.zip: pulando o treino (REFAZER_PPO=1 treina de novo)"
      else
        rm -rf "$SAIDA/ppo"; mkdir -p "$SAIDA/ppo"
        reforco treinar_ppo --passos "$PASSOS_PPO" --dispositivo "$DISPOSITIVO" 2>&1 | tee "$SAIDA/ppo/treino.log"
      fi
      reforco avaliar_ppo
      reforco avaliar_ppo --episodios 50 --nome avaliacao_50 --estocastico ;;
    comparar)
      env -u PYTHONPATH PYTHONPATH="$WS/src/tp5_extras" python3 -m tp5_extras.comparativo ;;
    *) echo "[tp5_extras] etapa desconhecida: $etapa (manipulador, drone, conducao, ppo, comparar)"; exit 1 ;;
  esac
done

echo; echo "[tp5_extras] saidas em $SAIDA:"
for f in manipulador/poses_destino.txt manipulador/pegar_e_soltar.txt manipulador/cinematica_inversa.txt \
         drone/bag_voo drone/trajetoria_3d.png drone/altitude_distancia.png drone/resumo_voo.txt \
         conducao/resultados/pid_varredura.md conducao/dataset/acoes.csv conducao/dataset.md \
         conducao/histograma.png conducao/bc/bc.keras conducao/bc/bc_curvas.png conducao/bc/bc_tabela.txt \
         conducao/resultados/pid_resumo.md conducao/resultados/bc_resumo.md \
         conducao/resultados/constante_resumo.md conducao/resultados/empurrao.png \
         ppo/modelo_final.zip ppo/treino.log ppo/ppo_curva.png ppo/avaliacao/resumo.txt \
         ppo/avaliacao_50/resumo.txt comparativo/barras.png comparativo/comparativo.md; do
  [ -e "$SAIDA/$f" ] && echo "   ros2_ws/log/tp5_extras/$f"
done
echo "[tp5_extras] concluido"
