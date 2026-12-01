#!/usr/bin/env bash
# tp5_manipulador.sh — etapa "manipulador" do reproduzir_tp5_extras.sh (TP5, item 1).
#
# Sobe o manipulador.launch.py (Panda + ros2_control com hardware simulado + move_group + RViz2)
# com o roteiro completo: poses_destino (cinematica inversa conferida e 3 poses destino com e sem
# o anteparo) e pegar_e_soltar (pick-and-place de 3 pecas). O launch termina sozinho.
#
# Uso (com o ambiente do ROS ja carregado: source ros2_ws/ambiente.sh):
#   bash scripts/tp5_manipulador.sh <pasta de saida> <true|false: RViz2>
#   RODADAS=5 ...   rodadas das 3 poses, sem e com o anteparo (padrao 3)
#   FOTOS=1 ...     roda num servidor X virtual (xvfb) e grava capturas do RViz2 em <saida>/fotos
# Saidas: cinematica_inversa.txt, poses_destino.txt, poses_destino.csv, pegar_e_soltar.txt,
#         controladores.txt (ros2 control list_controllers) e manipulador.log (todos os nos).
set -e
SAIDA="${1:?uso: tp5_manipulador.sh <pasta de saida> <true|false>}"
GUI="${2:-true}"
RODADAS="${RODADAS:-3}"
TEMPO_MAX="${TEMPO_MAX:-900}"
mkdir -p "$SAIDA"
rm -f "$SAIDA"/cinematica_inversa.txt "$SAIDA"/poses_destino.* "$SAIDA"/pegar_e_soltar.txt "$SAIDA"/controladores.txt

RODAR=()
EXTRA=()
if [ -n "$FOTOS" ]; then
  command -v xvfb-run >/dev/null 2>&1 || { echo "[manipulador] FOTOS=1 precisa do xvfb: sudo apt install -y xvfb imagemagick"; exit 1; }
  # RViz2 desenhado por software num X virtual de 1600x1000: a janela raiz e a propria janela
  RODAR=(xvfb-run -a -s "-screen 0 1600x1000x24")
  export LIBGL_ALWAYS_SOFTWARE=1 QT_QPA_PLATFORM=xcb
  unset WAYLAND_DISPLAY
  GUI=true
  rm -rf "$SAIDA/fotos"
  EXTRA=(fotos:="$SAIDA/fotos")
fi

echo "[manipulador] subindo o MoveIt 2 com o Panda (RViz2: $GUI); log em $SAIDA/manipulador.log"
# os controladores do ros2_control, lidos com o sistema no ar
( sleep 30; { echo "\$ ros2 control list_controllers"; ros2 control list_controllers;
              echo; echo "\$ ros2 control list_hardware_components"; ros2 control list_hardware_components; } \
    2>&1 | sed -E 's/\x1b\[[0-9;]*m//g' > "$SAIDA/controladores.txt" || true ) &
"${RODAR[@]}" timeout -s INT "$TEMPO_MAX" ros2 launch tp5_extras manipulador.launch.py roteiro:=completo \
     rviz:="$GUI" encerrar:=true rodadas:="$RODADAS" saida:="$SAIDA" "${EXTRA[@]}" 2>&1 \
  | tee "$SAIDA/manipulador.log" \
  | grep --line-buffered -E "\[(poses_destino|pegar_e_soltar)\]: " \
  | sed -u -E 's/\x1b\[[0-9;]*m//g; s/^\[[a-z_0-9.-]+\] //; s/\[INFO\] \[[0-9]+\.[0-9]+\] //; s/^/   /' || true
wait

echo; echo "[manipulador] controladores do ros2_control:"
sed 's/^/   /' "$SAIDA/controladores.txt" 2>/dev/null || true
FALHOU=0
grep -q "trechos planejados e executados com SUCCESS" "$SAIDA/poses_destino.txt" 2>/dev/null || FALHOU=1
grep -q "pecas entregues nos suportes: 3 de 3" "$SAIDA/pegar_e_soltar.txt" 2>/dev/null || FALHOU=1
if [ "$FALHOU" = "1" ]; then
  echo "[manipulador] ATENCAO: o roteiro nao terminou como esperado; fim do log:"
  tail -20 "$SAIDA/manipulador.log"
  exit 1
fi
echo "[manipulador] concluido: $(grep -h 'trechos planejados' "$SAIDA/poses_destino.txt" | sed 's/.*: //'); $(grep -h 'pecas entregues' "$SAIDA/pegar_e_soltar.txt" | sed 's/.*: //; s/\. Isto.*//')"
