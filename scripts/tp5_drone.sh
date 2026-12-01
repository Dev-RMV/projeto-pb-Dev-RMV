#!/usr/bin/env bash
# tp5_drone.sh — etapa "drone" do reproduzir_tp5_extras.sh (TP5, item 2, opcao B).
#
# Sobe o drone.launch.py (Gazebo Classic + drone com camera de profundidade + PX4 SITL + MAVROS +
# missao_drone) gravando a sessao com `ros2 bag record`; o launch termina sozinho quando a missao
# acaba. Depois mostra o `ros2 bag info` e roda a analise_voo, que le o bag sem simulador e gera
# as figuras e o resumo do voo.
#
# Uso (com o ambiente do ROS ja carregado: source ros2_ws/ambiente.sh; e o PX4 compilado pelo
# scripts/preparar_px4.sh):
#   bash scripts/tp5_drone.sh <pasta de saida> <true|false: janela do Gazebo>
#   DESVIAR=false ...   controle negativo: voa sem o desvio (o drone bate no muro)
# Saidas: bag_voo/ (o bag), bag_info.txt, trajetoria_3d.png, altitude_distancia.png,
#         resumo_voo.txt, resumo_voo.json e drone.log (todos os processos).
set -e
SAIDA="${1:?uso: tp5_drone.sh <pasta de saida> <true|false>}"
GUI="${2:-true}"
DESVIAR="${DESVIAR:-true}"
TEMPO_MAX="${TEMPO_MAX:-420}"
mkdir -p "$SAIDA"
rm -rf "$SAIDA/bag_voo" "$SAIDA"/bag_info.txt "$SAIDA"/resumo_voo.* "$SAIDA"/trajetoria_3d.png "$SAIDA"/altitude_distancia.png

echo "[drone] subindo Gazebo + PX4 SITL + MAVROS + missao (janela do Gazebo: $GUI); log em $SAIDA/drone.log"
timeout -s INT "$TEMPO_MAX" ros2 launch tp5_extras drone.launch.py gui:="$GUI" desviar:="$DESVIAR" \
     bag:="$SAIDA/bag_voo" encerrar:=true 2>&1 \
  | tee "$SAIDA/drone.log" \
  | grep --line-buffered -E "\[missao_drone\]: |\[drone\] " \
  | sed -u -E 's/\x1b\[[0-9;]*m//g; s/^\[[a-z_0-9.-]+\] //; s/\[INFO\] \[[0-9]+\.[0-9]+\] //; s/^/   /' || true
if [ ! -f "$SAIDA/bag_voo/metadata.yaml" ]; then
  echo "[drone] o bag nao foi gravado; fim do log:"; tail -30 "$SAIDA/drone.log"; exit 1
fi

echo; echo "[drone] ros2 bag info $SAIDA/bag_voo"
ros2 bag info "$SAIDA/bag_voo" | tee "$SAIDA/bag_info.txt" | sed 's/^/   /'

echo; echo "[drone] analise offline do bag (sem simulador)"
RESULTADO=0
ros2 run tp5_extras analise_voo "$SAIDA/bag_voo" --saida "$SAIDA" > "$SAIDA/analise_voo.log" 2>&1 || RESULTADO=$?
if [ -f "$SAIDA/resumo_voo.txt" ]; then sed 's/^/   /' "$SAIDA/resumo_voo.txt"; else tail -15 "$SAIDA/analise_voo.log"; fi
[ "$RESULTADO" = "0" ] || echo "[drone] ATENCAO: a analise do voo nao aprovou a missao (detalhes acima)"
exit $RESULTADO
