# Evidências do TP2 (geradas em 28/09/2026, WSL2 Ubuntu 22.04 + ROS 2 Humble, CPU)

Detector: YOLOv8s treinado para a classe `alvo` (`ros2_ws/src/projeto_bloco/modelos/alvo_yolov8s_640.pt`). Vídeo de entrada: `ros2_ws/midia/alvos_dv20.mp4`, com o robô andando e girando num campo de tiro com 5 alvos.

| Arquivo | O que mostra |
|---|---|
| `reproduzir_saida.txt` | Saída completa do `./scripts/reproduzir.sh` num clone limpo: build, nós, interfaces (`ros2 interface list`), action e serviço no ar. **Action client**: cada feedback (estado, progresso, erro, pan/tilt) e o result com métricas de um goal que termina em DISPARO, mais um 2º goal **cancelado** no meio. **Parâmetros**: `ros2 param get/set/load/dump`, com troca de limiar, frequência (10 → 3 → 2 → 10 Hz medidos), tamanho de entrada e modelo (alvos → YOLO11n → alvos) em execução, e valores inválidos recusados |
| `engajamentos.csv` | Results registrados pelo action client (uma linha por goal) |
| `mira_estados.jpg` | `/torre/visao`: a mira da torre em MIRANDO → TRAVADO → DISPARO (a barra de baixo é o progresso do feedback) |
| `rastreamento_yolo_kalman.jpg` | `/vision/rastreamento`: os 5 alvos detectados, com id do ByteTrack e confiança; trilha branca = centro bruto do YOLO, colorida = filtro de Kalman (à direita, durante um giro do robô) |
| `tf_frames.pdf` | `ros2 run tf2_tools view_frames` com o `tp2.launch.py` no ar: árvore de frames do URDF (torre dinâmica pelo `/joint_states`) |
| `gazebo_camera_simulada.png` | Câmera simulada no Gazebo 11 (plugin do URDF, 70°), vendo os alvos e a bola do mundo `alvos.world`. O detector treinado **não** reconhece esses alvos: são 4 anéis geométricos, diferentes da arte usada no treino |
| `terminais_servidor_cliente.png` | Servidor e cliente da action rodando juntos, em dois terminais (04/12/2026). Em cima, `ros2 launch projeto_bloco tp2.launch.py`, com o `servidor_engajar` registrando o goal aceito e o goal concluído; embaixo, `ros2 run projeto_bloco cliente_engajar`, com os 10 feedbacks (MIRANDO → TRAVADO → DISPARO) e o result: DISPARO no alvo #3 em 0,9 s, erro final de 5,8 px |
| `rviz_urdf.jpg` | RViz2 com a configuração `rviz/tp2.rviz` (`tp2.launch.py rviz:=true`, 04/12/2026): o URDF do robô (`RobotModel`) com as esteiras, o mastro do lidar, a câmera e a torre, os eixos do TF e, à esquerda, as imagens `/torre/visao` e `/vision/rastreamento`, logo depois de um engajamento |
| `quadros_camera.txt` | Chegada dos quadros de `/camera/image_raw` aos assinantes, medida em 04/12/2026 com o `tp2.launch.py` no ar: 4501 de 4501 quadros em 150 s e 18 001 de 18 001 em 600 s, sem nenhum intervalo acima de 44 ms. Fecha a perda periódica registrada no diário em 28/09 como não reproduzida com o perfil atual do Fast-DDS |
| `treino_alvo_yolov8s_640/` | Treino do detector (YOLOv8s 640, 100 épocas, 28/09/2026) sobre `datasets/alvos/`: `results.csv` e `results.png` (curvas por época), matrizes de confusão, curvas de precisão e recall, mosaicos de treino e de validação, `args.yaml` (configuração), `treino.log` (saída do treino), `comparacao_dv20.json` (nitidez e ruído medidos no quadro real da câmera, no render limpo e no render degradado) e `analise/` (convergência, recall por categoria, erro de mira, limiar de confiança e linha do tempo no vídeo de teste). Código em `scripts/alvos/treino/`; os pesos são o `alvo_yolov8s_640.pt` do pacote |

As capturas dos dois terminais e do RViz foram feitas em 04/12/2026, com o código como está na entrega final, num servidor X virtual (`xvfb-run`), porque as janelas do WSLg não saem em captura de tela.
