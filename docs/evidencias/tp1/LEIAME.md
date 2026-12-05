# Evidências do TP1 (geradas em 04/12/2026, WSL2 Ubuntu 22.04 + ROS 2 Humble, CPU)

O TP1 foi entregue em 28/08/2026 sem pasta de evidências. Estas foram geradas em 04/12/2026, para atender ao retorno do professor, com os três nós do TP1 como estão no repositório na entrega final: `camera_publisher`, `color_segmenter` e `face_features`, subidos por `ros2 launch projeto_bloco projeto_bloco.launch.py show:=true` sobre o vídeo `ros2_ws/midia/demo.mp4` (768×432, 12 fps, blocos de 5 s que alternam a bola azul e cenas com pessoas).

| Arquivo | O que mostra |
|---|---|
| `ros2_doctor.txt` | Saída do `ros2 doctor` (`All 4 checks passed`) e do `ros2 doctor --report`: plataforma (kernel do WSL2), middleware (`rmw_fastrtps_cpp`) e distribuição (`humble`). O aviso `Fail to call PackageCheck class functions` é da checagem de versões dos pacotes, que não rodou nesta máquina; as outras quatro passaram. A seção de rede do relatório foi retirada do arquivo, porque lista os endereços IP e MAC da máquina |
| `colcon_build.txt` | O workspace compilando: `colcon build` numa cópia de `ros2_ws/src` sem `build`, `install` nem `log`, só com o ROS 2 no ambiente. Cinco pacotes em 24,3 s, sem avisos; em seguida, o `colcon list` |
| `execucao.txt` | Com o launch do TP1 no ar: `ros2 node list` (os três nós), `ros2 topic list -t`, os dois serviços, `ros2 topic hz /camera/image_raw` (12,0 Hz, a taxa do vídeo) e uma chamada a `/vision/status` e a `/vision/face_status` |
| `janelas_bola.jpg` | As janelas em execução no bloco da bola: `segmentado` (em cima, à esquerda) com dois objetos azuis, cada um com caixa, contorno e rótulo; `mascara` (em cima, à direita) com as duas regiões pintadas na cor da faixa; `rostos` (embaixo, à esquerda) com `rostos: 0`; e, embaixo à direita, um terminal chamando os dois serviços em laço |
| `janelas_rosto.jpg` | As mesmas janelas no bloco das pessoas: `rostos` com um rosto detectado (retângulo do Haar, olhos e keypoints ORB) e `segmentado` com `objetos: 0` |
| `janelas_dois_rostos.jpg` | Outra cena do bloco das pessoas, com dois rostos detectados |

As capturas foram feitas num servidor X virtual (`xvfb-run`, 1600×950) e fotografadas com `import -window root`, porque as janelas do WSLg não saem em captura de tela. Sem gerenciador de janelas, elas aparecem sem barra de título; a posição de cada uma é a descrita na tabela. As três capturas e o `execucao.txt` são da mesma execução.
