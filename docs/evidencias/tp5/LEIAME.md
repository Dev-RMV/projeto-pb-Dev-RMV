# Evidências do TP5 (geradas em 30/11/2026, WSL2 Ubuntu 22.04 + ROS 2 Humble + Gazebo Classic 11)

Tudo aqui saiu dos scripts de reprodução do repositório, numa cópia limpa (layout de clone). Máquina: 24 núcleos, 31 GB, RTX 4070 Ti SUPER. Os gates G5.x citados são os da disciplina.

| Parte | Comando que gerou | Pasta |
|---|---|---|
| Sistema integrado do robô | `SEM_EXTRAS=1 ./scripts/reproduzir.sh gui:=false rviz:=false` | [`robo/`](robo/) |
| Item 1, MoveIt 2 (G5.1) | `FOTOS=1 RODADAS=5 ./scripts/reproduzir_tp5_extras.sh manipulador` | [`moveit/`](moveit/) |
| Item 2, drone PX4 (G5.6) | `GUI=false ./scripts/reproduzir_tp5_extras.sh drone` e, para o controle negativo, `DESVIAR=false bash scripts/tp5_drone.sh <pasta> false` | [`drone/`](drone/) |
| Item 3, PID × Behavioral Cloning (G5.2 a G5.4) | `./scripts/reproduzir_tp5_extras.sh conducao` | `dataset.md`, `histograma.png`, `pid.md`, [`conducao/`](conducao/) |
| Item 4, PPO e comparação (G5.5) | `./scripts/reproduzir_tp5_extras.sh ppo comparar` | `ppo-curva.png`, `barras.png`, `comparativo.md`, [`ppo/`](ppo/) |

`saida_robo.txt`, `saida_manipulador_drone.txt` e `saida_drone_controle_negativo.txt` são as saídas de terminal dessas execuções.

`saida_reproduzir_clone_limpo.txt` é a saída de uma **segunda execução, do comando inteiro** (`./scripts/reproduzir.sh`, com as janelas), numa cópia nova do repositório e com o venv do PPO criado pelo script: código de saída 0 em 70 min. Os números dela não são os das tabelas (robô, MoveIt com 3 rodadas, drone e Behavioral Cloning variam de uma execução para outra); a avaliação do PPO saiu idêntica à desta pasta. Nessa execução o treino do PPO levou 47 min 35 s, com a placa de vídeo dividida com outro programa.

## Sistema integrado do robô (`robo/`)

| Arquivo | O que mostra |
|---|---|
| `bag_patrulha/` | **O bag da sessão**: 88 s, 11 046 mensagens em 14 tópicos, 7,0 MiB. Reproduzir: `ros2 bag play docs/evidencias/tp5/robo/bag_patrulha --clock` |
| `bag_info.txt` | Saída de `ros2 bag info` desse bag |
| `patrulha.csv` | Uma linha por posto: duração do trecho, erro de posição e de orientação, disparo e tempo até o disparo |
| `validacao.txt` / `.json` | Resultado do `analise_bag` sobre a reprodução offline: 5 de 5 postos, 3 de 3 disparos, 9,65 m em 85,6 s, erro do AMCL de 6,8 cm em média (máximo 10,7 cm), obstáculo a 0,474 m, robô parado em 0,23 s por 2,07 s; `RESULTADO: APROVADO` |
| `trajetoria.png` | **Gráfico da trajetória gerado do bag**, com os cinco postos, a pausa e os obstáculos fora do mapa |
| `pausa_obstaculo.png` | Distância frontal, velocidade e estado da behavior tree no tempo |
| `reproduzir.log` | Log de todos os nós do `navegacao.launch.py` |

## Item 1: MoveIt 2 (`moveit/`)

| Arquivo | O que mostra |
|---|---|
| `cinematica_inversa.txt` | `/compute_ik` para a coleta, os 3 destinos e duas poses de controle: as 4 válidas voltam à pose pedida com erro de 0,00 mm pela cinemática direta; dentro do anteparo há solução sem checar colisão e `NO_IK_SOLUTION` checando; fora de alcance, nenhuma. O planejador recusa a pose dentro do anteparo (`FAILURE (99999)`) |
| `poses_destino.txt` / `.csv` | As **3 poses destino**, 5 rodadas sem e 5 com o anteparo: 60 de 60 trechos planejados e executados; por trecho, tempo de planejamento, pontos e comprimento; a tabela final dá a faixa de cada trecho. Um trecho saiu na 2ª tentativa |
| `pegar_e_soltar.txt` | **Pick-and-place**: 3 peças × 11 passos, todos com sucesso; `pecas entregues nos suportes: 3 de 3` |
| `controladores.txt` | `ros2 control list_controllers` e `list_hardware_components` com o sistema no ar: os três controladores ativos sobre `mock_components/GenericSystem` |
| `rviz_ik_*.jpg` | Cinemática inversa no RViz2: a solução do `/compute_ik` como um braço transparente em cada pose, com o braço de verdade ainda no `ready` |
| `rviz_pose_destino_*.jpg` | Uma captura por pose destino, com o anteparo na cena e o **rastro** do caminho planejado |
| `rviz_cena_inicial.jpg`, `rviz_levar_peca_*.jpg`, `rviz_cena_final.jpg` | O pick-and-place: cena inicial, cada peça (anexada à mão, em rosa) sendo levada por cima do anteparo e as três peças nos suportes |
| `rviz_janela_inteira.jpg` | A janela inteira do RViz2, com o painel MotionPlanning |
| `manipulador.log` | Log de todos os processos do `manipulador.launch.py` (inclui as mensagens do `move_group` sobre os planos recusados) |

As capturas foram tiradas pelo próprio nó, com o RViz2 num servidor X virtual (`xvfb-run`); as demais mostram só a área 3D.

## Item 2: drone PX4 (`drone/`)

| Arquivo | O que mostra |
|---|---|
| `bag_voo/` | **O bag da missão**: 77 s, 7 966 mensagens em 10 tópicos, 2,9 MiB |
| `bag_info.txt` | Saída de `ros2 bag info` |
| `resumo_voo.txt` / `.json` | Análise do bag, sem simulador: 4 de 4 waypoints (erros de 0,078, 0,021, 0,064 e 0,051 m), 49,82 m em 63,2 s, altitude máxima de 5,62 m, um desvio disparado pela câmera com a leitura em 3,97 m, trajetória a 1,617 m do muro (por cima do topo), pouso e desarme; `RESULTADO: APROVADO` |
| `trajetoria_3d.png` | Trajetória 3D gerada do bag, com os waypoints numerados, o muro e o trecho do desvio |
| `altitude_distancia.png` | Altitude e profundidade à frente no tempo, com o desvio sombreado |
| `drone.log` | Log do `drone.launch.py` (Gazebo, PX4, MAVROS, missão, gravação) |
| `controle_negativo/` | O mesmo voo com `desviar:=false`: nenhum desvio, o drone bate no muro (distância 0 m), nenhum waypoint alcançado, missão abortada; `RESULTADO: REPROVADO`. O bag desse voo não foi copiado (só o `bag_info.txt`) |

## Item 3: PID × Behavioral Cloning

| Arquivo | O que mostra |
|---|---|
| `dataset.md`, `histograma.png` | **O dataset** (G5.2): 1000 quadros, 5 episódios, piloto `pid+perturbacao`; distribuição da direção e da posição na faixa |
| `conducao/acoes.csv` | As 1000 linhas do dataset: arquivo do quadro, episódio, semente, passo, direção (rótulo), ângulo das rodas, direção aplicada, acelerador, velocidade, desvio, rumo, se o volante estava sendo empurrado e o piloto. Os quadros (28 MB) são gerados pelo script e não estão versionados |
| `conducao/dataset_amostras.jpg` | 24 quadros do dataset |
| `pid.md` | **O PID medido** (G5.3): resumo da régua (10 episódios) e a varredura de 15 configurações de ganhos |
| `conducao/bc.keras`, `bc_treino.json`, `bc_tabela.txt`, `bc_curvas.png` | A CNN treinada, a configuração do treino, o erro de validação contra as linhas de base e as curvas |
| `conducao/pid.csv`, `bc.csv`, `constante.csv` e os `*_resumo.md` | **A régua** (G5.4): uma linha por episódio (sementes 100 a 109) para o PID, o BC e o volante parado |
| `conducao/pid_empurrao.csv`, `bc_empurrao.csv`, `traj_*.csv`, `empurrao.png` | O empurrão no volante: 10 episódios de cada controlador e o desvio lateral passo a passo da semente 100 |
| `conducao/bc_sem_perturbacao*.csv` e `conducao/sem_perturbacao/` | O mesmo BC treinado com o piloto sem perturbação: dataset, treino e régua (6 de 10 rotas; 0 de 10 com o empurrão) |
| `comparativo.md` | Tabela PID × BC × PPO com o intervalo de Wilson e a lista dos pares que 10 episódios não separam |

Números da régua: PID 10/10 rotas, 0 colisões, 38,1 km/h, erro lateral 0,038 m; BC 10/10, 0, 38,0 km/h, 0,084 m; volante parado 0/10.

## Item 4: PPO

| Arquivo | O que mostra |
|---|---|
| `ppo-curva.png` | **Curva de treino** (G5.5): recompensa e taxa de batidas ao longo dos 300 288 passos, com a avaliação do modelo e das linhas de base |
| `ppo/treino.log`, `progresso.txt`, `treino.json` | O treino: uma linha por minuto com os passos/s; 300 288 passos em 16 min 19 s (306,7 passos/s), rede na GPU, 8 simuladores |
| `ppo/monitor.csv` | Um episódio de treino por linha (13 022): recompensa, duração e se bateu |
| `ppo/modelo_final.zip`, `config_ambiente.json`, `checkpoints.txt` | **O modelo** (versionado), a configuração exata do ambiente e a lista dos checkpoints gravados a cada 20 mil passos |
| `ppo/avaliacao/` | PPO × aleatória × IDLE em 10 episódios (sementes 1000 a 1009): um CSV por política e o resumo |
| `ppo/avaliacao_50/` | As mesmas políticas em 50 episódios, mais o PPO sorteando a ação |
| `barras.png` | **Gráfico de barras** PID × BC × PPO, um simulador por coluna, com as linhas de base e o intervalo de 95% de Wilson |

Números: PPO 9/10 concluídos e 1/10 colisão (36/50 e 14/50); IDLE 1/10 (4/50); aleatória 0/10 (0/50).

## O que não está aqui

- O vídeo da demo: link em `ARTEFATOS.md` (marcador `PB:VIDEO-TP5`).
- Os quadros do dataset e os checkpoints do PPO: gerados pelos scripts em `ros2_ws/log/tp5_extras/`.
- A etapa `conducao` foi executada cinco vezes e a `ppo` três (contando a execução do clone novo); os arquivos desta pasta são os da rodada das evidências, a penúltima de cada uma. O que variou entre as execuções está no relatório (seções 5.4 e 5.5).
