# tp5_extras

Os quatro itens do TP5 que nao fazem parte do Robo Sniper (`projeto_bloco*`): um braco com
MoveIt 2, um drone PX4 simulado, a comparacao PID x Behavioral Cloning no MetaDrive e um agente
PPO no highway-env. O pacote mora no mesmo workspace e entra no `colcon build`; os dois primeiros
itens sao nos do ROS 2 com launch file proprio, os dois ultimos rodam em venvs proprios e nao
criam nos.

| Item do TP5 | Subpacote | Executaveis | Launch |
|---|---|---|---|
| 1. Manipulacao 3D com MoveIt 2 | `manipulacao/` | `cena_manipulador`, `poses_destino`, `pegar_e_soltar` | `manipulador.launch.py` |
| 2. Validacao, opcao B (drone PX4) | `drone/` | `missao_drone`, `analise_voo` | `drone.launch.py` |
| 3. Behavioral Cloning x PID | `conducao/` | `coletar_bc`, `histograma_bc`, `treinar_bc`, `avaliar_conducao` | - |
| 4. PPO e comparacao final | `reforco/`, `comparativo.py` | `treinar_ppo`, `avaliar_ppo`, `comparar_controles` | - |

Tudo de uma vez, na raiz do repositorio (instala o que faltar dos venvs e do PX4):

```bash
./scripts/reproduzir_tp5_extras.sh                         # as cinco etapas, ~31 min com a placa de vídeo livre
./scripts/reproduzir_tp5_extras.sh manipulador             # so uma (manipulador, drone,
./scripts/reproduzir_tp5_extras.sh conducao ppo comparar   #  conducao, ppo, comparar)
DISPOSITIVO=cpu ./scripts/reproduzir_tp5_extras.sh conducao ppo
```

As saidas ficam em `ros2_ws/log/tp5_extras/<etapa>/`; as da rodada do relatorio estao em
`docs/evidencias/tp5/`.

## Dependencias

| O que | Onde | Como chega |
|---|---|---|
| MoveIt 2, configuracao do Panda, ros2_control, MAVROS | apt (`ros-humble-*`) | `scripts/setup.sh` |
| PX4 Autopilot v1.16.2 (SITL + plugins do Gazebo Classic) | `~/PX4-Autopilot` (ou `$PX4_DIR`) | `scripts/preparar_px4.sh` (clone raso e compilacao) |
| MetaDrive 0.4.3, TensorFlow 2.21 / Keras, simple-pid | venv `ros2_ws/.venv_tp4` (o do `tp4_extras`, mais o simple-pid) | `requirements_tp5_extras.txt` |
| PyTorch 2.14, Stable Baselines3 2.9.2, highway-env 1.12.1 | venv `ros2_ws/.venv_tp5_rl` | `requirements_tp5_rl.txt` |

Sao dois venvs porque o TensorFlow e o PyTorch fixam versoes diferentes das bibliotecas CUDA do
pip. Os executaveis de `conducao/` e `reforco/` rodam com o Python do sistema (`ros2 run`) e poem
o venv deles na frente do `sys.path` ao importar o subpacote; os nos de `manipulacao/` e
`drone/` usam so o Python do sistema.

**GPU e CPU.** `treinar_bc` (Keras) e `treinar_ppo` (PyTorch) aceitam
`--dispositivo auto|gpu|cpu`: `auto`, o padrao, usa a GPU quando a biblioteca a encontra e a CPU
caso contrario. Com placa NVIDIA o `setup.sh` instala o TensorFlow com o extra `and-cuda` e o
PyTorch com CUDA; sem placa, as variantes so de CPU.

## 1. Manipulacao com MoveIt 2 (`manipulacao/`)

O braco e o **Panda**, com a configuracao pronta do pacote `moveit_resources_panda_moveit_config`
(URDF, SRDF, limites, cinematica KDL e controladores). O que e deste pacote: o launch, a cena, as
poses e os nos, que sao clientes das acoes e dos servicos do `move_group`.

```
manipulador.launch.py
  robot_state_publisher (URDF do Panda) + TF world -> panda_link0
  ros2_control_node, hardware SIMULADO (mock_components/GenericSystem)
     joint_state_broadcaster -> /joint_states
     panda_arm_controller   JointTrajectoryController  (acao follow_joint_trajectory)
     panda_hand_controller  GripperActionController    (acao gripper_cmd)
  move_group   OMPL (planejamento) + KDL (cinematica inversa) + FCL (colisao)
     /move_action  /execute_trajectory  /compute_cartesian_path
     /compute_ik  /compute_fk  /apply_planning_scene  /get_planning_scene
  RViz2 (rviz/manipulador.rviz): MotionPlanning com o rastro do plano, a postura da IK e as poses
  roteiro:  poses_destino  ->  pegar_e_soltar          (clientes do move_group)
```

O cenario (`cenario.py`) e uma bancada de reposicao de alvos: tres pecas de um lado, tres
suportes de alturas diferentes do outro e um anteparo no meio. Todos sao **Collision Objects**
declarados na cena de planejamento.

```bash
ros2 launch tp5_extras manipulador.launch.py                 # roteiro completo, com RViz2
ros2 launch tp5_extras manipulador.launch.py roteiro:=cena   # so a cena: mexa no braco pelo RViz2
ros2 launch tp5_extras manipulador.launch.py roteiro:=pegar rviz:=false encerrar:=true
# com o launch no ar (roteiro:=cena ou nenhum), em outro terminal com source ros2_ws/ambiente.sh:
ros2 run tp5_extras poses_destino --ros-args -p rodadas:=3
ros2 run tp5_extras pegar_e_soltar
ros2 control list_controllers
```

| Executavel | Faz |
|---|---|
| `cena_manipulador` | poe ou tira os Collision Objects (`acao:=adicionar|remover`, `anteparo:=`, `pecas:=`) |
| `poses_destino` | (1) cinematica inversa das poses pelo `/compute_ik`, conferida pela direta (`/compute_fk`) e mostrada no RViz2 como um braco transparente na pose destino; duas poses de controle: dentro do anteparo (ha solucao de IK, mas nenhuma sem colisao) e fora de alcance; (2) vai da coleta a cada uma das 3 poses destino e volta, `rodadas` vezes sem e com o anteparo, e tabela a faixa do comprimento e do tempo de planejamento |
| `pegar_e_soltar` | pick-and-place das 3 pecas, 11 passos cada: abrir, ir para cima da peca, descer em linha reta, **anexar** a peca a mao, fechar, subir, levar para cima do suporte contornando o anteparo, descer, abrir, **soltar**, recuar |

Planejar e executar sao passos separados: o plano vem do `/move_action` com `plan_only` e a
trajetoria e entregue ao `/execute_trajectory`, que a manda ao `panda_arm_controller`. As descidas
e subidas usam o `/compute_cartesian_path` (linha reta, com colisao conferida). Para mover o braco
com o mouse no RViz2: display MotionPlanning > Planning Request > marque *Query Goal State*,
ferramenta *Interact*, arraste o marcador e use *Plan & Execute* na aba Planning.

Saidas (parametro `saida`): `cinematica_inversa.txt`, `poses_destino.txt`, `poses_destino.csv`,
`pegar_e_soltar.txt`. Com `FOTOS=1 ./scripts/reproduzir_tp5_extras.sh manipulador` o RViz2 roda
num X virtual e as capturas vao para `manipulador/fotos/`.

## 2. Drone PX4 (`drone/`)

Opcao B da validacao do TP5: PX4 Autopilot com ROS 2 em simulacao, missao de waypoints, desvio de
obstaculo em 3D com sensor de profundidade e a sessao em `ros2 bag`. O drone nao faz parte do
Robo Sniper; e a versao "hello world" do item.

```
drone.launch.py
  Gazebo Classic 11 (worlds/drone_obstaculo.world: chao + muro de 0,4 x 6 x 4 m na rota)
  drone = modelo iris_depth_camera do PX4
     libgazebo_ros_camera.so -> /camera/depth/image_raw (848 x 480, 32FC1 em metros, 10 Hz)
     plugin mavlink do PX4  <-- TCP 4560 -->  PX4 SITL v1.16.2 (binario px4)
  MAVROS  <-- MAVLink, UDP 14540/14580 -->  PX4        (ponte MAVLink <-> ROS 2)
  missao_drone: /mavros/state, /mavros/local_position/pose, profundidade
                -> /mavros/setpoint_position/local (OFFBOARD), /mavros/set_mode, /mavros/cmd/arming
                -> /drone/estado, /drone/distancia_frontal, /drone/waypoints, /drone/profundidade_previa
  ros2 bag record (bag:=pasta)            encerrar:=true fecha tudo ao fim da missao
```

O PX4 fica fora do workspace: `./scripts/preparar_px4.sh` clona a tag v1.16.2 em `~/PX4-Autopilot`
(ou `$PX4_DIR`), cria um venv so para a compilacao e compila o binario `px4` e os plugins do
Gazebo Classic (cerca de 5 min, 2 GB). Nao usa sudo e nao instala o Gazebo novo.

```bash
./scripts/preparar_px4.sh                                    # uma vez
ros2 launch tp5_extras drone.launch.py                       # com a janela do Gazebo
ros2 launch tp5_extras drone.launch.py gui:=false bag:=$HOME/bag_voo encerrar:=true
ros2 bag info $HOME/bag_voo
ros2 run tp5_extras analise_voo $HOME/bag_voo --saida $HOME/analise_voo    # sem simulador
ros2 launch tp5_extras drone.launch.py desviar:=false        # controle negativo: bate no muro
```

| Executavel | Faz |
|---|---|
| `missao_drone` | maquina de estados a 20 Hz: espera o PX4 e a camera, pede o OFFBOARD e arma, decola a 2,5 m e, para cada waypoint de `config/drone.yaml`, gira a camera para ele, voa a 2 m/s e paira ate ficar 1 s dentro de 0,3 m; no fim pede o AUTO.LAND e sai com codigo 0 quando o PX4 desarma. **Desvio:** a menor profundidade da janela central da imagem abaixo de 4 m para o setpoint e o faz subir ate a janela ficar livre, mais 1 m de folga; o drone atravessa por cima e desce para o waypoint. O no nao conhece o obstaculo, so o que a camera ve |
| `analise_voo` | le o bag direto (rosbag2_py, sem reproduzir): `trajetoria_3d.png` (caminho, waypoints, obstaculo, trecho do desvio), `altitude_distancia.png` e `resumo_voo.txt`/`.json`; aprova a missao se todos os waypoints foram alcancados, houve desvio disparado pela camera, a trajetoria ficou longe do obstaculo e o drone pousou |

Parametros do PX4 trocados pelo launch (variaveis `PX4_PARAM_*`): `MPC_LAND_SPEED` 0,4 (pouso mais
lento: a 0,7 m/s o toque no chao estoura o acelerometro simulado e o drone quica),
`COM_RCL_EXCEPT` 4 (sem radio, a falta de controle manual nao interrompe o OFFBOARD) e
`COM_OF_LOSS_T` 2 s. O MAVROS sobe com seis plugins (`config/drone_mavros.yaml`). As linhas
`FCU: EVENT ...` em nivel de erro no log sao eventos do PX4 que o MAVROS nao traduz (sem posicao
antes de o estimador convergir, sem controle manual); sao esperadas.

## 3. Behavioral Cloning x PID no MetaDrive (`conducao/`)

Cenario unico para coletar, treinar e medir (`estrada.py`): mapa `SCSCS` (reta, curva, reta,
curva, reta, com as curvas sorteadas pela semente), 3 faixas, carro na do meio, **sem trafego**,
camera RGB 160 x 120. O acelerador e um proporcional sobre a velocidade (alvo 40 km/h), o mesmo
para todos os controladores: a comparacao mede a direcao.

| Executavel | Faz |
|---|---|
| `avaliar_conducao` | a regua: N episodios (10) nas sementes 100 a 109 para o controlador `pid`, `bc` ou `constante`; grava uma linha por episodio (concluiu, colidiu, saiu_da_pista, vel_media, passos, recompensa, fracao_rota, erro lateral, variacao da direcao) e o resumo com o intervalo de Wilson. `--empurrao 0.06` forca o volante do passo 40 ao 49; `--trajetoria` grava o primeiro episodio passo a passo; `--figura` desenha as trajetorias; `--varrer` mede 15 conjuntos de ganhos do PID |
| `coletar_bc` | dataset: 1000 quadros (um a cada 0,2 s) com a velocidade e a direcao comandada, sementes 0, 1, 2... O piloto e automatico (o PID); por padrao o coletor empurra o volante de tempos em tempos e grava como rotulo a correcao do PID (`--perturbar 0` desliga) |
| `histograma_bc` | `dataset.md` e `histograma.png`: distribuicao da direcao, quadros por episodio, piloto, posicao na faixa |
| `treinar_bc` | CNN de regressao em Keras (3 blocos Conv + BatchNormalization, Dense(64), Dropout, saida linear), validacao no ultimo episodio, linhas de base "sempre a media" e "sempre zero"; GPU ou CPU |

O **PID** (`pid.py`, biblioteca simple-pid) le do simulador o desvio do carro em relacao ao centro
da faixa: Kp 0,6, Ki 0, Kd 0,25, com o `dt` do simulador (0,1 s). O **BC** so ve a camera.

```bash
ros2 run tp5_extras avaliar_conducao --varrer
ros2 run tp5_extras coletar_bc && ros2 run tp5_extras histograma_bc
ros2 run tp5_extras treinar_bc                       # --dispositivo auto|gpu|cpu
ros2 run tp5_extras avaliar_conducao --controlador pid
ros2 run tp5_extras avaliar_conducao --controlador bc
ros2 run tp5_extras avaliar_conducao --controlador constante --direcao 0.0
```

Sem o ROS: `PYTHONPATH=ros2_ws/src/tp5_extras ros2_ws/.venv_tp4/bin/python -m tp5_extras.conducao.avaliar --controlador pid`.
A camera do MetaDrive precisa de um servidor X (WSLg, ou `xvfb-run -a`).

## 4. PPO no highway-env e a comparacao (`reforco/`, `comparativo.py`)

| Executavel | Faz |
|---|---|
| `treinar_ppo` | PPO (`MlpPolicy`, Stable Baselines3) no `highway-fast-v0` por 300 mil passos, com 8 copias do simulador em paralelo, checkpoint a cada 20 mil passos, retomada (`--retomar`) e uma linha de progresso por minuto com os passos/s; `--medir N` compara os passos/s na CPU e na GPU |
| `avaliar_ppo` | o modelo (acao mais provavel) contra a politica **aleatoria** e o **IDLE** nos mesmos episodios (sementes 1000 a 1009; `--episodios 50`); grava os CSVs, o resumo e a curva de treino (`ppo_curva.png`) |
| `comparar_controles` | junta os CSVs do MetaDrive e do highway-env: `comparativo.md` e `barras.png`, um simulador por coluna, taxas com o intervalo de 95% de Wilson |

O PID e o BC rodam no MetaDrive, sem trafego; o PPO roda no highway-env, com 20 carros. As barras
so se comparam dentro do mesmo simulador, cada controlador contra as linhas de base dele.

## Limitacoes

- O braco e o Panda de referencia, com hardware simulado e sem fisica: a garra nao sente a peca
  e nada cai; o que leva a peca e a anexacao na cena de planejamento.
- O dataset do BC e pilotado pelo PID, que le o estado do simulador. O BC so foi medido no
  simulador, em estradas sem trafego e sem cruzamentos.
- PID/BC e PPO estao em simuladores diferentes: nao ha um numero unico que ordene os tres.
- A regua da conducao e a do PPO seguem o desenho dos exemplos da disciplina (`aula18-pid-bc`,
  `aula18-ppo` e `aula19-comparativo`): mesmas colunas, mesmas sementes e mesmo cenario.
