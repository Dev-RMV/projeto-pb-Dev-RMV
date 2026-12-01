"""
TP5, item 2: drone PX4 simulado, missao de waypoints e desvio de obstaculo, com um comando.

O launch sobe, EM SEQUENCIA:

  1. Gazebo Classic 11 (gzserver; a janela gzclient com gui:=true) com o mundo
     worlds/drone_obstaculo.world: chao plano e um muro atravessado na rota;
  2. o drone: o modelo iris_depth_camera do PX4 (quadricoptero Iris com uma camera de
     profundidade virada para a frente, que publica /camera/depth/image_raw pelo
     libgazebo_ros_camera.so), criado na origem do mundo;
  3. assim que o drone existe no Gazebo: o PX4 SITL (binario px4, que se liga ao plugin mavlink do
     modelo pela porta TCP 4560), o MAVROS (ponte MAVLink <-> ROS 2, UDP 14540 <-> 14580), o no
     missao_drone e, com bag:=<pasta>, um `ros2 bag record` da sessao;
  4. com encerrar:=true, o launch inteiro termina quando a missao acaba (fecha o bag).

O PX4 fica fora do workspace: e baixado e compilado uma vez pelo scripts/preparar_px4.sh (em
~/PX4-Autopilot, ou onde a variavel PX4_DIR ou o argumento px4_dir apontar). Ele roda numa
pasta limpa a cada vez (<ws>/log/tp5_extras/drone/px4), entao os parametros voltam ao padrao
do SITL mais os de PARAMETROS_PX4.

Parametros: config/drone.yaml (missao_drone) e config/drone_mavros.yaml (plugins do MAVROS).

No log, as linhas `FCU: EVENT <numero> with args ...` do MAVROS sao o relatorio de saude do PX4
(a interface de eventos, que o MAVROS nao traduz para texto). As marcadas como ERROR na conexao
e depois do pouso sao "sem estimativa de posicao" (antes de o EKF convergir), "sem sinal de
offboard" e "sem controle manual": esperadas aqui, nao impedem o arme nem o voo.

  ./scripts/preparar_px4.sh                                    # uma vez (~5 min)
  ros2 launch tp5_extras drone.launch.py                       # com a janela do Gazebo
  ros2 launch tp5_extras drone.launch.py gui:=false bag:=$HOME/bag_voo encerrar:=true
  ros2 launch tp5_extras drone.launch.py desviar:=false        # controle negativo: sem desvio
Depois, sem simulador:
  ros2 run tp5_extras analise_voo $HOME/bag_voo
"""

import os
import shutil

from ament_index_python.packages import get_package_share_directory, PackageNotFoundError
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess,
                            IncludeLaunchDescription, LogInfo, OpaqueFunction,
                            RegisterEventHandler, SetEnvironmentVariable)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from tp5_extras.ambiente import pasta_saida

# Topicos gravados no bag: estado e posicao do PX4 (MAVROS), os setpoints enviados, os topicos
# do no da missao e o /clock do Gazebo (tempo da simulacao: e a base de tempo da analise_voo).
# A imagem de profundidade inteira fica de fora (1,6 MB por quadro, a 10 Hz): vai a previa
# reduzida que o no publica a 2 Hz.
TOPICOS_BAG = ['/clock', '/mavros/state', '/mavros/extended_state',
               '/mavros/local_position/pose', '/mavros/local_position/velocity_local',
               '/mavros/setpoint_position/local', '/drone/estado', '/drone/distancia_frontal',
               '/drone/waypoints', '/drone/profundidade_previa']

# Parametros do PX4 trocados na partida (o rcS do SITL aplica as variaveis PX4_PARAM_<NOME>):
#   MPC_LAND_SPEED=0.4  velocidade de descida do pouso (padrao 0,7 m/s). A 0,7 m/s o toque no
#                       chao do Gazebo da um pico acima de 16 g num passo de 4 ms; o acelerometro
#                       simulado do PX4 (FIFO de int16, faixa de +-16 g) estoura e inverte o
#                       sinal, o EKF passa a achar que o drone cai a 1,2 m/s, o PX4 acelera os
#                       motores e o drone quica 0,6 m antes de pousar de vez (na maioria dos
#                       pousos de teste). A 0,4 m/s o pico fica em 6 g e o pouso sai limpo.
#   COM_RCL_EXCEPT=4    (bit 2) perda de controle manual ignorada no modo OFFBOARD. Nao ha
#                       radio nem joystick. No PX4 v1.16.2 o voo tambem se completa sem isto (a
#                       perda que ja existia no arme e ignorada), mas, se um QGroundControl com
#                       joystick virtual conectar e sair durante o voo, o padrao seria o
#                       failsafe de perda de controle (RTL) no meio da missao.
#   COM_OF_LOSS_T=2.0   tempo sem setpoints ate o failsafe do OFFBOARD (padrao 1 s). Quando o
#                       relogio de parede leva um ajuste para a frente (sincronizacao de hora;
#                       no WSL2 do projeto, 1,3 a 1,9 s a cada 32 s), o Gazebo acha que se
#                       atrasou e roda uns 0,5 s de simulacao de uma vez. O PX4 anda junto
#                       (lockstep) e, no relogio dele, os setpoints de 20 Hz chegam com um
#                       buraco desse tamanho: perto demais de 1 s. E a origem do aviso
#                       "Time jump detected" que o MAVROS e o PX4 imprimem durante o voo.
PARAMETROS_PX4 = {'MPC_LAND_SPEED': '0.4', 'COM_RCL_EXCEPT': '4', 'COM_OF_LOSS_T': '2.0'}

# O PX4 abre a conexao TCP com o plugin mavlink do Gazebo. No WSL2 com rede espelhada, conectar
# a uma porta ainda fechada nao e recusado: fica pendurado. Por isso o px4 so parte quando a
# porta 4560 ja esta em escuta (o drone ja foi criado no Gazebo).
ESPERAR_PORTA = 'until ss -ltn 2>/dev/null | grep -q ":4560 "; do sleep 0.2; done; exec "$0" "$@"'
URL_FCU = 'udp://:14540@127.0.0.1:14580'


def ligado(contexto, nome):
    """Devolve o argumento booleano do launch como bool."""
    return LaunchConfiguration(nome).perform(contexto).strip().lower() in ('true', '1')


def na_frente(variavel, pasta):
    """Devolve o valor da variavel de ambiente com a pasta na frente do que ja havia."""
    atual = os.environ.get(variavel, '')
    return pasta + (os.pathsep + atual if atual else '')


def montar(contexto):
    """Confere o PX4 compilado e monta as acoes (elas dependem do argumento px4_dir)."""
    share = get_package_share_directory('tp5_extras')
    px4_dir = os.path.abspath(os.path.expanduser(
        LaunchConfiguration('px4_dir').perform(contexto)))
    build = os.path.join(px4_dir, 'build', 'px4_sitl_default')
    plugins = os.path.join(build, 'build_gazebo-classic')
    modelos = os.path.join(px4_dir, 'Tools', 'simulation', 'gazebo-classic',
                           'sitl_gazebo-classic', 'models')
    modelo = os.path.join(modelos, 'iris_depth_camera', 'iris_depth_camera.sdf')
    camera = os.path.join(modelos, 'depth_camera', 'depth_camera.sdf')
    for arquivo in (os.path.join(build, 'bin', 'px4'),
                    os.path.join(plugins, 'libgazebo_mavlink_interface.so'),
                    os.path.join(modelos, 'iris', 'iris.sdf'), modelo, camera):
        if not os.path.exists(arquivo):
            raise RuntimeError(f'PX4 nao compilado em {px4_dir} (falta {arquivo}): rode '
                               './scripts/preparar_px4.sh')
    with open(camera) as fh:
        if 'libgazebo_ros_camera.so' not in fh.read():
            raise RuntimeError(f'{camera} foi gerado sem o plugin do ROS 2: apague '
                               f'{build} e rode ./scripts/preparar_px4.sh')
    bag = LaunchConfiguration('bag').perform(contexto)
    pasta_px4 = os.path.join(pasta_saida('drone'), 'px4')
    shutil.rmtree(pasta_px4, ignore_errors=True)
    os.makedirs(pasta_px4)

    ambiente = [
        SetEnvironmentVariable('GAZEBO_PLUGIN_PATH', na_frente('GAZEBO_PLUGIN_PATH', plugins)),
        SetEnvironmentVariable('GAZEBO_MODEL_PATH', na_frente('GAZEBO_MODEL_PATH', modelos)),
        SetEnvironmentVariable('LD_LIBRARY_PATH', na_frente('LD_LIBRARY_PATH', plugins)),
    ]
    try:
        # perfil Fast-DDS do projeto (so memoria compartilhada); sem o pacote, vale o do terminal
        perfil = os.path.join(get_package_share_directory('projeto_bloco'), 'config',
                              'fastdds_profile.xml')
        ambiente.append(SetEnvironmentVariable('FASTRTPS_DEFAULT_PROFILES_FILE', perfil))
    except PackageNotFoundError:
        pass

    # ---- 1. Gazebo ----
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(get_package_share_directory('gazebo_ros'),
                                                   'launch', 'gazebo.launch.py')),
        launch_arguments={'world': LaunchConfiguration('mundo'),
                          'gui': LaunchConfiguration('gui')}.items())

    # ---- 2. o drone, na origem do mundo (que vira a origem do referencial local do PX4) ----
    spawn = Node(package='gazebo_ros', executable='spawn_entity.py', output='screen',
                 arguments=['-file', modelo, '-entity', 'drone', '-x', '0', '-y', '0',
                            '-z', '0.2'])

    # ---- 3. PX4 SITL, MAVROS, missao e gravacao ----
    px4 = ExecuteProcess(
        name='px4', output='screen', cwd=pasta_px4,
        cmd=['bash', '-c', ESPERAR_PORTA, os.path.join(build, 'bin', 'px4'), '-d',
             os.path.join(build, 'etc')],
        additional_env={'PX4_SIM_MODEL': 'gazebo-classic_iris_depth_camera',
                        **{f'PX4_PARAM_{nome}': valor
                           for nome, valor in PARAMETROS_PX4.items()}})
    mavros = Node(package='mavros', executable='mavros_node', output='screen',
                  parameters=[os.path.join(get_package_share_directory('mavros'), 'launch',
                                           'px4_config.yaml'),
                              os.path.join(share, 'config', 'drone_mavros.yaml'),
                              {'fcu_url': URL_FCU}])
    missao = Node(package='tp5_extras', executable='missao_drone', output='screen',
                  parameters=[os.path.join(share, 'config', 'drone.yaml'),
                              {'desviar': ligado(contexto, 'desviar')}])
    depois = [px4, mavros, missao]
    if bag:
        depois.append(ExecuteProcess(cmd=['ros2', 'bag', 'record', '-o', bag] + TOPICOS_BAG,
                                     output='screen'))

    def depois_do_spawn(evento, _):
        if evento.returncode != 0:
            return [LogInfo(msg='[drone] o drone nao foi criado no Gazebo: encerrando'),
                    EmitEvent(event=Shutdown(reason='spawn do drone falhou'))]
        return [LogInfo(msg='[drone] 3/3 drone no Gazebo: subindo PX4, MAVROS, missao'
                            + (' e gravacao' if bag else ''))] + depois

    acoes = ambiente + [
        LogInfo(msg=f'[drone] 1/3 Gazebo (PX4 em {px4_dir})'),
        gazebo,
        LogInfo(msg='[drone] 2/3 spawn do drone (aguarda o gzserver)'),
        spawn,
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=depois_do_spawn)),
    ]
    # ---- 4. fim da missao encerra tudo (o ros2 bag record fecha o bag ao receber o SIGINT) ----
    if ligado(contexto, 'encerrar'):
        acoes.append(RegisterEventHandler(OnProcessExit(
            target_action=missao,
            on_exit=[LogInfo(msg='[drone] missao terminou: encerrando o launch'),
                     EmitEvent(event=Shutdown(reason='missao concluida'))])))
    return acoes


def generate_launch_description():
    """Declara os argumentos; as acoes saem de montar(), ja com o px4_dir resolvido."""
    share = get_package_share_directory('tp5_extras')
    return LaunchDescription([
        DeclareLaunchArgument('px4_dir',
                              default_value=os.environ.get('PX4_DIR', '~/PX4-Autopilot'),
                              description='pasta do PX4 compilado (scripts/preparar_px4.sh)'),
        DeclareLaunchArgument('mundo',
                              default_value=os.path.join(share, 'worlds',
                                                         'drone_obstaculo.world'),
                              description='mundo do Gazebo'),
        DeclareLaunchArgument('gui', default_value='true',
                              description='janela do Gazebo (gzclient)'),
        DeclareLaunchArgument('desviar', default_value='true',
                              description='desvio pela camera de profundidade (false = '
                                          'controle negativo, o drone bate no muro)'),
        DeclareLaunchArgument('bag', default_value='',
                              description='pasta do ros2 bag record da sessao ("" = nao grava)'),
        DeclareLaunchArgument('encerrar', default_value='false',
                              description='encerra o launch quando a missao termina'),
        OpaqueFunction(function=montar),
    ])
