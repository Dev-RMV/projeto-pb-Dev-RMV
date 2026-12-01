"""
TP5, item 1: manipulacao com MoveIt 2 no braco Panda, tudo com um comando.

O launch sobe:

  1. robot_state_publisher (URDF do Panda) e o TF fixo world -> panda_link0;
  2. ros2_control: controller_manager com hardware SIMULADO (mock_components/GenericSystem) e os
     controladores joint_state_broadcaster, panda_arm_controller (JointTrajectoryController) e
     panda_hand_controller (GripperActionController);
  3. move_group: planejamento (OMPL), cinematica inversa (KDL), verificacao de colisao e a
     entrega das trajetorias aos controladores;
  4. RViz2 com rviz/manipulador.rviz (display MotionPlanning com o rastro do caminho planejado,
     a postura da cinematica inversa e os marcadores das poses destino);
  5. o roteiro escolhido em `roteiro`:
       completo  poses_destino (cinematica inversa + 3 poses com e sem o anteparo) e depois
                 pegar_e_soltar (pick-and-place de 3 pecas)                       [padrao]
       poses     so o poses_destino
       pegar     so o pegar_e_soltar
       cena      so poe os Collision Objects na cena (para mexer no braco pelo RViz2)
       nenhum    nada: so o MoveIt no ar
  6. com encerrar:=true, o launch termina quando o roteiro acaba.

A configuracao do braco (URDF, SRDF, limites, cinematica e controladores) e a do pacote
moveit_resources_panda_moveit_config; a cena, as poses e os nos sao deste pacote.

  ros2 launch tp5_extras manipulador.launch.py
  ros2 launch tp5_extras manipulador.launch.py roteiro:=cena
  ros2 launch tp5_extras manipulador.launch.py roteiro:=pegar rviz:=false encerrar:=true \
      saida:=$HOME/manipulador
Outro terminal (source ros2_ws/ambiente.sh):
  ros2 run tp5_extras pegar_e_soltar
  ros2 control list_controllers
"""

import os

from ament_index_python.packages import get_package_share_directory, PackageNotFoundError
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, LogInfo, RegisterEventHandler,
                            SetEnvironmentVariable)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    share = get_package_share_directory('tp5_extras')
    panda = get_package_share_directory('moveit_resources_panda_moveit_config')
    roteiro = LaunchConfiguration('roteiro')
    encerrar = LaunchConfiguration('encerrar')

    def se(expressao):
        return IfCondition(PythonExpression(expressao))

    argumentos = [
        DeclareLaunchArgument('roteiro', default_value='completo',
                              description='completo, poses, pegar, cena ou nenhum'),
        DeclareLaunchArgument('rviz', default_value='true', description='RViz2'),
        DeclareLaunchArgument('rviz_config',
                              default_value=os.path.join(share, 'rviz', 'manipulador.rviz')),
        DeclareLaunchArgument('rodadas', default_value='3',
                              description='rodadas das 3 poses, sem e com o anteparo'),
        DeclareLaunchArgument('velocidade', default_value='0.5',
                              description='fracao da velocidade maxima das juntas (0 a 1)'),
        DeclareLaunchArgument('saida', default_value='',
                              description='pasta dos relatos em texto ("" = nao grava)'),
        DeclareLaunchArgument('fotos', default_value='',
                              description='pasta das capturas da tela (so com X virtual)'),
        DeclareLaunchArgument('encerrar', default_value='false',
                              description='encerra o launch quando o roteiro termina'),
    ]

    # perfil Fast-DDS do projeto (so memoria compartilhada), se o pacote do robo estiver no
    # workspace e a variavel ainda nao estiver definida
    ambiente = []
    if 'FASTRTPS_DEFAULT_PROFILES_FILE' not in os.environ:
        try:
            perfil = os.path.join(get_package_share_directory('projeto_bloco'), 'config',
                                  'fastdds_profile.xml')
            if os.path.isfile(perfil):
                ambiente.append(SetEnvironmentVariable('FASTRTPS_DEFAULT_PROFILES_FILE', perfil))
        except PackageNotFoundError:
            pass

    moveit = (
        MoveItConfigsBuilder('moveit_resources_panda')
        .robot_description(file_path='config/panda.urdf.xacro',
                           mappings={'ros2_control_hardware_type': 'mock_components'})
        .robot_description_semantic(file_path='config/panda.srdf')
        .trajectory_execution(file_path='config/gripper_moveit_controllers.yaml')
        .planning_pipelines(pipelines=['ompl'])
        .to_moveit_configs()
    )

    # ---- 1. descricao do robo e TF ----
    tf_fixo = Node(package='tf2_ros', executable='static_transform_publisher', output='log',
                   arguments=['--frame-id', 'world', '--child-frame-id', 'panda_link0'])
    rsp = Node(package='robot_state_publisher', executable='robot_state_publisher',
               output='log', parameters=[moveit.robot_description])

    # ---- 2. ros2_control com hardware simulado ----
    controle = Node(package='controller_manager', executable='ros2_control_node', output='log',
                    parameters=[os.path.join(panda, 'config', 'ros2_controllers.yaml')],
                    remappings=[('/controller_manager/robot_description',
                                 '/robot_description')])
    controladores = [
        Node(package='controller_manager', executable='spawner', output='log',
             arguments=[nome, '--controller-manager', '/controller_manager'])
        for nome in ('joint_state_broadcaster', 'panda_arm_controller', 'panda_hand_controller')]

    # ---- 3. move_group ----
    # O OMPL confere os trechos do caminho em passos discretos; com o passo padrao (1% do espaco
    # das juntas) um obstaculo fino como o anteparo passava entre dois estados conferidos, e o
    # plano era recusado na conferencia final (INVALID_MOTION_PLAN). Passo 5 vezes menor.
    parametros_move_group = moveit.to_dict()
    parametros_move_group['ompl']['panda_arm']['longest_valid_segment_fraction'] = 0.002
    move_group = Node(package='moveit_ros_move_group', executable='move_group', output='screen',
                      parameters=[parametros_move_group])

    # ---- 4. RViz2 ----
    rviz = Node(package='rviz2', executable='rviz2', output='log',
                arguments=['-d', LaunchConfiguration('rviz_config')],
                parameters=[moveit.robot_description, moveit.robot_description_semantic,
                            moveit.planning_pipelines, moveit.robot_description_kinematics],
                condition=IfCondition(LaunchConfiguration('rviz')))

    # ---- 5. roteiro (cada no espera o move_group e os controladores antes de comecar) ----
    parametros = [{'saida': LaunchConfiguration('saida'), 'fotos': LaunchConfiguration('fotos'),
                   'velocidade': LaunchConfiguration('velocidade')}]
    cena = Node(package='tp5_extras', executable='cena_manipulador', output='screen',
                parameters=parametros, condition=se(["'", roteiro, "' == 'cena'"]))
    poses = Node(package='tp5_extras', executable='poses_destino', output='screen',
                 parameters=parametros + [{'rodadas': LaunchConfiguration('rodadas')}],
                 condition=se(["'", roteiro, "' in ('completo', 'poses')"]))
    pegar = Node(package='tp5_extras', executable='pegar_e_soltar', output='screen',
                 parameters=parametros, condition=se(["'", roteiro, "' == 'pegar'"]))
    pegar_depois = Node(package='tp5_extras', executable='pegar_e_soltar', output='screen',
                        parameters=parametros, condition=se(["'", roteiro, "' == 'completo'"]))

    # ---- 6. o fim do roteiro encerra o launch ----
    fim = [LogInfo(msg='[manipulador] roteiro terminou: encerrando o launch'),
           EmitEvent(event=Shutdown(reason='roteiro concluido'))]
    eventos = [
        RegisterEventHandler(OnProcessExit(target_action=poses, on_exit=[pegar_depois])),
        RegisterEventHandler(OnProcessExit(target_action=poses, on_exit=fim),
                             condition=se(["'", encerrar, "' == 'true' and '", roteiro,
                                           "' == 'poses'"])),
        RegisterEventHandler(OnProcessExit(target_action=pegar, on_exit=fim),
                             condition=se(["'", encerrar, "' == 'true'"])),
        RegisterEventHandler(OnProcessExit(target_action=pegar_depois, on_exit=fim),
                             condition=se(["'", encerrar, "' == 'true'"])),
        RegisterEventHandler(OnProcessExit(target_action=cena, on_exit=fim),
                             condition=se(["'", encerrar, "' == 'true'"])),
    ]

    return LaunchDescription(argumentos + ambiente + [
        LogInfo(msg='[manipulador] Panda + ros2_control (hardware simulado) + move_group + '
                    'RViz2; roteiro: definido em roteiro:='),
        tf_fixo, rsp, controle, *controladores, move_group, rviz,
        cena, poses, pegar,
    ] + eventos)
