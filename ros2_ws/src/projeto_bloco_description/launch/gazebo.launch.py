"""
Robo Sniper no Gazebo Classic 11: mundo com alvos, robot_state_publisher e spawn do URDF.
Sensores simulados: /camera/image_raw, /scan; esteiras: /cmd_vel -> /odom (+ TF odom->base_footprint).
Torre pan/tilt: ros2_control (gazebo_ros2_control). Depois do spawn, o spawner ativa o
joint_state_broadcaster e o controlador_torre (config/torre_controladores.yaml).
As rodas chegam em /gazebo/joint_states e a torre em /joint_state_broadcaster/joint_states; o
joint_state_publisher junta as duas fontes em /joint_states para o robot_state_publisher.

  ros2 launch projeto_bloco_description gazebo.launch.py                 # Gazebo + RViz
  ros2 launch projeto_bloco_description gazebo.launch.py gui:=false rviz:=false   # so o servidor
  ros2 launch projeto_bloco_description gazebo.launch.py world:=<share>/worlds/sala_alvos.world
  ros2 run teleop_twist_keyboard teleop_twist_keyboard                  # dirigir (se instalado)
  # mover a torre a mao: [pan, tilt] em rad (pan + = esquerda, tilt + = cano para baixo)
  ros2 topic pub -1 /controlador_torre/commands std_msgs/msg/Float64MultiArray \
      "{data: [0.5, -0.2]}"
O TP3 (SLAM + percepcao) usa este mesmo Gazebo pelo projeto_bloco/bringup.launch.py.
"""

import os
import re

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            RegisterEventHandler, SetEnvironmentVariable)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import xacro


def urdf_sem_comentarios(arquivo):
    """
    URDF do xacro, sem os comentarios XML.

    O gazebo_ros2_control repassa o robot_description ao controller_manager como argumento
    `--param robot_description:=<urdf>`, lido como YAML: um comentario com ': ' no texto faz o
    plugin parar em "Couldn't parse parameter override rule" e a torre fica sem controlador.
    """
    return re.sub(r'<!--.*?-->', '', xacro.process_file(arquivo).toxml(), flags=re.S)


def generate_launch_description():
    share = get_package_share_directory('projeto_bloco_description')
    urdf = os.path.join(share, 'urdf', 'robo_sniper.urdf.xacro')
    descricao = ParameterValue(urdf_sem_comentarios(urdf), value_type=str)
    gazebo = os.path.join(get_package_share_directory('gazebo_ros'), 'launch', 'gazebo.launch.py')
    spawn = Node(package='gazebo_ros', executable='spawn_entity.py', output='screen',
                 arguments=['-topic', 'robot_description', '-entity', 'robo_sniper', '-z', '0.02'])
    # controladores da torre: o controller_manager so existe depois que o robo entra no Gazebo
    controladores = Node(package='controller_manager', executable='spawner', output='screen',
                         arguments=['joint_state_broadcaster', 'controlador_torre',
                                    '--controller-manager-timeout', '60'])

    return LaunchDescription([
        # modelos proprios (model://alvo_impresso): tambem exportado no package.xml (gazebo_ros)
        SetEnvironmentVariable('GAZEBO_MODEL_PATH', [os.path.join(share, 'models'), ':',
                                                     EnvironmentVariable('GAZEBO_MODEL_PATH',
                                                                         default_value='')]),
        DeclareLaunchArgument('world', default_value=os.path.join(share, 'worlds', 'alvos.world')),
        DeclareLaunchArgument('gui', default_value='true', description='janela do Gazebo'),
        DeclareLaunchArgument('rviz', default_value='true'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(gazebo),
            launch_arguments={'world': LaunchConfiguration('world'),
                              'gui': LaunchConfiguration('gui')}.items()),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': descricao, 'use_sim_time': True}]),
        Node(package='joint_state_publisher', executable='joint_state_publisher',
             parameters=[{'source_list': ['/gazebo/joint_states',
                                          '/joint_state_broadcaster/joint_states'],
                          'rate': 20, 'use_sim_time': True}]),
        spawn,
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[controladores])),
        Node(package='rviz2', executable='rviz2', output='log',
             arguments=['-d', os.path.join(share, 'rviz', 'robo_sniper_gazebo.rviz')],
             parameters=[{'use_sim_time': True}], condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
