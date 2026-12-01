from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'tp5_extras'


def arvore(pasta):
    """Lista (destino, [arquivos]) de uma pasta com subpastas (modelos do Gazebo)."""
    itens = []
    for raiz, _, arquivos in os.walk(pasta):
        if arquivos:
            itens.append((os.path.join('share', package_name, raiz),
                          [os.path.join(raiz, nome) for nome in sorted(arquivos)]))
    return itens


setup(
    name=package_name,
    version='5.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*')),
        ('share/' + package_name + '/rviz', glob('rviz/*.rviz')),
        ('share/' + package_name + '/worlds', glob('worlds/*.world')),
    ] + arvore('models'),
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='rmv',
    maintainer_email='rmv@todo.todo',
    description='TP5: braco com MoveIt 2, drone PX4, PID x Behavioral Cloning e PPO',
    license='MIT',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            # item 1: manipulacao com MoveIt 2 (nos ROS 2)
            'cena_manipulador = tp5_extras.manipulacao.cena:main',
            'poses_destino = tp5_extras.manipulacao.poses_destino:main',
            'pegar_e_soltar = tp5_extras.manipulacao.pegar_e_soltar:main',
            # item 2: drone PX4 (nos ROS 2)
            'missao_drone = tp5_extras.drone.missao_drone:main',
            'analise_voo = tp5_extras.drone.analise_voo:main',
            # item 3: PID x Behavioral Cloning no MetaDrive (venv .venv_tp4)
            'avaliar_conducao = tp5_extras.conducao.avaliar:main',
            'coletar_bc = tp5_extras.conducao.coletar:main',
            'histograma_bc = tp5_extras.conducao.histograma:main',
            'treinar_bc = tp5_extras.conducao.treinar_bc:main',
            # item 4: PPO no highway-env (venv .venv_tp5_rl) e a comparacao final
            'treinar_ppo = tp5_extras.reforco.treinar_ppo:main',
            'avaliar_ppo = tp5_extras.reforco.avaliar_ppo:main',
            'comparar_controles = tp5_extras.comparativo:main',
        ],
    },
)
