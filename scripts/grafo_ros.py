#!/usr/bin/env python3
"""
Grafo do sistema em execução: nós, tópicos, serviços e actions, lidos do grafo do ROS 2.

Com o sistema no ar (por exemplo `ros2 launch projeto_bloco navegacao.launch.py`), em outro
terminal com `source ros2_ws/ambiente.sh`:

  python3 scripts/grafo_ros.py                     # grafo_ros.dot, .png e .txt na pasta atual
  python3 scripts/grafo_ros.py --saida docs/evidencias/tp5/robo/grafo_ros

O desenho junta os nós do Nav2 numa caixa e os plugins do Gazebo em outra, e deixa de fora o que
todo nó tem (/rosout, /parameter_events, /clock, /tf e os serviços de parâmetros). O arquivo .txt
traz a lista completa, nó por nó. Precisa do Graphviz (`dot`) para gerar o .png.
"""
import argparse
import collections
import subprocess
import sys
import time

import rclpy
from rclpy.action import (get_action_client_names_and_types_by_node,
                          get_action_server_names_and_types_by_node)
from rclpy.node import Node

NAV2 = ('amcl', 'map_server', 'controller_server', 'planner_server', 'bt_navigator',
        'behavior_server', 'smoother_server', 'velocity_smoother', 'waypoint_follower',
        'lifecycle_manager', 'global_costmap', 'local_costmap')
GAZEBO = ('gazebo', 'camera_controller', 'lidar_controller', 'esteiras', 'pose_real',
          'gazebo_ros2_control', 'controller_manager', 'estados_juntas', 'controlador_torre',
          'joint_state_broadcaster', 'spawn_entity')
GRUPOS = {'Nav2': 'Nav2\\n(map_server, AMCL,\\ncostmaps, planner,\\ncontroller, bt_navigator)',
          'Gazebo': 'Gazebo Classic\\n(robô simulado:\\nesteiras, câmera, lidar,\\n'
                    'torre com ros2_control)'}
TOPICOS_DE_TODOS = ('/rosout', '/parameter_events', '/clock', '/tf', '/tf_static',
                    '/bond', '/diagnostics')
SERVICOS_DE_TODOS = ('describe_parameters', 'get_parameter_types', 'get_parameters',
                     'list_parameters', 'set_parameters', 'set_parameters_atomically',
                     'change_state', 'get_available_states', 'get_available_transitions',
                     'get_state', 'get_transition_graph', 'get_loggers', 'set_loggers')


def grupo(nome):
    if any(nome.startswith(p) for p in NAV2):
        return 'Nav2'
    if any(nome.startswith(p) for p in GAZEBO):
        return 'Gazebo'
    return nome


def interno(nome):
    return ('/_action/' in nome or nome in TOPICOS_DE_TODOS
            or nome.rsplit('/', 1)[-1] in SERVICOS_DE_TODOS
            or nome.endswith('/transition_event'))


def quebra(rotulo, largura=20):
    """Quebra um rótulo comprido em duas linhas, depois do prefixo ou de uma barra."""
    if len(rotulo) <= largura:
        return rotulo
    prefixo, _, nome = rotulo.rpartition(' ')
    if prefixo:
        return prefixo + '\\n' + quebra(nome, largura + 6)
    corte = nome.rfind('/', 1, largura + 6)
    return nome if corte < 1 else nome[:corte + 1] + '\\n' + nome[corte + 1:]


def ler_grafo(espera):
    rclpy.init()
    no = Node('_grafo_ros')
    fim = time.time() + espera
    while time.time() < fim:                      # tempo para a descoberta dos outros nós
        rclpy.spin_once(no, timeout_sec=0.2)
    dados = {}
    for nome, ns in sorted(set(no.get_node_names_and_namespaces())):
        if nome.startswith('_') or 'ros2cli' in nome or nome.startswith('transform_listener'):
            continue
        consultas = {
            'publica': no.get_publisher_names_and_types_by_node,
            'assina': no.get_subscriber_names_and_types_by_node,
            'servicos': no.get_service_names_and_types_by_node,
            'clientes': no.get_client_names_and_types_by_node,
        }
        item = {}
        try:
            for chave, consulta in consultas.items():
                item[chave] = {n: t[0] for n, t in consulta(nome, ns) if not interno(n)}
            item['actions'] = {n: t[0] for n, t in
                               get_action_server_names_and_types_by_node(no, nome, ns)}
            item['clientes_action'] = {n: t[0] for n, t in
                                       get_action_client_names_and_types_by_node(no, nome, ns)}
        except Exception as erro:                 # nó que saiu do grafo durante a leitura
            print('aviso: %s: %s' % (nome, erro), file=sys.stderr)
            continue
        dados[nome] = item
    no.destroy_node()
    rclpy.shutdown()
    return dados


def texto(dados):
    linhas = []
    for nome, item in dados.items():
        linhas.append('%s  [%s]' % (nome, grupo(nome)))
        for chave, titulo in (('publica', 'publica'), ('assina', 'assina'),
                              ('servicos', 'serviço'), ('clientes', 'cliente de serviço'),
                              ('actions', 'action (servidor)'),
                              ('clientes_action', 'action (cliente)')):
            for n, tipo in sorted(item[chave].items()):
                linhas.append('    %-20s %s  [%s]' % (titulo, n, tipo))
    return '\n'.join(linhas) + '\n'


def dot(dados):
    arestas = collections.defaultdict(set)        # (origem, destino, estilo) -> nomes
    quem = {chave: collections.defaultdict(set) for chave in
            ('publica', 'assina', 'servicos', 'clientes', 'actions', 'clientes_action')}
    for nome, item in dados.items():
        for chave in quem:
            for n in item[chave]:
                quem[chave][n].add(grupo(nome))
    for topico, origens in quem['publica'].items():
        for origem in origens:
            for destino in quem['assina'].get(topico, ()):
                if origem != destino:
                    arestas[(origem, destino, 'topico')].add(topico)
    for chave_cliente, chave_servidor, estilo in (('clientes', 'servicos', 'servico'),
                                                  ('clientes_action', 'actions', 'action')):
        for nome, clientes in quem[chave_cliente].items():
            for cliente in clientes:
                for servidor in quem[chave_servidor].get(nome, ()):
                    if cliente != servidor:
                        arestas[(cliente, servidor, estilo)].add(nome)
    usados = {n for (a, b, _) in arestas for n in (a, b)}
    saida = ['digraph grafo_ros {', '  rankdir=LR; nodesep=0.22; ranksep=0.3;',
             '  node [fontname="Helvetica", fontsize=15];',
             '  edge [fontname="Helvetica", fontsize=13];']
    for n in sorted(usados):
        if n in GRUPOS:
            saida.append('  "%s" [shape=box, style="rounded,filled", fillcolor="#e9ebee", '
                         'label="%s"];' % (n, GRUPOS[n]))
        else:
            saida.append('  "%s" [shape=ellipse, style=filled, fillcolor="#dbe7f6"];' % n)
    estilos = {'topico': 'color="#444444"',
               'servico': 'color="#b3541e", fontcolor="#b3541e", style=dashed',
               'action': 'color="#1f5aa6", fontcolor="#1f5aa6", penwidth=2'}
    prefixo = {'topico': '', 'servico': 'serviço ', 'action': 'action '}
    for (a, b, estilo), nomes in sorted(arestas.items()):
        nomes = sorted(nomes)
        if len(nomes) > 4:
            nomes = nomes[:4] + ['… (+%d)' % (len(nomes) - 4)]
        rotulo = '\\n'.join(quebra(prefixo[estilo] + n) for n in nomes)
        saida.append('  "%s" -> "%s" [label="%s", %s];' % (a, b, rotulo, estilos[estilo]))
    saida.append('}')
    return '\n'.join(saida) + '\n'


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[1])
    ap.add_argument('--saida', default='grafo_ros', help='caminho base dos arquivos de saída')
    ap.add_argument('--espera', type=float, default=5.0, help='segundos de descoberta do grafo')
    args = ap.parse_args()
    dados = ler_grafo(args.espera)
    if not dados:
        sys.exit('nenhum nó no grafo: o sistema está no ar (e no mesmo ROS_DOMAIN_ID)?')
    with open(args.saida + '.txt', 'w', encoding='utf-8') as arq:
        arq.write(texto(dados))
    with open(args.saida + '.dot', 'w', encoding='utf-8') as arq:
        arq.write(dot(dados))
    feito = subprocess.run(['dot', '-Tpng', '-Gdpi=150', args.saida + '.dot',
                            '-o', args.saida + '.png'])
    com_png = ' e .png' if feito.returncode == 0 else ''
    print('%d nós; saídas: %s.txt, .dot%s' % (len(dados), args.saida, com_png))


if __name__ == '__main__':
    main()
