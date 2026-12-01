"""
O cenario de conducao no MetaDrive, o mesmo para coletar, treinar e medir.

  env = criar_ambiente(semente=100, cenarios=10)                 # so o estado (PID)
  env = criar_ambiente(semente=100, cenarios=10, camera=True)    # com a camera (dataset e BC)

Decisoes do cenario, tomadas antes de medir:

  mapa SCSCS     reta, curva, reta, curva, reta. O raio, o angulo e o lado de cada curva saem da
                 semente: cada semente e uma estrada diferente com a mesma estrutura. Sem
                 cruzamento, porque num cruzamento a rota escolhe virar ou seguir e a camera,
                 sozinha, nao sabe qual das duas a rota quer.
  3 faixas       o carro nasce na do meio e a faixa de referencia e a do meio.
  sem trafego    o que se compara e a DIRECAO. PID e BC usam o mesmo acelerador proporcional,
                 que nao freia para o carro da frente; com trafego a coluna de colisoes mediria
                 a falta de controle longitudinal, que nenhum dos dois tem.
  horizonte      1000 passos de 0,1 s (100 s simulados); a rota leva de 33 a 61 s a 40 km/h.
  sementes       o dataset usa 0, 1, 2...; a avaliacao usa 100 a 109: o BC e medido em estradas
                 que nunca viu.

A camera e a RGB do MetaDrive, 160 x 120, montada no carro; o quadro vem em BGR (uint8), como o
OpenCV le. A rede nao recebe o quadro inteiro: `preparar()` corta o ceu e reduz a imagem, e e a
UNICA funcao de preparo, usada pelo treino e pelo carro em movimento.

Convencoes do MetaDrive 0.4.3: acao [direcao, acelerador], as duas em [-1, 1]; direcao +1 e o
volante todo para a ESQUERDA (40 graus nas rodas); na faixa, a coordenada lateral cresce para a
DIREITA. Aqui o desvio e devolvido com o sinal trocado: positivo = carro a esquerda do centro.
Sem DISPLAY a camera nao abre: use o WSLg (DISPLAY=:0) ou `xvfb-run -a`.
"""

import math
import os

import numpy as np

MAPA = 'SCSCS'
FAIXAS = 3
FAIXA_ALVO = 1                    # a do meio
HORIZONTE = 1000                  # passos por episodio
DT_S = 0.1                        # segundos simulados por env.step()
CAMERA = (160, 120)               # largura x altura
SEMENTE_COLETA = 0
SEMENTE_AVALIACAO = 100
CEU_PX = 50                       # linhas de cima descartadas (o horizonte fica perto de 55)
BATIDAS = ('crash_vehicle', 'crash_object', 'crash_building', 'crash_human')
SENSOR = 'rgb_camera'


def criar_ambiente(semente, cenarios, camera=False, trafego=0.0, janela=False, extra=None):
    """
    Cria o MetaDriveEnv do cenario.

    semente, cenarios: o reset(seed=) aceita de `semente` a `semente + cenarios - 1`.
    camera: liga a camera RGB (a observacao passa a ser um dict com a chave 'image').
    janela: abre a janela do simulador (para ver o carro andar; a camera continua a mesma).
    """
    from metadrive import MetaDriveEnv
    from panda3d.core import loadPrcFileData

    # sem teclado/joystick: cala o aviso do panda3d sobre /dev/input (WSL e containers)
    loadPrcFileData('', 'notify-level-device fatal')
    os.environ.setdefault('SDL_AUDIODRIVER', 'dummy')

    config = {
        'use_render': bool(janela),
        'map': MAPA,
        'map_config': {'lane_num': FAIXAS},
        'start_seed': int(semente),
        'num_scenarios': int(cenarios),
        'traffic_density': float(trafego),
        'accident_prob': 0.0,
        'random_spawn_lane_index': False,
        'agent_configs': {'default_agent': {'spawn_lane_index': ('>', '>>', FAIXA_ALVO)}},
        'horizon': HORIZONTE,
        'log_level': 50,
    }
    if camera:
        from metadrive.component.sensors.rgb_camera import RGBCamera

        largura, altura = CAMERA
        config.update({
            'image_observation': True,
            'norm_pixel': False,
            'stack_size': 1,
            'sensors': {SENSOR: (RGBCamera, largura, altura)},
            'vehicle_config': {'image_source': SENSOR},
            'interface_panel': [],
        })
        if not janela:
            config['window_size'] = (largura, altura)
    if extra:
        config.update(extra)
    return MetaDriveEnv(config)


def exigir_tela():
    """Encerra com uma mensagem clara quando nao ha servidor X para a camera."""
    if os.environ.get('DISPLAY') or os.path.exists('/tmp/.X11-unix/X0'):
        os.environ.setdefault('DISPLAY', ':0')
        return
    raise SystemExit('[conducao] nao ha DISPLAY e a camera do MetaDrive precisa de um servidor '
                     'X. No WSL2 confira o WSLg (echo $DISPLAY deve dar :0); sem tela, rode '
                     'com xvfb-run -a -s "-screen 0 1280x1024x24".')


def quadro_bgr(obs):
    """Devolve o quadro mais recente da camera como imagem BGR uint8 (copia contigua)."""
    return np.ascontiguousarray(obs['image'][..., -1]).astype(np.uint8)


def preparar(quadro):
    """
    Prepara um quadro 160 x 120 BGR para a rede: corta o ceu e pega um pixel a cada dois.

    Devolve um array uint8 (35, 80, 3), ainda em BGR e de 0 a 255; a divisao por 255 e uma
    camada da propria rede. Sem interpolacao: a mesma conta no treino e na pista.
    """
    return np.ascontiguousarray(quadro[CEU_PX::2, ::2, :])


def ajustar_angulo(angulo):
    """Leva um angulo para (-pi, pi]."""
    return (angulo + math.pi) % (2.0 * math.pi) - math.pi


def faixa_de_referencia(carro):
    """Devolve a faixa da rota que o carro deve seguir (a do meio)."""
    faixas = carro.navigation.current_ref_lanes
    return faixas[min(FAIXA_ALVO, len(faixas) - 1)]


def erros_da_faixa(carro):
    """
    Mede (desvio em m, rumo em rad) do carro em relacao a faixa de referencia.

    desvio > 0: o carro esta a esquerda do centro; rumo > 0: aponta para a esquerda da faixa.
    As duas medidas saem do estado do simulador, nao da imagem.
    """
    faixa = faixa_de_referencia(carro)
    longitudinal, lateral = faixa.local_coordinates(carro.position)
    rumo = ajustar_angulo(carro.heading_theta - faixa.heading_theta_at(longitudinal))
    return -float(lateral), float(rumo)


def motivo_do_fim(info, truncado):
    """Diz por que o episodio acabou: chegada, tipo de batida, saida da pista ou horizonte."""
    if info.get('arrive_dest'):
        return 'arrive_dest'
    for chave in BATIDAS:
        if info.get(chave):
            return chave
    if info.get('out_of_road'):
        return 'out_of_road'
    if info.get('max_step') or truncado:
        return 'max_step'
    return 'outro'
