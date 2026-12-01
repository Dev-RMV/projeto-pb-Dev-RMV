"""
Analise offline de um voo do drone: le o ros2 bag direto, sem reproduzir, e confere a missao.

Nao precisa do simulador nem de nos no ar. Abre a pasta do bag com o rosbag2_py e usa
/mavros/local_position/pose (posicao local ENU estimada pelo EKF do PX4), /mavros/state,
/mavros/extended_state, /mavros/setpoint_position/local, /drone/estado,
/drone/distancia_frontal, /drone/waypoints e /clock (o tempo da simulacao, que vira a base de
tempo). O obstaculo vem do arquivo do mundo do Gazebo (os modelos `obstaculo*` que tem uma
caixa) e os limites, do config/drone.yaml da missao.

Saidas na pasta --saida (padrao <ws>/log/tp5_extras/drone):

  trajetoria_3d.png       caminho voado em 3D, waypoints numerados, o obstaculo e o trecho do
                          desvio em destaque
  altitude_distancia.png  altitude e profundidade a frente no tempo, com o desvio sombreado
  resumo_voo.txt / .json  duracao, distancia voada, chegada e erro em cada waypoint, menor
                          leitura de profundidade, altitude maxima e folga ate o obstaculo

Criterios (a ultima linha do resumo e RESULTADO: APROVADO so com os quatro):

  1. cada waypoint alcancado, na ordem: a trajetoria passou a menos de tolerancia_m dele;
  2. pelo menos um desvio disparado pela camera: um intervalo DESVIANDO_* de /drone/estado que
     comeca com /drone/distancia_frontal abaixo de limiar_obstaculo_m;
  3. folga positiva: a menor distancia da trajetoria ate a caixa do obstaculo, descontado o
     raio do drone, e maior que zero;
  4. pousou: no fim do bag o PX4 esta desarmado e /mavros/extended_state diz "no chao".

Codigo de saida 0 = aprovado.

  ros2 run tp5_extras analise_voo ~/bag_voo
  ros2 run tp5_extras analise_voo ~/bag_voo --saida ~/analise_voo --raio-drone 0.4
"""

import argparse
import json
import os
import sys
import xml.etree.ElementTree as ElementTree

from ament_index_python.packages import get_package_share_directory
import numpy as np
from rclpy.serialization import deserialize_message
import rosbag2_py
from rosidl_runtime_py.utilities import get_message
from tp5_extras.ambiente import pasta_saida
import yaml

POSE = '/mavros/local_position/pose'
ESTADO_FCU = '/mavros/state'
ESTADO_POUSO = '/mavros/extended_state'
SETPOINT = '/mavros/setpoint_position/local'
ESTADO = '/drone/estado'
DISTANCIA = '/drone/distancia_frontal'
ROTA = '/drone/waypoints'
RELOGIO = '/clock'
NO_CHAO = 1                     # mavros_msgs/ExtendedState.LANDED_STATE_ON_GROUND
CRUZEIRO = ('VOANDO', 'DESVIANDO_SUBIDA', 'DESVIANDO_TRAVESSIA')


def ler_bag(pasta):
    """
    Le o bag e devolve ({topico: [(t em segundos, mensagem), ...]}, base de tempo).

    O bag carimba cada mensagem com o relogio de parede do computador. Onde esse relogio leva
    ajustes (no WSL2 em que o projeto roda, o servico de hora o adianta 1,3 s a cada 32 s), a
    linha do tempo ganha saltos que nao aconteceram no voo. Por isso o instante de gravacao e
    trocado pelo tempo da simulacao, interpolado no /clock do Gazebo gravado junto, e contado
    a partir do inicio do bag. Sem /clock no bag fica o instante de gravacao.
    """
    leitor = rosbag2_py.SequentialReader()
    leitor.open(rosbag2_py.StorageOptions(uri=pasta, storage_id=''),
                rosbag2_py.ConverterOptions(input_serialization_format='cdr',
                                            output_serialization_format='cdr'))
    usados = (POSE, ESTADO_FCU, ESTADO_POUSO, SETPOINT, ESTADO, DISTANCIA, ROTA)
    tipos = {t.name: get_message(t.type) for t in leitor.get_all_topics_and_types()
             if t.name in usados + (RELOGIO,)}
    leitor.set_filter(rosbag2_py.StorageFilter(topics=list(tipos)))
    dados = {nome: [] for nome in usados}
    parede, simulacao = [], []
    while leitor.has_next():
        topico, bruto, t_ns = leitor.read_next()
        msg = deserialize_message(bruto, tipos[topico])
        if topico == RELOGIO:
            parede.append(t_ns * 1e-9)
            simulacao.append(msg.clock.sec + msg.clock.nanosec * 1e-9)
        else:
            dados[topico].append((t_ns * 1e-9, msg))
    inicio = min((lista[0][0] for lista in dados.values() if lista), default=0.0)
    if len(parede) < 2:
        return {nome: [(t - inicio, m) for t, m in lista]
                for nome, lista in dados.items()}, 'gravacao'
    zero = np.interp(inicio, parede, simulacao)
    return {nome: [(float(np.interp(t, parede, simulacao) - zero), m) for t, m in lista]
            for nome, lista in dados.items()}, 'simulacao'


def ler_obstaculos(mundo):
    """Le do mundo do Gazebo as caixas dos modelos cujo nome comeca com `obstaculo`."""
    caixas = []
    for modelo in ElementTree.parse(mundo).getroot().iter('model'):
        tamanho = modelo.find('./link/collision/geometry/box/size')
        if not modelo.get('name', '').startswith('obstaculo') or tamanho is None:
            continue
        pose = [float(v) for v in (modelo.findtext('pose') or '0 0 0 0 0 0').split()]
        if any(abs(angulo) > 1e-6 for angulo in pose[3:]):
            raise ValueError(f"{modelo.get('name')}: a analise so trata caixas sem rotacao")
        centro = np.array(pose[:3])
        meio = np.array([float(v) for v in tamanho.text.split()]) / 2.0
        caixas.append({'nome': modelo.get('name'), 'min': centro - meio, 'max': centro + meio})
    return caixas


def distancia_ate_caixa(pontos, caixa):
    """Devolve a distancia (m) de cada ponto (N x 3) ate a caixa; 0 para pontos dentro dela."""
    fora = np.maximum(0.0, np.maximum(caixa['min'] - pontos, pontos - caixa['max']))
    return np.linalg.norm(fora, axis=1)


def intervalos(estados, prefixo, t_fim):
    """Lista os trechos (inicio, fim) em que /drone/estado comecou com o prefixo."""
    saida, inicio = [], None
    for t, texto in estados:
        if texto.startswith(prefixo) and inicio is None:
            inicio = t
        elif not texto.startswith(prefixo) and inicio is not None:
            saida.append((inicio, t))
            inicio = None
    if inicio is not None:
        saida.append((inicio, t_fim))
    return saida


def chegadas(t, xyz, waypoints, tolerancia):
    """
    Procura, na ordem, a passagem da trajetoria por cada waypoint.

    A chegada e o primeiro instante, depois da chegada ao waypoint anterior, a menos de
    `tolerancia` do ponto; o erro e a menor distancia dessa passagem.
    """
    saida, inicio, perdeu = [], 0, False
    for n, ponto in enumerate(waypoints, start=1):
        dist = np.linalg.norm(xyz[inicio:] - ponto, axis=1)
        dentro = np.flatnonzero(dist < tolerancia)
        item = {'n': n, 'x': float(ponto[0]), 'y': float(ponto[1]), 'z': float(ponto[2])}
        if dentro.size == 0 or perdeu:
            # depois de um waypoint perdido os seguintes nao contam (a ordem faz parte da rota)
            perdeu = True
            item.update(alcancado=False, t_s=None, erro_m=round(float(dist.min()), 3))
        else:
            fim = primeiro = int(dentro[0])
            while fim + 1 < dist.size and dist[fim + 1] < tolerancia:
                fim += 1
            item.update(alcancado=True, t_s=round(float(t[inicio + primeiro]), 2),
                        erro_m=round(float(dist[primeiro:fim + 1].min()), 3))
            inicio += primeiro
        saida.append(item)
    return saida


def analisar(dados, base, caixas, params, raio_drone):
    """Calcula o resumo do voo e os criterios; devolve (resumo, series para as figuras)."""
    if len(dados[POSE]) < 10 or not dados[ROTA]:
        raise ValueError(f'bag sem dados suficientes: {len(dados[POSE])} poses, '
                         f'{len(dados[ROTA])} rotas')
    t = np.array([ti for ti, _ in dados[POSE]])
    xyz = np.array([[m.pose.position.x, m.pose.position.y, m.pose.position.z]
                    for _, m in dados[POSE]])
    estados = [(ti, m.data) for ti, m in dados[ESTADO]]
    dist_t = np.array([ti for ti, _ in dados[DISTANCIA]])
    dist = np.array([m.data for _, m in dados[DISTANCIA]])
    alvo_t = np.array([ti for ti, _ in dados[SETPOINT]])
    alvo_z = np.array([m.pose.position.z for _, m in dados[SETPOINT]])
    if alvo_t.size:
        # no pouso (AUTO.LAND) o no nao envia setpoints: a linha do grafico para ali
        alvo_z[np.r_[False, np.diff(alvo_t) > 0.5]] = np.nan
    waypoints = np.array([[p.pose.position.x, p.pose.position.y, p.pose.position.z]
                          for p in dados[ROTA][-1][1].poses])
    limiar, tolerancia = params['limiar_obstaculo_m'], params['tolerancia_m']

    # voo = do primeiro "fora do chao" ate o "no chao" seguinte (extended_state, ~5 Hz)
    pouso = [(ti, m.landed_state) for ti, m in dados[ESTADO_POUSO] if m.landed_state]
    t_decolou = next((ti for ti, s in pouso if s != NO_CHAO), None)
    t_pousou = next((ti for ti, s in pouso if t_decolou is not None and ti > t_decolou
                     and s == NO_CHAO), None)
    if t_decolou is None:
        raise ValueError('o drone nao saiu do chao neste bag')
    em_voo = (t >= t_decolou) & (t <= (t_pousou if t_pousou is not None else t[-1]))
    tv, pv = t[em_voo], xyz[em_voo]
    pontos = chegadas(tv, pv, waypoints, tolerancia)

    # desvios: intervalos DESVIANDO_* e a ultima leitura da camera antes de cada um comecar
    desvios = []
    for inicio, fim in intervalos(estados, 'DESVIANDO', t[-1]):
        antes = dist[(dist_t >= inicio - 0.5) & (dist_t <= inicio)]
        leitura = float(antes[-1]) if antes.size else None
        trecho = (t >= inicio) & (t <= fim)
        desvios.append({
            't_inicio_s': round(inicio, 2), 't_fim_s': round(fim, 2),
            'duracao_s': round(fim - inicio, 2),
            'leitura_no_inicio_m': None if leitura is None else round(leitura, 2),
            'disparado_pela_camera': leitura is not None and leitura < limiar,
            'posicao_no_inicio': [round(float(np.interp(inicio, t, xyz[:, k])), 2)
                                  for k in range(3)],
            'altitude_max_m': round(float(xyz[trecho, 2].max()), 2) if trecho.any() else None})

    # menor leitura da camera em cruzeiro (no chao e na decolagem a janela ve o proprio chao)
    cruzeiro = np.zeros(dist_t.shape, dtype=bool)
    for nome in CRUZEIRO:
        for inicio, fim in intervalos(estados, nome, t[-1]):
            cruzeiro |= (dist_t >= inicio) & (dist_t <= fim)

    obstaculos = []
    for caixa in caixas:
        d = distancia_ate_caixa(pv, caixa)
        i = int(np.argmin(d))
        sobre = np.all((pv[:, :2] >= caixa['min'][:2] - raio_drone)
                       & (pv[:, :2] <= caixa['max'][:2] + raio_drone), axis=1)
        obstaculos.append({
            'nome': caixa['nome'],
            'caixa_min': [round(float(v), 3) for v in caixa['min']],
            'caixa_max': [round(float(v), 3) for v in caixa['max']],
            'distancia_minima_m': round(float(d[i]), 3),
            'folga_m': round(float(d[i]) - raio_drone, 3),
            'ponto_mais_proximo': [round(float(v), 2) for v in pv[i]],
            'altura_sobre_o_topo_m': round(float(pv[sobre, 2].min() - caixa['max'][2]), 3)
            if sobre.any() else None})

    desarmado = bool(dados[ESTADO_FCU]) and not dados[ESTADO_FCU][-1][1].armed
    no_chao = bool(pouso) and pouso[-1][1] == NO_CHAO
    folga = min((o['folga_m'] for o in obstaculos), default=None)
    validado = {
        'waypoints': all(p['alcancado'] for p in pontos),
        'desvio_pela_camera': any(d['disparado_pela_camera'] for d in desvios),
        'folga_positiva': folga is None or folga > 0.0,
        'pousou': desarmado and no_chao and t_pousou is not None,
    }
    resumo = {
        'base_de_tempo': base,
        'duracao_bag_s': round(float(max(lista[-1][0] for lista in dados.values() if lista)),
                               1),
        'duracao_voo_s': round(float(tv[-1] - tv[0]), 1),
        'distancia_voada_m': round(float(np.linalg.norm(np.diff(pv, axis=0), axis=1).sum()), 2),
        'altitude_max_m': round(float(pv[:, 2].max()), 2),
        'profundidade_minima_m': round(float(dist[cruzeiro].min()), 2) if cruzeiro.any()
        else None,
        'mensagens': {nome: len(lista) for nome, lista in dados.items()},
        'waypoints': pontos, 'desvios': desvios, 'obstaculos': obstaculos,
        'folga_minima_m': folga,
        'estado_final': estados[-1][1] if estados else '',
        'criterios': {'tolerancia_m': tolerancia, 'limiar_obstaculo_m': limiar,
                      'raio_drone_m': raio_drone},
        'validado': validado, 'aprovado': all(validado.values()),
    }
    series = {'t': t, 'xyz': xyz, 'em_voo': em_voo, 'dist_t': dist_t, 'dist': dist,
              'cruzeiro': cruzeiro, 'alvo_t': alvo_t, 'alvo_z': alvo_z,
              'waypoints': waypoints, 't_decolou': t_decolou, 't_pousou': t_pousou}
    return resumo, series


def texto(r):
    """Monta as linhas do resumo_voo.txt (a ultima e RESULTADO: APROVADO ou REPROVADO)."""
    sim = {True: 'OK', False: 'FALHOU'}
    c, v = r['criterios'], r['validado']
    relogio = {'simulacao': 'tempo da simulacao, pelo /clock do bag',
               'gravacao': 'relogio de gravacao do bag'}[r['base_de_tempo']]
    linhas = [
        'Analise offline do voo do drone (lida direto do ros2 bag, sem simulador)',
        f"  voo de {r['duracao_voo_s']} s (bag de {r['duracao_bag_s']} s; {relogio}) | "
        f"distancia voada {r['distancia_voada_m']} m | altitude maxima {r['altitude_max_m']} m",
        f"  estado final da missao: {r['estado_final'] or '-'}",
        f"  waypoints (tolerancia {c['tolerancia_m']} m):",
    ]
    for p in r['waypoints']:
        chegada = f"chegada em t={p['t_s']} s" if p['alcancado'] else 'NAO ALCANCADO'
        linhas.append(f"    {p['n']}. ({p['x']:.1f}, {p['y']:.1f}, {p['z']:.1f})  {chegada}  "
                      f"erro {p['erro_m']} m")
    linhas.append(f"  desvios (estados DESVIANDO_*): {len(r['desvios'])} | menor leitura de "
                  f"profundidade em cruzeiro: {r['profundidade_minima_m']} m")
    for i, d in enumerate(r['desvios'], start=1):
        x, y, z = d['posicao_no_inicio']
        causa = 'pela camera' if d['disparado_pela_camera'] else 'SEM leitura abaixo do limiar'
        linhas.append(f"    {i}. t={d['t_inicio_s']} a {d['t_fim_s']} s ({d['duracao_s']} s)  "
                      f"leitura {d['leitura_no_inicio_m']} m em ({x}, {y}, {z})  subiu ate "
                      f"{d['altitude_max_m']} m  -> {causa}")
    for o in r['obstaculos']:
        x, y, z = o['ponto_mais_proximo']
        if o['folga_m'] <= 0.0:
            sobre = '; BATEU no obstaculo'
        elif o['altura_sobre_o_topo_m'] is not None:
            sobre = f"; passou {o['altura_sobre_o_topo_m']} m acima do topo"
        else:
            sobre = '; nao passou por cima dele'
        linhas.append(f"  {o['nome']}: distancia minima da trajetoria {o['distancia_minima_m']} "
                      f"m, em ({x}, {y}, {z}); folga {o['folga_m']} m com o raio de "
                      f"{c['raio_drone_m']} m do drone{sobre}")
    linhas += [
        f"  [{sim[v['waypoints']]}] todos os waypoints alcancados, na ordem",
        f"  [{sim[v['desvio_pela_camera']]}] pelo menos um desvio disparado pela camera de "
        f"profundidade (leitura < {c['limiar_obstaculo_m']} m)",
        f"  [{sim[v['folga_positiva']]}] folga positiva entre a trajetoria e o obstaculo",
        f"  [{sim[v['pousou']]}] pousou e desarmou",
        f"  RESULTADO: {'APROVADO' if r['aprovado'] else 'REPROVADO'}",
    ]
    return linhas


def carregar_pyplot():
    """
    Importa o matplotlib com o backend Agg e devolve o pyplot, com os graficos 3D no lugar.

    Com o ros2_ws/ambiente.sh carregado, o matplotlib vem do venv do YOLO (pip), mas o pacote
    mpl_toolkits, onde ficam os graficos 3D, continua sendo o do sistema (apt), de outra versao,
    e o 3D nao carrega ("Unable to import Axes3D"). Aqui o mpl_toolkits passa a procurar
    primeiro na pasta que veio junto com o matplotlib importado, seja ele qual for.
    """
    import matplotlib
    import mpl_toolkits
    junto = os.path.join(os.path.dirname(os.path.dirname(matplotlib.__file__)), 'mpl_toolkits')
    caminho = list(mpl_toolkits.__path__)
    if os.path.isdir(junto) and caminho[:1] != [junto]:
        mpl_toolkits.__path__ = [junto] + [pasta for pasta in caminho if pasta != junto]
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    return plt


def sombrear(eixo, resumo, rotulo=None):
    """Sombreia os intervalos de desvio num eixo de tempo."""
    for i, d in enumerate(resumo['desvios']):
        eixo.axvspan(d['t_inicio_s'], d['t_fim_s'], color='red', alpha=0.15,
                     label=rotulo if i == 0 else None)


def figura_trajetoria(arquivo, resumo, s, caixas):
    """Desenha a trajetoria em 3D com os waypoints, o obstaculo e o trecho do desvio."""
    plt = carregar_pyplot()
    from matplotlib.patches import Patch
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection
    fig = plt.figure(figsize=(11, 8), dpi=130)
    ax = fig.add_subplot(projection='3d')
    t, xyz = s['t'][s['em_voo']], s['xyz'][s['em_voo']]
    ax.plot(xyz[:, 0], xyz[:, 1], np.zeros(len(xyz)), color='gray', lw=1.0, alpha=0.6,
            label='projeção no chão')
    ax.plot(xyz[:, 0], xyz[:, 1], xyz[:, 2], color='#1f77b4', lw=2.0,
            label='trajetória voada (/mavros/local_position/pose)')
    for i, d in enumerate(resumo['desvios']):
        trecho = (t >= d['t_inicio_s']) & (t <= d['t_fim_s'])
        ax.plot(xyz[trecho, 0], xyz[trecho, 1], xyz[trecho, 2], color='red', lw=3.5,
                label='desvio: sobe e passa por cima' if i == 0 else None)
        x, y, z = d['posicao_no_inicio']
        ax.scatter([x], [y], [z], color='red', marker='X', s=90, depthshade=False,
                   label=f"bloqueio visto pela câmera ({d['leitura_no_inicio_m']} m)"
                   if i == 0 else None)
    ax.scatter(*xyz[0], color='green', marker='o', s=70, depthshade=False, label='decolagem')
    ax.scatter(*xyz[-1], color='#17becf', marker='D', s=60, edgecolors='black',
               depthshade=False, label='pouso')
    wps = s['waypoints']
    ax.scatter(wps[:, 0], wps[:, 1], wps[:, 2], color='#9467bd', marker='*', s=220,
               edgecolors='white', depthshade=False, label='waypoints')
    for p in resumo['waypoints']:
        ax.text(p['x'], p['y'], p['z'] + 0.45, str(p['n']), color='#9467bd', fontsize=13,
                weight='bold', ha='center')
    for caixa in caixas:
        (x0, y0, z0), (x1, y1, z1) = caixa['min'], caixa['max']
        v = [(x0, y0, z0), (x1, y0, z0), (x1, y1, z0), (x0, y1, z0),
             (x0, y0, z1), (x1, y0, z1), (x1, y1, z1), (x0, y1, z1)]
        faces = [[v[a] for a in f] for f in ((0, 1, 2, 3), (4, 5, 6, 7), (0, 1, 5, 4),
                                             (1, 2, 6, 5), (2, 3, 7, 6), (3, 0, 4, 7))]
        ax.add_collection3d(Poly3DCollection(faces, facecolors='#ff7f0e', edgecolors='#b35900',
                                             linewidths=1.0, alpha=0.35))
    legenda, rotulos = ax.get_legend_handles_labels()
    if caixas:
        topo = max(float(caixa['max'][2]) for caixa in caixas)
        legenda.append(Patch(facecolor='#ff7f0e', edgecolor='#b35900', alpha=0.35))
        rotulos.append(f'obstáculo do mundo (muro de {topo:.0f} m de altura)')
    todos = np.vstack([xyz, wps] + [caixa[k] for caixa in caixas for k in ('min', 'max')])
    minimo, maximo = todos.min(axis=0) - 1.0, todos.max(axis=0) + 1.0
    ax.set_xlim(minimo[0], maximo[0])
    ax.set_ylim(minimo[1], maximo[1])
    ax.set_zlim(0.0, maximo[2])
    ax.set_box_aspect((maximo[0] - minimo[0], maximo[1] - minimo[1], 1.3 * maximo[2]))
    ax.view_init(elev=24, azim=-62)
    ax.set_xlabel('x (m, leste)')
    ax.set_ylabel('y (m, norte)')
    ax.set_zlabel('altitude (m)')
    folga = resumo['folga_minima_m']
    ax.set_title(f"Missão do drone: {sum(p['alcancado'] for p in resumo['waypoints'])} de "
                 f"{len(resumo['waypoints'])} waypoints, {resumo['distancia_voada_m']} m em "
                 f"{resumo['duracao_voo_s']} s, {len(resumo['desvios'])} desvio(s)"
                 + (f', folga mínima {folga} m' if folga is not None else ''))
    ax.legend(legenda, rotulos, loc='upper left', fontsize=8, framealpha=0.9)
    fig.tight_layout()
    fig.savefig(arquivo)
    plt.close(fig)


def figura_altitude(arquivo, resumo, s, caixas):
    """Desenha a altitude e a profundidade a frente no tempo, com o desvio sombreado."""
    plt = carregar_pyplot()
    limiar = resumo['criterios']['limiar_obstaculo_m']
    fig, (a1, a2) = plt.subplots(2, 1, figsize=(11, 7), dpi=130, sharex=True)
    a1.plot(s['alvo_t'], s['alvo_z'], color='gray', lw=1.0, ls='--',
            label='setpoint enviado ao PX4')
    a1.plot(s['t'], s['xyz'][:, 2], color='#1f77b4', lw=1.8, label='altitude do drone')
    for caixa in caixas:
        a1.axhline(float(caixa['max'][2]), color='#ff7f0e', ls='-.', lw=1.2,
                   label=f"topo do obstáculo ({float(caixa['max'][2]):.1f} m)")
    sombrear(a1, resumo, 'desvio (estados DESVIANDO_*)')
    base = a1.get_ylim()[0]
    for p in resumo['waypoints']:
        if p['alcancado']:
            for eixo in (a1, a2):
                eixo.axvline(p['t_s'], color='#9467bd', ls=':', lw=1.0)
            a1.annotate(f"wp {p['n']}", (p['t_s'], base), textcoords='offset points',
                        xytext=(3, 5), fontsize=9, color='#9467bd')
    a1.set_ylabel('altitude (m)')
    a1.legend(loc='upper right', fontsize=8)
    a1.set_title('Desvio em 3D visto no bag: a profundidade cai abaixo do limiar, o drone sobe, '
                 'passa por cima e volta a descer')
    a2.plot(s['dist_t'], s['dist'], color='lightgray', lw=1.0,
            label='no chão, decolando ou pousando (a janela vê o chão)')
    cruzeiro = np.where(s['cruzeiro'], s['dist'], np.nan)
    a2.plot(s['dist_t'], cruzeiro, color='#2ca02c', lw=1.6,
            label='em cruzeiro (/drone/distancia_frontal)')
    a2.axhline(limiar, color='red', ls='--', lw=1.0, label=f'limiar do desvio ({limiar} m)')
    sombrear(a2, resumo)
    a2.set_ylim(0.0, float(s['dist'].max()) + 0.6)
    a2.set_ylabel('menor profundidade na\njanela central (m)')
    a2.set_xlabel('tempo de simulação desde o início do bag (s)'
                  if resumo['base_de_tempo'] == 'simulacao' else 'tempo de gravação do bag (s)')
    a2.legend(loc='lower right', fontsize=8)
    for eixo in (a1, a2):
        eixo.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(arquivo)
    plt.close(fig)


def main(args=None):
    """Le o bag, grava as figuras e o resumo e sai com 0 se o voo foi aprovado."""
    share = get_package_share_directory('tp5_extras')
    parser = argparse.ArgumentParser(description='Analise offline de um voo do drone (TP5).')
    parser.add_argument('bag', help='pasta do ros2 bag gravado pelo drone.launch.py')
    parser.add_argument('--saida', default=None,
                        help='pasta das figuras e do resumo (padrao <ws>/log/tp5_extras/drone)')
    parser.add_argument('--config', default=os.path.join(share, 'config', 'drone.yaml'),
                        help='parametros da missao (tolerancia_m e limiar_obstaculo_m)')
    parser.add_argument('--mundo', default=os.path.join(share, 'worlds',
                                                        'drone_obstaculo.world'),
                        help='mundo do Gazebo com os modelos obstaculo*')
    parser.add_argument('--raio-drone', type=float, default=0.4,
                        help='raio do drone descontado da folga, em metros (Iris: 0,4)')
    opcoes = parser.parse_args(args)
    bag = os.path.abspath(os.path.expanduser(opcoes.bag))
    saida = pasta_saida('drone') if opcoes.saida is None else pasta_saida(base=opcoes.saida)
    with open(opcoes.config) as fh:
        params = yaml.safe_load(fh)['/missao_drone']['ros__parameters']
    caixas = ler_obstaculos(opcoes.mundo)
    try:
        dados, base = ler_bag(bag)
        resumo, series = analisar(dados, base, caixas, params, opcoes.raio_drone)
    except (RuntimeError, ValueError) as erro:
        print(f'analise_voo: {erro}', file=sys.stderr)
        sys.exit(2)
    resumo['bag'] = bag
    with open(os.path.join(saida, 'resumo_voo.json'), 'w') as fh:
        json.dump(resumo, fh, indent=2, ensure_ascii=False)
    linhas = texto(resumo)
    with open(os.path.join(saida, 'resumo_voo.txt'), 'w') as fh:
        fh.write('\n'.join(linhas) + '\n')
    figura_trajetoria(os.path.join(saida, 'trajetoria_3d.png'), resumo, series, caixas)
    figura_altitude(os.path.join(saida, 'altitude_distancia.png'), resumo, series, caixas)
    print('\n'.join(linhas))
    print(f'saidas em {saida}: trajetoria_3d.png, altitude_distancia.png, resumo_voo.txt/json')
    sys.exit(0 if resumo['aprovado'] else 1)


if __name__ == '__main__':
    main()
