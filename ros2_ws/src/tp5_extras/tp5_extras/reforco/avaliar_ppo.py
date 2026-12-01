"""
Avalia o agente PPO no highway-env contra duas linhas de base, nos MESMOS episodios.

  ppo        o modelo treinado, escolhendo sempre a acao mais provavel (deterministic=True; o
             padrao do SB3 SORTEIA a acao, como no treino, e bate bem mais)
  aleatoria  sorteia uma das 5 acoes a cada passo
  idle       escolhe sempre "manter a faixa e a velocidade-alvo": o carro que nao decide nada

Sem as duas linhas de base o numero do PPO nao diz o que a politica aprendeu. Os episodios usam
sementes fixas (1000 a 1009), que nao sao as do treino; a mesma semente da o mesmo transito
inicial para as tres politicas. O ambiente e o do treino (config_ambiente.json ao lado do
modelo).

Uma linha por episodio, com as mesmas primeiras colunas da regua do MetaDrive:
  concluiu    1 se chegou ao fim dos 30 s sem bater
  colidiu     1 se bateu
  vel_media   km/h
  passos      decisoes tomadas (30 = episodio inteiro)
  recompensa  soma da recompensa do highway-env (0 a 1 por passo; so se compara aqui dentro)
e mais: fracao do tempo na faixa da direita, trocas de faixa e quantas vezes cada acao saiu.

Tambem desenha a curva de treino (ppo_curva.png) a partir do monitor.csv: recompensa media e
taxa de batidas por janela de episodios ao longo dos passos, com as linhas de base da avaliacao.

  ros2 run tp5_extras avaliar_ppo                         # 10 episodios, modelo_final.zip
  ros2 run tp5_extras avaliar_ppo --episodios 50 --nome avaliacao_50
  ros2 run tp5_extras avaliar_ppo --modelo <pasta>/checkpoints/ppo_120000_steps.zip
  ros2 run tp5_extras avaliar_ppo --estocastico           # inclui o PPO sorteando a acao

Saidas em <ws>/log/tp5_extras/ppo/<nome> (padrao avaliacao): avaliacao_<politica>.csv,
resumo.csv e resumo.txt; a curva vai para <ws>/log/tp5_extras/ppo/ppo_curva.png.
"""

import argparse
import csv
import json
import os

import numpy as np

from tp5_extras.ambiente import pasta_saida
from tp5_extras.estatistica import media_desvio, taxa_com_intervalo

ACOES = ('LANE_LEFT', 'IDLE', 'LANE_RIGHT', 'FASTER', 'SLOWER')
IDLE = 1
COLUNAS = ['episodio', 'semente', 'concluiu', 'colidiu', 'vel_media', 'passos', 'recompensa',
           'faixa_direita', 'trocas_de_faixa'] + ['acao_' + nome for nome in ACOES]
SEMENTE_AVALIACAO = 1000


def rodar(env, escolher, episodios, semente):
    """Roda os episodios com a funcao `escolher(obs, sorteio)` e devolve as linhas do CSV."""
    linhas = []
    base = env.unwrapped
    for episodio in range(episodios):
        obs, _ = env.reset(seed=semente + episodio)
        sorteio = np.random.default_rng(semente + episodio)
        faixas = int(base.config['lanes_count'])
        velocidades, na_direita, trocas, contagem = [], 0, 0, [0] * len(ACOES)
        recompensa, bateu, faixa_anterior = 0.0, False, base.vehicle.lane_index[2]
        terminado = truncado = False
        while not (terminado or truncado):
            acao = int(escolher(obs, sorteio))
            contagem[acao] += 1
            obs, r, terminado, truncado, info = env.step(acao)
            recompensa += float(r)
            velocidades.append(3.6 * float(base.vehicle.speed))
            faixa = base.vehicle.lane_index[2]
            na_direita += int(faixa == faixas - 1)
            trocas += int(faixa != faixa_anterior)
            faixa_anterior = faixa
            bateu = bateu or bool(info.get('crashed'))
        linha = {'episodio': episodio, 'semente': semente + episodio,
                 'concluiu': int(truncado and not bateu), 'colidiu': int(bateu),
                 'vel_media': round(float(np.mean(velocidades)), 2),
                 'passos': len(velocidades), 'recompensa': round(recompensa, 3),
                 'faixa_direita': round(na_direita / len(velocidades), 3),
                 'trocas_de_faixa': trocas}
        linha.update({'acao_' + nome: contagem[i] for i, nome in enumerate(ACOES)})
        linhas.append(linha)
    return linhas


def resumir(linhas):
    """Devolve as contagens e as medias de uma politica."""
    n = len(linhas)
    return {
        'episodios': n,
        'concluiu': sum(linha['concluiu'] for linha in linhas),
        'colidiu': sum(linha['colidiu'] for linha in linhas),
        'vel_media': media_desvio([linha['vel_media'] for linha in linhas]),
        'passos': media_desvio([linha['passos'] for linha in linhas]),
        'recompensa': media_desvio([linha['recompensa'] for linha in linhas]),
        'faixa_direita': float(np.mean([linha['faixa_direita'] for linha in linhas])),
        'trocas_de_faixa': float(np.mean([linha['trocas_de_faixa'] for linha in linhas])),
        'acoes': {nome: sum(linha['acao_' + nome] for linha in linhas) for nome in ACOES},
    }


def ler_monitor(arquivo):
    """Le o monitor.csv do treino; devolve (passos acumulados, recompensa, bateu) por episodio."""
    episodios = []
    with open(arquivo, newline='', encoding='utf-8') as arq:
        linhas = [linha for linha in arq if not linha.startswith('#')]
    for linha in csv.DictReader(linhas):
        try:
            episodios.append((float(linha['t']), float(linha['r']), int(float(linha['l'])),
                              1.0 if str(linha.get('crashed', '')).strip() in ('True', '1')
                              else 0.0))
        except (KeyError, ValueError):
            continue                  # segundo cabecalho, de um treino retomado
    episodios.sort()
    passos = np.cumsum([e[2] for e in episodios])
    return passos, np.array([e[1] for e in episodios]), np.array([e[3] for e in episodios])


def desenhar_curva(monitor, resumos, treino, arquivo, janela=200):
    """Desenha a recompensa media e a taxa de batidas do treino, com as linhas de base."""
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    passos, recompensa, bateu = ler_monitor(monitor)
    if len(passos) < janela:
        janela = max(1, len(passos) // 5)
    nucleo = np.ones(janela) / janela
    x = passos[janela - 1:]
    figura, eixos = plt.subplots(2, 1, figsize=(9, 6), sharex=True)
    eixos[0].plot(x, np.convolve(recompensa, nucleo, mode='valid'), color='tab:blue',
                  label='PPO no treino (ação sorteada)')
    eixos[1].plot(x, 100.0 * np.convolve(bateu, nucleo, mode='valid'), color='tab:blue',
                  label='PPO no treino (ação sorteada)')
    cores = {'ppo': 'tab:green', 'idle': 'tab:orange', 'aleatoria': 'tab:red'}
    nomes = {'ppo': 'PPO avaliado (ação mais provável)', 'idle': 'IDLE', 'aleatoria': 'aleatória'}
    for politica, cor in cores.items():
        if politica not in resumos:
            continue
        r = resumos[politica]
        eixos[0].axhline(r['recompensa'][0], color=cor, linestyle='--',
                         label='%s: %.1f' % (nomes[politica], r['recompensa'][0]))
        eixos[1].axhline(100.0 * r['colidiu'] / r['episodios'], color=cor, linestyle='--',
                         label='%s: %d de %d' % (nomes[politica], r['colidiu'], r['episodios']))
    eixos[0].set_ylabel('recompensa por episódio\n(média de %d episódios)' % janela)
    eixos[1].set_ylabel('episódios com batida (%)')
    eixos[1].set_xlabel('passos de treino')
    eixos[1].set_ylim(0, 100)
    titulo = 'PPO no highway-fast-v0: curva de treino'
    if treino:
        titulo += '\n%d passos em %.1f min (%.0f passos/s), rede em %s' % (
            treino['passos'], treino['tempo_s'] / 60.0, treino['passos_por_segundo'],
            treino['dispositivo'])
    eixos[0].set_title(titulo, fontsize=10)
    for eixo in eixos:
        eixo.grid(alpha=0.3)
        eixo.legend(loc='best', fontsize=8)
    figura.tight_layout()
    figura.savefig(arquivo, dpi=120)
    plt.close(figura)


def main(argv=None):
    ap = argparse.ArgumentParser(description='Avaliacao do PPO contra as linhas de base')
    ap.add_argument('--modelo', default=None,
                    help='modelo .zip (padrao <saida>/modelo_final.zip)')
    ap.add_argument('--saida', default=None, help='pasta do treino (padrao <ws>/log/tp5_extras'
                                                  '/ppo)')
    ap.add_argument('--nome', default='avaliacao', help='subpasta das saidas')
    ap.add_argument('--episodios', type=int, default=10)
    ap.add_argument('--semente', type=int, default=SEMENTE_AVALIACAO)
    ap.add_argument('--estocastico', action='store_true',
                    help='avalia tambem o PPO sorteando a acao (como no treino)')
    args = ap.parse_args(argv)

    import gymnasium as gym
    import highway_env  # noqa: F401  (registra os ambientes highway-*)
    from stable_baselines3 import PPO

    pasta_treino = os.path.abspath(os.path.expanduser(args.saida)) if args.saida else \
        pasta_saida('ppo')
    arquivo_modelo = args.modelo or os.path.join(pasta_treino, 'modelo_final.zip')
    if not os.path.isfile(arquivo_modelo):
        raise SystemExit('[ppo] modelo nao encontrado: %s (rode antes `treinar_ppo`)'
                         % arquivo_modelo)
    pasta = os.path.join(pasta_treino, args.nome)
    os.makedirs(pasta, exist_ok=True)
    ambiente = 'highway-fast-v0'
    arquivo_config = os.path.join(pasta_treino, 'config_ambiente.json')
    if os.path.isfile(arquivo_config):
        with open(arquivo_config, encoding='utf-8') as arq:
            ambiente = json.load(arq)['ambiente']
    treino = None
    if os.path.isfile(os.path.join(pasta_treino, 'treino.json')):
        with open(os.path.join(pasta_treino, 'treino.json'), encoding='utf-8') as arq:
            treino = json.load(arq)

    modelo = PPO.load(arquivo_modelo, device='cpu')
    env = gym.make(ambiente)
    politicas = [
        ('ppo', lambda obs, sorteio: modelo.predict(obs, deterministic=True)[0]),
        ('aleatoria', lambda obs, sorteio: sorteio.integers(len(ACOES))),
        ('idle', lambda obs, sorteio: IDLE),
    ]
    if args.estocastico:
        politicas.append(('ppo_estocastico',
                          lambda obs, sorteio: modelo.predict(obs, deterministic=False)[0]))
    print('[ppo] modelo %s (%d passos de treino); ambiente %s; %d episodios, sementes %d a %d'
          % (arquivo_modelo, modelo.num_timesteps, ambiente, args.episodios, args.semente,
             args.semente + args.episodios - 1), flush=True)
    resumos = {}
    for nome, escolher in politicas:
        linhas = rodar(env, escolher, args.episodios, args.semente)
        with open(os.path.join(pasta, 'avaliacao_%s.csv' % nome), 'w', newline='',
                  encoding='utf-8') as arq:
            escritor = csv.DictWriter(arq, fieldnames=COLUNAS)
            escritor.writeheader()
            escritor.writerows(linhas)
        resumos[nome] = resumir(linhas)
    env.close()

    n = args.episodios
    texto = ['Avaliacao no %s: %d episodios (sementes %d a %d), modelo com %d passos de treino'
             % (ambiente, n, args.semente, args.semente + n - 1, modelo.num_timesteps),
             'taxas com o intervalo de 95% de Wilson; demais colunas: media +- desvio-padrao',
             '',
             '  politica          concluiu              colidiu               vel_media (km/h)'
             '   recompensa      passos']
    for nome, r in resumos.items():
        texto.append('  %-16s  %-20s  %-20s  %5.1f +- %4.1f      %5.2f +- %4.2f   %4.1f'
                     % (nome, taxa_com_intervalo(r['concluiu'], n),
                        taxa_com_intervalo(r['colidiu'], n), r['vel_media'][0],
                        r['vel_media'][1], r['recompensa'][0], r['recompensa'][1],
                        r['passos'][0]))
    texto += ['', '  o que cada politica fez (soma dos episodios):']
    for nome, r in resumos.items():
        texto.append('  %-16s  faixa da direita %3.0f%% do tempo, %.1f trocas de faixa por '
                     'episodio, %s'
                     % (nome, 100.0 * r['faixa_direita'], r['trocas_de_faixa'],
                        ' '.join('%s=%d' % par for par in r['acoes'].items())))
    texto = '\n'.join(texto) + '\n'
    with open(os.path.join(pasta, 'resumo.txt'), 'w', encoding='utf-8') as arq:
        arq.write(texto)
    with open(os.path.join(pasta, 'resumo.csv'), 'w', newline='', encoding='utf-8') as arq:
        escritor = csv.writer(arq)
        escritor.writerow(['politica', 'episodios', 'concluiu', 'colidiu', 'vel_media_kmh',
                           'vel_desvio', 'recompensa', 'recompensa_desvio', 'passos',
                           'faixa_direita', 'trocas_de_faixa'])
        for nome, r in resumos.items():
            escritor.writerow([nome, n, r['concluiu'], r['colidiu'],
                               '%.2f' % r['vel_media'][0], '%.2f' % r['vel_media'][1],
                               '%.3f' % r['recompensa'][0], '%.3f' % r['recompensa'][1],
                               '%.1f' % r['passos'][0], '%.3f' % r['faixa_direita'],
                               '%.2f' % r['trocas_de_faixa']])
    print()
    print(texto)
    monitor = os.path.join(pasta_treino, 'monitor.csv')
    if os.path.isfile(monitor) and args.nome == 'avaliacao':
        curva = os.path.join(pasta_treino, 'ppo_curva.png')
        desenhar_curva(monitor, resumos, treino, curva)
        print('[ppo] curva de treino em %s' % curva)
    print('[ppo] saidas em %s' % pasta)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
