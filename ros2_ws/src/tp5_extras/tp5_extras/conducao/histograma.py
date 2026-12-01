"""
Histograma das acoes do dataset do Behavioral Cloning: o que o piloto fez, em numeros.

Le o `acoes.csv` do `coletar_bc` e grava um relato (dataset.md) e a figura (histograma.png):
quantos quadros, de quantos episodios, quem pilotou, quanto do dataset e volante parado
(|direcao| < 0,02), quantos quadros viram para cada lado, a distribuicao da direcao em faixas de
0,02 e o quanto o carro se afastou do centro da faixa. E um relato do que ha no arquivo; nao
decide se o dataset serve.

  ros2 run tp5_extras histograma_bc
  ros2 run tp5_extras histograma_bc --dataset outra/pasta/dataset --saida outra/pasta
"""

import argparse
import collections
import csv
import os

import numpy as np

from tp5_extras.ambiente import pasta_saida

PARADO = 0.02
LARGURA_FAIXA = 0.02


def ler(pasta):
    """Le o acoes.csv e devolve a lista de linhas (dicts)."""
    arquivo = os.path.join(pasta, 'acoes.csv')
    if not os.path.isfile(arquivo):
        raise SystemExit('[histograma] nao achei %s: rode antes `coletar_bc`' % arquivo)
    with open(arquivo, newline='', encoding='utf-8') as arq:
        return list(csv.DictReader(arq))


def main(argv=None):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    ap = argparse.ArgumentParser(description='Histograma das acoes do dataset do BC')
    ap.add_argument('--dataset', default=None,
                    help='pasta do dataset (padrao <saida>/conducao/dataset)')
    ap.add_argument('--saida', default=None, help='pasta base (padrao <ws>/log/tp5_extras)')
    args = ap.parse_args(argv)

    base = pasta_saida('conducao', args.saida)
    pasta = os.path.abspath(os.path.expanduser(args.dataset)) if args.dataset else \
        os.path.join(base, 'dataset')
    linhas = ler(pasta)
    direcao = np.array([float(linha['direcao']) for linha in linhas])
    aplicada = np.array([float(linha['direcao_aplicada']) for linha in linhas])
    desvio = np.array([float(linha['desvio_m']) for linha in linhas])
    velocidade = np.array([float(linha['vel_kmh']) for linha in linhas])
    perturbado = np.array([int(linha.get('perturbado', 0)) for linha in linhas])
    por_episodio = collections.Counter(linha['episodio'] for linha in linhas)
    pilotos = collections.Counter(linha['piloto'] for linha in linhas)
    n = len(linhas)
    parados = int(np.sum(np.abs(direcao) < PARADO))
    esquerda = int(np.sum(direcao >= PARADO))
    direita = int(np.sum(direcao <= -PARADO))

    limite = max(0.1, float(np.ceil(np.max(np.abs(direcao)) / LARGURA_FAIXA)) * LARGURA_FAIXA)
    bordas = np.arange(-limite, limite + LARGURA_FAIXA / 2.0, LARGURA_FAIXA)
    contagem, _ = np.histogram(direcao, bins=bordas)
    maior = max(1, int(contagem.max()))
    barras = ['[%+.2f, %+.2f) %5d %s'
              % (bordas[i], bordas[i + 1], contagem[i],
                 '#' * int(round(50.0 * contagem[i] / maior)))
              for i in range(len(contagem)) if contagem[i]]

    figura, eixos = plt.subplots(1, 2, figsize=(11, 3.8))
    eixos[0].bar(bordas[:-1], contagem, width=LARGURA_FAIXA, align='edge', color='tab:blue',
                 edgecolor='white', linewidth=0.4)
    eixos[0].set_xlabel('direção comandada pelo piloto (−1 direita … +1 esquerda)')
    eixos[0].set_ylabel('quadros')
    eixos[0].set_title('Direção: %d quadros, %.0f%% com |direção| < %.2f; %d à esquerda, %d à '
                       'direita' % (n, 100.0 * parados / n, PARADO, esquerda, direita),
                       fontsize=9)
    eixos[0].grid(alpha=0.3)
    eixos[1].hist(desvio, bins=40, color='tab:green', edgecolor='white', linewidth=0.4)
    eixos[1].set_xlabel('desvio do centro da faixa no quadro (m; + = esquerda)')
    eixos[1].set_ylabel('quadros')
    eixos[1].set_title('Posição na faixa: %d quadros a mais de 0,25 m do centro, máx. %.2f m'
                       % (int(np.sum(np.abs(desvio) > 0.25)), float(np.max(np.abs(desvio)))),
                       fontsize=9)
    eixos[1].grid(alpha=0.3)
    figura.tight_layout()
    figura.savefig(os.path.join(base, 'histograma.png'), dpi=120)
    plt.close(figura)

    texto = [
        '# Dataset do Behavioral Cloning', '',
        'Relato do que ha em `%s/acoes.csv`.' % os.path.basename(pasta), '',
        '| item | valor |', '|---|---|',
        '| quadros | %d |' % n,
        '| episodios (sementes) | %d (%s a %s) |' % (
            len(por_episodio), linhas[0]['semente'], linhas[-1]['semente']),
        '| quadros por episodio | %s |' % ', '.join(
            str(por_episodio[e]) for e in sorted(por_episodio, key=int)),
        '| piloto | %s |' % ', '.join('%s (%d quadros)' % par for par in pilotos.items()),
        '| abs(direcao) < %.2f | %d quadros (%.0f%%) |' % (PARADO, parados, 100.0 * parados / n),
        '| esquerda (>= %.2f) / direita (<= -%.2f) | %d / %d |' % (
            PARADO, PARADO, esquerda, direita),
        '| direcao: media, minimo, maximo | %+.4f, %+.3f, %+.3f |' % (
            float(direcao.mean()), float(direcao.min()), float(direcao.max())),
        '| angulo das rodas: minimo, maximo | %+.1f, %+.1f graus |' % (
            float(direcao.min()) * 40.0, float(direcao.max()) * 40.0),
        '| velocidade: media, minimo, maximo | %.1f, %.1f, %.1f km/h |' % (
            float(velocidade.mean()), float(velocidade.min()), float(velocidade.max())),
        '| quadros com o volante empurrado pelo coletor | %d (%.0f%%) |' % (
            int(perturbado.sum()), 100.0 * perturbado.sum() / n),
        '| quadros em que o rotulo difere do volante aplicado | %d |' % int(
            np.sum(np.abs(direcao - aplicada) > 1e-4)),
        '| desvio do centro: media de abs, maximo | %.3f m, %.2f m |' % (
            float(np.abs(desvio).mean()), float(np.max(np.abs(desvio)))),
        '| quadros a mais de 0,25 m / 0,5 m / 1,0 m do centro | %d / %d / %d |' % (
            int(np.sum(np.abs(desvio) > 0.25)), int(np.sum(np.abs(desvio) > 0.5)),
            int(np.sum(np.abs(desvio) > 1.0))),
        '', 'Distribuicao da direcao (faixas de %.2f):' % LARGURA_FAIXA, '', '```',
    ] + barras + ['```', '']
    with open(os.path.join(base, 'dataset.md'), 'w', encoding='utf-8') as arq:
        arq.write('\n'.join(texto))
    print('\n'.join(texto))
    print('[histograma] saidas em %s (dataset.md, histograma.png)' % base)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
