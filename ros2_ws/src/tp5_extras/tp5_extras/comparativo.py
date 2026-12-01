"""
Comparacao final das tres abordagens de controle: PID, Behavioral Cloning e PPO.

Junta os CSVs das duas avaliacoes (uma linha por episodio, mesmas colunas):

  MetaDrive    conducao/resultados/pid.csv, bc.csv, constante.csv e, se existir,
               bc_sem_perturbacao.csv (o BC treinado com o piloto sem empurroes)
  highway-env  ppo/avaliacao/avaliacao_ppo.csv, avaliacao_idle.csv e avaliacao_aleatoria.csv

e grava a tabela (comparativo.md) e o grafico de barras (barras.png) com taxa de conclusao de
rota, taxa de colisao, taxa de saida de pista (so no MetaDrive) e velocidade media.

O PID e o BC rodam no MetaDrive, numa estrada com curvas e SEM trafego; o PPO roda no
highway-env, numa rodovia reta com 20 carros. Sao dois simuladores, duas tarefas e dois
transitos: o grafico tem UM SIMULADOR POR COLUNA, e as barras so se comparam dentro da coluna.
Cada controlador aparece ao lado das linhas de base do proprio simulador (o volante parado; o
IDLE e a politica aleatoria): e contra elas que se le o que cada um faz. A recompensa nao entra
no grafico porque cada simulador tem a sua formula.

Nas taxas, a barra de erro e o intervalo de 95% de Wilson: com 10 episodios, 10 de 10 quer
dizer "entre 72% e 100%", e dois controladores cujos intervalos se sobrepoem nao foram separados
por esses episodios. Na velocidade, a barra de erro e o desvio-padrao entre episodios.

  ros2 run tp5_extras comparar_controles
  ros2 run tp5_extras comparar_controles --saida outra/pasta/base

Roda com o Python do sistema (numpy e matplotlib do apt). Saidas em
<ws>/log/tp5_extras/comparativo: barras.png e comparativo.md.
"""

import argparse
import csv
import os

from tp5_extras.ambiente import pasta_saida
from tp5_extras.estatistica import media_desvio, wilson

GRUPOS = (
    ('MetaDrive', 'mapa SCSCS com curvas, 3 faixas, sem tráfego', (
        ('PID', 'conducao/resultados/pid.csv'),
        ('BC', 'conducao/resultados/bc.csv'),
        ('BC (piloto sem\nperturbação)', 'conducao/resultados/bc_sem_perturbacao.csv'),
        ('volante parado', 'conducao/resultados/constante.csv'),
    )),
    ('highway-env', 'highway-fast-v0: rodovia reta, 3 faixas, 20 carros', (
        ('PPO', 'ppo/avaliacao/avaliacao_ppo.csv'),
        ('IDLE', 'ppo/avaliacao/avaliacao_idle.csv'),
        ('aleatória', 'ppo/avaliacao/avaliacao_aleatoria.csv'),
    )),
)
TAXAS = (('concluiu', 'concluiu a rota', 'tab:green'),
         ('colidiu', 'colidiu', 'tab:red'),
         ('saiu_da_pista', 'saiu da pista', 'tab:orange'))


def ler(arquivo):
    """Le um CSV de avaliacao e devolve o resumo do controlador (ou None se nao existir)."""
    if not os.path.isfile(arquivo):
        return None
    with open(arquivo, newline='', encoding='utf-8') as arq:
        linhas = list(csv.DictReader(arq))
    if not linhas:
        return None
    resumo = {'n': len(linhas), 'vel': media_desvio([linha['vel_media'] for linha in linhas]),
              'sementes': (linhas[0]['semente'], linhas[-1]['semente'])}
    for coluna, _, _ in TAXAS:
        resumo[coluna] = sum(int(linha[coluna]) for linha in linhas) \
            if coluna in linhas[0] else None
    return resumo


def texto_da_taxa(resumo, coluna):
    """Formata 'k/n (a% a b%)' ou '-' quando a coluna nao existe naquele simulador."""
    if resumo[coluna] is None:
        return '-'
    baixo, alto = wilson(resumo[coluna], resumo['n'])
    return '%d/%d (%.0f%% a %.0f%%)' % (resumo[coluna], resumo['n'], 100 * baixo, 100 * alto)


def montar_tabela(dados):
    """Monta a tabela em Markdown e as observacoes sobre intervalos que se sobrepoem."""
    linhas = [
        '# PID x Behavioral Cloning x PPO', '',
        'Taxas com o intervalo de 95% de Wilson; velocidade: media ± desvio-padrao entre '
        'episodios. Cada controlador so se compara com os do mesmo simulador.', '',
        '| simulador | controlador | episodios (sementes) | concluiu a rota | colidiu | saiu '
        'da pista | velocidade media (km/h) |', '|---|---|---|---|---|---|---|']
    for simulador, descricao, itens in dados:
        for rotulo, r in itens:
            linhas.append('| %s (%s) | %s | %d (%s a %s) | %s | %s | %s | %.1f ± %.1f |' % (
                simulador, descricao, rotulo.replace('\n', ' '), r['n'], r['sementes'][0],
                r['sementes'][1], texto_da_taxa(r, 'concluiu'), texto_da_taxa(r, 'colidiu'),
                texto_da_taxa(r, 'saiu_da_pista'), r['vel'][0], r['vel'][1]))
    linhas += ['', '## Pares que estes episodios nao separam', '']
    achou = False
    for simulador, _, itens in dados:
        for i, (rotulo_a, a) in enumerate(itens):
            for rotulo_b, b in itens[i + 1:]:
                for coluna, nome, _ in TAXAS:
                    if a[coluna] is None or b[coluna] is None or a[coluna] == b[coluna]:
                        continue
                    ia, ib = wilson(a[coluna], a['n']), wilson(b[coluna], b['n'])
                    if ia[0] <= ib[1] and ib[0] <= ia[1]:
                        achou = True
                        linhas.append(
                            '- %s, "%s": %s %d/%d e %s %d/%d tem intervalos que se sobrepoem.'
                            % (simulador, nome, rotulo_a.replace('\n', ' '), a[coluna], a['n'],
                               rotulo_b.replace('\n', ' '), b[coluna], b['n']))
    if not achou:
        linhas.append('- Nenhum: onde as contagens diferem, os intervalos nao se tocam.')
    linhas += ['', 'Contagens iguais (por exemplo 10/10 e 10/10) tambem nao provam que dois '
               'controladores sao iguais: dizem que estes episodios nao mostraram diferenca.', '']
    return '\n'.join(linhas)


def desenhar(dados, arquivo):
    """Grava o grafico de barras: uma coluna por simulador; taxas em cima, velocidade embaixo."""
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    larguras = [max(2, len(itens)) for _, _, itens in dados]
    figura, eixos = plt.subplots(2, len(dados), figsize=(13, 7.2), squeeze=False,
                                 gridspec_kw={'width_ratios': larguras,
                                              'height_ratios': [2.2, 1]})
    for coluna, (simulador, descricao, itens) in enumerate(dados):
        eixo = eixos[0][coluna]
        taxas = [t for t in TAXAS if any(r[t[0]] is not None for _, r in itens)]
        largura = 0.8 / len(taxas)
        for j, (chave, nome, cor) in enumerate(taxas):
            for i, (_, r) in enumerate(itens):
                if r[chave] is None:
                    continue
                p = 100.0 * r[chave] / r['n']
                baixo, alto = wilson(r[chave], r['n'])
                x = i - 0.4 + largura * (j + 0.5)
                eixo.bar(x, p, largura * 0.92, color=cor, label=nome if i == 0 else None,
                         yerr=[[max(0.0, p - 100 * baixo)], [max(0.0, 100 * alto - p)]],
                         capsize=3, error_kw={'elinewidth': 1.0, 'ecolor': '0.25'})
                eixo.text(x, 100 * alto + 2.5, '%d/%d' % (r[chave], r['n']), ha='center',
                          va='bottom', fontsize=8)
        eixo.set_xticks(range(len(itens)))
        eixo.set_xticklabels([rotulo for rotulo, _ in itens])
        eixo.set_ylim(0, 118)
        eixo.set_yticks(range(0, 101, 20))
        eixo.set_ylabel('episódios (%)')
        eixo.set_title('%s\n%s' % (simulador, descricao), fontsize=10)
        eixo.grid(axis='y', alpha=0.3)
        eixo.legend(loc='center right', fontsize=8)

        eixo = eixos[1][coluna]
        medias = [r['vel'][0] for _, r in itens]
        desvios = [r['vel'][1] for _, r in itens]
        eixo.bar(range(len(itens)), medias, 0.5, color='tab:blue', yerr=desvios, capsize=3,
                 error_kw={'elinewidth': 1.0, 'ecolor': '0.25'})
        for i, (media, desvio) in enumerate(zip(medias, desvios)):
            eixo.text(i, media + desvio + 1.5, '%.1f' % media, ha='center', va='bottom',
                      fontsize=8)
        eixo.set_xticks(range(len(itens)))
        eixo.set_xticklabels([rotulo for rotulo, _ in itens])
        eixo.set_ylim(0, max(m + d for m, d in zip(medias, desvios)) * 1.25)
        eixo.set_ylabel('velocidade média (km/h)')
        eixo.grid(axis='y', alpha=0.3)
    figura.suptitle('PID × Behavioral Cloning × PPO: cada controlador ao lado das linhas de '
                    'base do seu simulador\nbarras de erro: intervalo de 95% de Wilson (taxas) '
                    'e desvio-padrão (velocidade); só se comparam barras da mesma coluna',
                    fontsize=10)
    figura.tight_layout()
    figura.savefig(arquivo, dpi=120)
    plt.close(figura)


def main(argv=None):
    ap = argparse.ArgumentParser(description='Tabela e grafico de barras PID x BC x PPO')
    ap.add_argument('--saida', default=None, help='pasta base (padrao <ws>/log/tp5_extras)')
    args = ap.parse_args(argv)

    base = pasta_saida('', args.saida)
    dados, faltam = [], []
    for simulador, descricao, itens in GRUPOS:
        presentes = []
        for rotulo, caminho in itens:
            resumo = ler(os.path.join(base, *caminho.split('/')))
            if resumo is None:
                faltam.append(caminho)
            else:
                presentes.append((rotulo, resumo))
        if presentes:
            dados.append((simulador, descricao, presentes))
    for caminho in faltam:
        print('[comparar] nao achei %s' % caminho)
    if not dados:
        raise SystemExit('[comparar] nenhum CSV de avaliacao em %s: rode antes '
                         '`avaliar_conducao` e `avaliar_ppo`' % base)
    pasta = os.path.join(base, 'comparativo')
    os.makedirs(pasta, exist_ok=True)
    tabela = montar_tabela(dados)
    with open(os.path.join(pasta, 'comparativo.md'), 'w', encoding='utf-8') as arq:
        arq.write(tabela)
    desenhar(dados, os.path.join(pasta, 'barras.png'))
    print(tabela)
    print('[comparar] saidas em %s (barras.png, comparativo.md)' % pasta)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
