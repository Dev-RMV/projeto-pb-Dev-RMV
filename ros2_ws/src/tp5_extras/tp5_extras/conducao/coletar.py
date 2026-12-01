"""
Coleta do dataset do Behavioral Cloning: quadros da camera + velocidade e angulo de direcao.

O piloto e AUTOMATICO: o PID de direcao (`pid.py`), que dirige pelo estado do simulador. Cada
quadro gravado leva, no `acoes.csv`, a velocidade do carro e a direcao que o piloto comandou
(de -1 a 1, e o angulo das rodas em graus). A coluna `piloto` diz quem dirigiu cada quadro.

O par gravado e (quadro ANTES do passo, acao daquele passo): a imagem que o piloto tinha quando
decidiu. Grava-se um quadro a cada 2 passos (0,2 s); quadros a 0,1 s sao quase a mesma imagem.
Os episodios usam as sementes 0, 1, 2... ate completar os quadros pedidos; a regua mede o BC nas
sementes 100 a 109, estradas que nao estao aqui.

Um piloto que nunca erra so mostra o carro no centro da faixa, e a rede treinada nele nao aprende
a VOLTAR quando se afasta. Por isso, com `--perturbar A` (padrao 0,06), o coletor empurra o
volante de tempos em tempos: por 5 a 10 passos a direcao aplicada ao carro e +-A (sorteado
entre 50% e 100% de A), e o carro sai do centro. O ROTULO gravado continua sendo o que o PID
comandou, isto e, a correcao; assim o dataset ganha quadros de recuperacao. A coluna
`direcao_aplicada` guarda o que foi de fato para o volante e `perturbado` marca esses passos.
Com `--perturbar 0` o piloto dirige sem empurroes.

  ros2 run tp5_extras coletar_bc                     # 1000 quadros com empurroes de 0,06
  ros2 run tp5_extras coletar_bc --perturbar 0       # piloto sem perturbacao
  ros2 run tp5_extras coletar_bc --quadros 2000 --saida /tmp/outro

Saida: <ws>/log/tp5_extras/conducao/dataset/quadroNNNNN.png (160 x 120, BGR) e acoes.csv.
"""

import argparse
import csv
import os
import shutil
import time

import numpy as np

from tp5_extras.ambiente import pasta_saida
from tp5_extras.conducao import estrada
from tp5_extras.conducao.pid import PilotoPID

CAMPOS = ['indice', 'arquivo', 'episodio', 'semente', 'passo', 'direcao', 'angulo_rodas_graus',
          'direcao_aplicada', 'acelerador', 'vel_kmh', 'desvio_m', 'rumo_rad', 'perturbado',
          'piloto']
ANGULO_MAX_GRAUS = 40.0           # rodas com o volante todo virado (max_steering do MetaDrive)
INTERVALO_EMPURRAO = (50, 90)     # passos entre dois empurroes
DURACAO_EMPURRAO = (5, 10)        # passos de cada empurrao
INICIO_LIVRE = 30                 # passos do comeco do episodio sem empurrao


def main(argv=None):
    import cv2

    ap = argparse.ArgumentParser(description='Dataset do Behavioral Cloning (piloto PID)')
    ap.add_argument('--quadros', type=int, default=1000)
    ap.add_argument('--passo', type=int, default=2, help='grava um quadro a cada N passos')
    ap.add_argument('--semente', type=int, default=estrada.SEMENTE_COLETA,
                    help='semente do primeiro episodio')
    ap.add_argument('--perturbar', type=float, default=0.06,
                    help='amplitude dos empurroes no volante (0 = piloto sem perturbacao)')
    ap.add_argument('--semente_perturbacao', type=int, default=2026)
    ap.add_argument('--saida', default=None, help='pasta base (padrao <ws>/log/tp5_extras)')
    args = ap.parse_args(argv)

    estrada.exigir_tela()
    base = pasta_saida('conducao', args.saida)
    pasta = os.path.join(base, 'dataset')
    if os.path.isdir(pasta):
        if os.listdir(pasta) and not os.path.isfile(os.path.join(pasta, 'acoes.csv')):
            raise SystemExit('[coletar] %s existe e nao e um dataset deste script; apague-a ou '
                             'use --saida' % pasta)
        shutil.rmtree(pasta)
    os.makedirs(pasta)
    piloto = PilotoPID()
    nome_piloto = 'pid+perturbacao' if args.perturbar else 'pid'
    sorteio = np.random.default_rng(args.semente_perturbacao)
    max_episodios = 4 + args.quadros * args.passo // 300
    env = estrada.criar_ambiente(args.semente, max_episodios, camera=True)
    gravados, t0 = 0, time.time()
    print('[coletar] %d quadros, um a cada %d passos, piloto %s (%s); pasta %s'
          % (args.quadros, args.passo, nome_piloto, piloto.nome, pasta), flush=True)
    try:
        with open(os.path.join(pasta, 'acoes.csv'), 'w', newline='', encoding='utf-8') as arq:
            escritor = csv.DictWriter(arq, fieldnames=CAMPOS)
            escritor.writeheader()
            for episodio in range(max_episodios):
                if gravados >= args.quadros:
                    break
                obs, _ = env.reset(seed=args.semente + episodio)
                piloto.reiniciar()
                carro = env.agent
                proximo = INICIO_LIVRE + int(sorteio.integers(*INTERVALO_EMPURRAO))
                resta, valor, no_episodio, motivo = 0, 0.0, 0, 'max_step'
                for passo in range(estrada.HORIZONTE):
                    direcao, pedal = piloto.agir(env, obs)
                    if args.perturbar and resta == 0 and passo >= proximo:
                        resta = int(sorteio.integers(*DURACAO_EMPURRAO))
                        valor = float(sorteio.choice((-1.0, 1.0)) * args.perturbar
                                      * sorteio.uniform(0.5, 1.0))
                        proximo = passo + resta + int(sorteio.integers(*INTERVALO_EMPURRAO))
                    aplicada = valor if resta > 0 else direcao
                    if passo % args.passo == 0 and gravados < args.quadros:
                        desvio, rumo = estrada.erros_da_faixa(carro)
                        arquivo = 'quadro%05d.png' % gravados
                        cv2.imwrite(os.path.join(pasta, arquivo), estrada.quadro_bgr(obs))
                        escritor.writerow({
                            'indice': gravados, 'arquivo': arquivo, 'episodio': episodio,
                            'semente': args.semente + episodio, 'passo': passo,
                            'direcao': '%.5f' % direcao,
                            'angulo_rodas_graus': '%.3f' % (direcao * ANGULO_MAX_GRAUS),
                            'direcao_aplicada': '%.5f' % aplicada,
                            'acelerador': '%.4f' % pedal,
                            'vel_kmh': '%.2f' % carro.speed_km_h,
                            'desvio_m': '%.4f' % desvio, 'rumo_rad': '%.5f' % rumo,
                            'perturbado': int(resta > 0), 'piloto': nome_piloto})
                        gravados += 1
                        no_episodio += 1
                    resta = max(0, resta - 1)
                    obs, _, terminado, truncado, info = env.step([aplicada, pedal])
                    if terminado or truncado:
                        motivo = estrada.motivo_do_fim(info, truncado)
                        break
                    if gravados >= args.quadros:
                        motivo = 'dataset completo'
                        break
                print('[coletar] episodio %d (semente %d): %d quadros, fim por %s; total %d'
                      % (episodio, args.semente + episodio, no_episodio, motivo, gravados),
                      flush=True)
    finally:
        env.close()
    tempo = time.time() - t0
    print('[coletar] %d quadros em %.0f s (%.1f quadros/s) em %s'
          % (gravados, tempo, gravados / tempo if tempo else 0.0, pasta))
    if gravados < args.quadros:
        print('[coletar] AVISO: faltaram quadros; aumente o numero de episodios')
        return 1
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
