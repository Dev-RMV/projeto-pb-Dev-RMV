"""
A regua da conducao: a mesma medida para o PID, para o Behavioral Cloning e para o volante parado.

Roda N episodios (10) com sementes FIXAS (100 a 109) no cenario de `estrada.py` e grava uma linha
por episodio:

  concluiu        1 se o MetaDrive informou arrive_dest (chegou ao fim da rota)
  colidiu         1 se BATEU em veiculo, objeto, predio ou pessoa; sair da pista NAO conta aqui
  saiu_da_pista   1 se o MetaDrive informou out_of_road (fora das faixas ou sobre a linha
                  continua)
  vel_media       media da velocidade em todos os passos, km/h
  passos          passos de 0,1 s ate o fim do episodio
  recompensa      soma da recompensa do MetaDrive (so se compara dentro deste simulador)
  fracao_rota     fracao da rota percorrida (0 a 1; cerca de 0,99 ao chegar)
  motivo          por que o episodio acabou
  erro_lat_medio_m, erro_lat_max_m   distancia ao centro da faixa, medida do estado
  var_direcao     media de |direcao(t) - direcao(t-1)|: o quanto o volante oscila
  tempo_parede_s

As tres primeiras medidas sao as que o TP pede (conclusao de rota, colisoes e velocidade media).
O erro lateral e o EMPURRAO completam a comparacao: com `--empurrao V`, do passo 40 ao 49 (4 a
5 s, ainda na primeira reta) o volante e forcado a V, qualquer que seja o controlador; mede se
ele sabe VOLTAR ao centro da faixa. `--trajetoria arquivo.csv` grava o desvio passo a passo do
primeiro episodio e `--figura` desenha as trajetorias de varios controladores lado a lado.

  ros2 run tp5_extras avaliar_conducao --controlador pid
  ros2 run tp5_extras avaliar_conducao --controlador constante --direcao 0.0
  ros2 run tp5_extras avaliar_conducao --controlador bc            # usa <saida>/bc/bc.keras
  ros2 run tp5_extras avaliar_conducao --controlador pid --empurrao 0.06 --episodios 1 \
      --nome pid_empurrao --trajetoria
  ros2 run tp5_extras avaliar_conducao --figura pid_empurrao bc_empurrao
  ros2 run tp5_extras avaliar_conducao --varrer                    # tabela dos ganhos do PID

Saidas em <ws>/log/tp5_extras/conducao/resultados: <nome>.csv, <nome>_resumo.md e, com
--trajetoria, traj_<nome>.csv; com --figura, empurrao.png; com --varrer, pid_varredura.md.
"""

import argparse
import csv
import os
import time

import numpy as np

from tp5_extras.ambiente import encerrar_processo, pasta_saida
from tp5_extras.conducao import estrada
from tp5_extras.conducao.pid import acelerador, KD, KI, KP, OLHAR_M, PilotoConstante, PilotoPID
from tp5_extras.conducao.pid import VEL_ALVO_KMH
from tp5_extras.estatistica import media_desvio, taxa_com_intervalo

COLUNAS = ['episodio', 'semente', 'concluiu', 'colidiu', 'vel_media', 'passos', 'recompensa',
           'fracao_rota', 'saiu_da_pista', 'motivo', 'erro_lat_medio_m', 'erro_lat_max_m',
           'var_direcao', 'tempo_parede_s']
EMPURRAO_INICIO, EMPURRAO_PASSOS = 40, 10
CAMPOS_TRAJETORIA = ['passo', 't_s', 'desvio_m', 'rumo_rad', 'direcao', 'vel_kmh', 'empurrado']


class PilotoBC:
    """A rede do Behavioral Cloning dirigindo: ve so a camera; o acelerador e o comum."""

    def __init__(self, arquivo, vel_alvo=VEL_ALVO_KMH, inverter_canais=False):
        # a inferencia de um quadro e leve: fica na CPU, e a placa de video so desenha a camera
        os.environ.setdefault('CUDA_VISIBLE_DEVICES', '-1')
        os.environ.setdefault('TF_CPP_MIN_LOG_LEVEL', '2')
        import tensorflow as tf

        self.modelo = tf.keras.models.load_model(arquivo, compile=False)
        self.prever = tf.function(lambda x: self.modelo(x, training=False))
        self.vel_alvo = float(vel_alvo)
        self.inverter = bool(inverter_canais)
        self.nome = 'bc %s v=%g' % (os.path.basename(arquivo), vel_alvo)
        self.tempos = []

    def reiniciar(self):
        """Nao faz nada: a rede nao guarda memoria entre quadros."""

    def agir(self, env, obs):
        """Passa o quadro da camera pela rede e devolve (direcao, acelerador)."""
        quadro = estrada.quadro_bgr(obs)
        if self.inverter:
            quadro = quadro[..., ::-1]
        t0 = time.perf_counter()
        saida = self.prever(estrada.preparar(quadro)[np.newaxis].astype(np.float32))
        self.tempos.append(time.perf_counter() - t0)
        direcao = float(np.clip(np.asarray(saida).reshape(-1)[0], -1.0, 1.0))
        return direcao, acelerador(env.agent.speed_km_h, self.vel_alvo)


def rodar(controlador, episodios=10, semente=estrada.SEMENTE_AVALIACAO, camera=False,
          empurrao=0.0, trajetoria=None, trafego=0.0, janela=False, avisar=print):
    """
    Roda os episodios e devolve a lista de linhas (dicts com as COLUNAS).

    trajetoria: caminho de um CSV para gravar o primeiro episodio passo a passo (ou None).
    """
    if camera:
        estrada.exigir_tela()
    env = estrada.criar_ambiente(semente, episodios, camera=camera, trafego=trafego,
                                 janela=janela)
    linhas = []
    try:
        for episodio in range(episodios):
            obs, _ = env.reset(seed=semente + episodio)
            controlador.reiniciar()
            carro = env.agent
            velocidades, erros, direcoes, pontos = [], [], [], []
            recompensa, info, truncado, t0 = 0.0, {}, False, time.time()
            for passo in range(estrada.HORIZONTE + 5):
                direcao, pedal = controlador.agir(env, obs)
                empurrado = bool(empurrao) and \
                    EMPURRAO_INICIO <= passo < EMPURRAO_INICIO + EMPURRAO_PASSOS
                if empurrado:
                    direcao = float(empurrao)
                desvio, rumo = estrada.erros_da_faixa(carro)
                pontos.append({'passo': passo, 't_s': '%.1f' % (passo * estrada.DT_S),
                               'desvio_m': '%.4f' % desvio, 'rumo_rad': '%.4f' % rumo,
                               'direcao': '%.4f' % direcao,
                               'vel_kmh': '%.2f' % carro.speed_km_h,
                               'empurrado': int(empurrado)})
                obs, r, terminado, truncado, info = env.step([direcao, pedal])
                recompensa += float(r)
                velocidades.append(float(carro.speed_km_h))
                erros.append(abs(estrada.erros_da_faixa(carro)[0]))
                direcoes.append(direcao)
                if terminado or truncado:
                    break
            if episodio == 0 and trajetoria:
                with open(trajetoria, 'w', newline='', encoding='utf-8') as arq:
                    escritor = csv.DictWriter(arq, fieldnames=CAMPOS_TRAJETORIA)
                    escritor.writeheader()
                    escritor.writerows(pontos)
            linha = {
                'episodio': episodio, 'semente': semente + episodio,
                'concluiu': int(bool(info.get('arrive_dest'))),
                'colidiu': int(any(info.get(chave) for chave in estrada.BATIDAS)),
                'vel_media': round(float(np.mean(velocidades)), 2),
                'passos': len(velocidades), 'recompensa': round(recompensa, 2),
                'fracao_rota': round(float(info.get('route_completion', 0.0)), 4),
                'saiu_da_pista': int(bool(info.get('out_of_road'))),
                'motivo': estrada.motivo_do_fim(info, truncado),
                'erro_lat_medio_m': round(float(np.mean(erros)), 4),
                'erro_lat_max_m': round(float(np.max(erros)), 4),
                'var_direcao': round(float(np.mean(np.abs(np.diff(direcoes)))), 4)
                if len(direcoes) > 1 else 0.0,
                'tempo_parede_s': round(time.time() - t0, 1),
            }
            linhas.append(linha)
            avisar('[regua] ep %d semente %d: %-12s rota %.3f  vel %.1f km/h  erro lateral '
                   'medio %.3f m (max %.2f)  %d passos em %.0f s'
                   % (episodio, linha['semente'], linha['motivo'], linha['fracao_rota'],
                      linha['vel_media'], linha['erro_lat_medio_m'], linha['erro_lat_max_m'],
                      linha['passos'], linha['tempo_parede_s']))
    finally:
        env.close()
    return linhas


def resumir(linhas):
    """Devolve o resumo das linhas: contagens das colunas 0/1 e (media, desvio) das outras."""
    n = len(linhas)
    resumo = {'episodios': n}
    for coluna in ('concluiu', 'colidiu', 'saiu_da_pista'):
        resumo[coluna] = sum(int(linha[coluna]) for linha in linhas)
    for coluna in ('vel_media', 'passos', 'recompensa', 'fracao_rota', 'erro_lat_medio_m',
                   'erro_lat_max_m', 'var_direcao'):
        resumo[coluna] = media_desvio([linha[coluna] for linha in linhas])
    return resumo


def texto_do_resumo(nome, descricao, linhas, cenario):
    """Monta o resumo em Markdown de uma avaliacao."""
    r = resumir(linhas)
    n = r['episodios']
    sementes = [linha['semente'] for linha in linhas]
    partes = [
        '# Regua da conducao: %s' % nome, '',
        'Controlador: `%s`. Cenario: %s. Sementes %d a %d.'
        % (descricao, cenario, min(sementes), max(sementes)), '',
        '| medida | valor |', '|---|---|',
        '| episodios | %d |' % n,
        '| concluiu (intervalo de 95%% de Wilson) | %s |' % taxa_com_intervalo(r['concluiu'], n),
        '| colidiu | %s |' % taxa_com_intervalo(r['colidiu'], n),
        '| saiu_da_pista | %s |' % taxa_com_intervalo(r['saiu_da_pista'], n),
    ]
    for coluna, formato in (('vel_media', '%.1f ± %.1f km/h'), ('passos', '%.0f ± %.0f'),
                            ('recompensa', '%.1f ± %.1f'), ('fracao_rota', '%.3f ± %.3f'),
                            ('erro_lat_medio_m', '%.3f ± %.3f m'),
                            ('erro_lat_max_m', '%.3f ± %.3f m'),
                            ('var_direcao', '%.4f ± %.4f')):
        partes.append('| %s (media ± desvio-padrao) | %s |' % (coluna, formato % r[coluna]))
    partes += ['', 'Fim de cada episodio: ' + ', '.join(
        '%d %s' % (linha['semente'], linha['motivo']) for linha in linhas) + '.', '']
    return '\n'.join(partes)


VARREDURA = (
    # (grupo, kp, ki, kd, olhar, velocidade-alvo)
    ('so proporcional', 0.2, 0.0, 0.0, 0.0, VEL_ALVO_KMH),
    ('so proporcional', 0.6, 0.0, 0.0, 0.0, VEL_ALVO_KMH),
    ('so proporcional', 1.0, 0.0, 0.0, 0.0, VEL_ALVO_KMH),
    ('proporcional + derivativo', 0.2, 0.0, 0.1, 0.0, VEL_ALVO_KMH),
    ('proporcional + derivativo', 0.4, 0.0, 0.2, 0.0, VEL_ALVO_KMH),
    ('proporcional + derivativo', KP, 0.0, KD, 0.0, VEL_ALVO_KMH),
    ('proporcional + derivativo', 0.8, 0.0, 0.3, 0.0, VEL_ALVO_KMH),
    ('proporcional + derivativo', 1.0, 0.0, 0.4, 0.0, VEL_ALVO_KMH),
    ('derivativo demais', KP, 0.0, 0.6, 0.0, VEL_ALVO_KMH),
    ('com integral', KP, 0.02, KD, 0.0, VEL_ALVO_KMH),
    ('com integral', KP, 0.1, KD, 0.0, VEL_ALVO_KMH),
    ('termo de rumo no lugar do derivativo', 0.5, 0.0, 0.0, 5.0, VEL_ALVO_KMH),
    ('outras velocidades', KP, KI, KD, OLHAR_M, 30.0),
    ('outras velocidades', KP, KI, KD, OLHAR_M, 50.0),
    ('outras velocidades', KP, KI, KD, OLHAR_M, 60.0),
)


def varrer(pasta, episodios, semente, empurrao=0.06):
    """Mede cada conjunto de ganhos da VARREDURA, sem e com empurrao, e grava a tabela."""
    linhas = [
        '# Varredura dos ganhos do PID de direcao', '',
        'Cada linha: %d episodios (sementes %d a %d) no cenario da regua, mapa %s, sem trafego. '
        'A ultima coluna repete os episodios com um empurrao de %+g no volante do passo %d ao '
        '%d. Ganhos escolhidos: Kp %g, Ki %g, Kd %g, olhar %g m, %g km/h.'
        % (episodios, semente, semente + episodios - 1, estrada.MAPA, empurrao, EMPURRAO_INICIO,
           EMPURRAO_INICIO + EMPURRAO_PASSOS - 1, KP, KI, KD, OLHAR_M, VEL_ALVO_KMH), '',
        '| grupo | Kp | Ki | Kd | olhar (m) | alvo (km/h) | concluiu | saiu | vel. media (km/h) '
        '| erro lateral medio (m) | erro lateral max. (m) | var. direcao | erro max. com '
        'empurrao (m) |',
        '|---|---|---|---|---|---|---|---|---|---|---|---|---|']

    def calado(*_):
        return None

    for grupo, kp, ki, kd, olhar, vel in VARREDURA:
        livre = resumir(rodar(PilotoPID(kp, ki, kd, olhar, vel), episodios, semente,
                              avisar=calado))
        empurrado = resumir(rodar(PilotoPID(kp, ki, kd, olhar, vel), episodios, semente,
                                  empurrao=empurrao, avisar=calado))
        escolhido = (kp, ki, kd, olhar, vel) == (KP, KI, KD, OLHAR_M, VEL_ALVO_KMH)
        linha = '| %s%s | %g | %g | %g | %g | %g | %d/%d | %d/%d | %.1f | %.3f | %.2f | %.4f ' \
                '| %.2f (%d/%d concluiram) |' % (
                    grupo, ' **(escolhido)**' if escolhido else '', kp, ki, kd, olhar, vel,
                    livre['concluiu'], episodios, livre['saiu_da_pista'], episodios,
                    livre['vel_media'][0], livre['erro_lat_medio_m'][0],
                    livre['erro_lat_max_m'][0], livre['var_direcao'][0],
                    empurrado['erro_lat_max_m'][0], empurrado['concluiu'], episodios)
        linhas.append(linha)
        print('[regua] ' + linha, flush=True)
    arquivo = os.path.join(pasta, 'pid_varredura.md')
    with open(arquivo, 'w', encoding='utf-8') as arq:
        arq.write('\n'.join(linhas) + '\n')
    return arquivo


def desenhar_trajetorias(pasta, nomes, arquivo):
    """Desenha o desvio lateral no tempo de varias trajetorias gravadas (traj_<nome>.csv)."""
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    figura, eixos = plt.subplots(2, 1, figsize=(9, 5.6), sharex=True,
                                 gridspec_kw={'height_ratios': [3, 1.4]})
    cores = ['tab:blue', 'tab:red', 'tab:green', 'tab:purple']
    fim = 0.0
    for nome, cor in zip(nomes, cores):
        with open(os.path.join(pasta, 'traj_%s.csv' % nome), newline='', encoding='utf-8') as arq:
            pontos = list(csv.DictReader(arq))
        t = [float(p['t_s']) for p in pontos]
        desvio = [float(p['desvio_m']) for p in pontos]
        rotulo = '%s (máx. %.2f m)' % (
            nome.replace('_empurrao', '').replace('_', ' ').replace('bc', 'BC').replace(
                'perturbacao', 'perturbação').replace(
                'pid', 'PID'), max(abs(d) for d in desvio))
        eixos[0].plot(t, desvio, color=cor, label=rotulo)
        eixos[1].plot(t, [float(p['direcao']) for p in pontos], color=cor)
        empurrados = [float(p['t_s']) for p in pontos if p['empurrado'] == '1']
        if empurrados:
            for eixo in eixos:
                eixo.axvspan(min(empurrados), max(empurrados) + estrada.DT_S, color='0.85')
        fim = max(fim, t[-1])
    eixos[0].axhline(0.0, color='k', linewidth=0.6)
    for limite in (-3.5, 3.5):
        eixos[0].axhline(limite, color='0.5', linewidth=0.6, linestyle='--')
    eixos[0].set_ylabel('desvio do centro da faixa (m)\n+ = esquerda')
    eixos[0].set_title('Empurrão no volante (faixa cinza): o desvio lateral no tempo\n'
                       'linhas tracejadas = centro das faixas vizinhas (±3,5 m)')
    eixos[0].legend(loc='upper right')
    eixos[0].grid(alpha=0.3)
    eixos[1].set_ylabel('direção')
    eixos[1].set_xlabel('tempo simulado (s)')
    eixos[1].set_xlim(0.0, min(fim, 30.0))
    eixos[1].grid(alpha=0.3)
    figura.tight_layout()
    figura.savefig(arquivo, dpi=120)
    plt.close(figura)


def main(argv=None):
    ap = argparse.ArgumentParser(description='Regua da conducao no MetaDrive (PID, BC, constante)')
    ap.add_argument('--controlador', choices=('pid', 'bc', 'constante'), default='pid')
    ap.add_argument('--nome', default=None,
                    help='nome dos arquivos de saida (padrao: o do controlador)')
    ap.add_argument('--episodios', type=int, default=10)
    ap.add_argument('--semente', type=int, default=estrada.SEMENTE_AVALIACAO,
                    help='primeira semente (padrao 100: estradas fora do dataset)')
    ap.add_argument('--saida', default=None, help='pasta base (padrao <ws>/log/tp5_extras)')
    ap.add_argument('--kp', type=float, default=KP)
    ap.add_argument('--ki', type=float, default=KI)
    ap.add_argument('--kd', type=float, default=KD)
    ap.add_argument('--olhar', type=float, default=OLHAR_M,
                    help='metros a frente do termo de rumo (0 = PID so sobre o desvio)')
    ap.add_argument('--vel', type=float, default=VEL_ALVO_KMH, help='velocidade-alvo (km/h)')
    ap.add_argument('--direcao', type=float, default=0.0, help='volante do controlador constante')
    ap.add_argument('--modelo', default=None,
                    help='modelo .keras do BC (padrao <saida>/conducao/bc/bc.keras)')
    ap.add_argument('--inverter_canais', action='store_true',
                    help='BC: entrega o quadro em RGB a rede treinada em BGR (teste de preparo)')
    ap.add_argument('--empurrao', type=float, default=0.0,
                    help='forca o volante a este valor do passo 40 ao 49')
    ap.add_argument('--trajetoria', action='store_true',
                    help='grava traj_<nome>.csv com o primeiro episodio passo a passo')
    ap.add_argument('--trafego', type=float, default=0.0, help='densidade de trafego (0 a 1)')
    ap.add_argument('--janela', action='store_true', help='abre a janela do simulador')
    ap.add_argument('--figura', nargs='+', default=None, metavar='NOME',
                    help='so desenha empurrao.png com as trajetorias gravadas desses nomes')
    ap.add_argument('--varrer', action='store_true',
                    help='mede a lista de ganhos do PID e grava pid_varredura.md')
    args = ap.parse_args(argv)

    base = pasta_saida('conducao', args.saida)
    pasta = os.path.join(base, 'resultados')
    os.makedirs(pasta, exist_ok=True)
    if args.varrer:
        print('[regua] varredura salva em %s' % varrer(pasta, args.episodios, args.semente))
        return 0
    if args.figura:
        arquivo = os.path.join(pasta, 'empurrao.png')
        desenhar_trajetorias(pasta, args.figura, arquivo)
        print('[regua] figura em %s' % arquivo)
        return 0

    if args.controlador == 'pid':
        controlador = PilotoPID(args.kp, args.ki, args.kd, args.olhar, args.vel)
    elif args.controlador == 'constante':
        controlador = PilotoConstante(args.direcao, args.vel)
    else:
        modelo = args.modelo or os.path.join(base, 'bc', 'bc.keras')
        if not os.path.isfile(modelo):
            raise SystemExit('[regua] modelo nao encontrado: %s (rode antes `treinar_bc`)'
                             % modelo)
        controlador = PilotoBC(modelo, args.vel, args.inverter_canais)
    nome = args.nome or args.controlador
    cenario = 'MetaDrive, mapa %s, %d faixas, trafego %g, horizonte de %d passos' % (
        estrada.MAPA, estrada.FAIXAS, args.trafego, estrada.HORIZONTE)
    if args.empurrao:
        cenario += ', empurrao de %+g no volante do passo %d ao %d' % (
            args.empurrao, EMPURRAO_INICIO, EMPURRAO_INICIO + EMPURRAO_PASSOS - 1)
    print('[regua] %s: %d episodios, sementes %d a %d; %s'
          % (controlador.nome, args.episodios, args.semente,
             args.semente + args.episodios - 1, cenario), flush=True)
    trajetoria = os.path.join(pasta, 'traj_%s.csv' % nome) if args.trajetoria else None
    t0 = time.time()
    linhas = rodar(controlador, args.episodios, args.semente,
                   camera=args.controlador == 'bc', empurrao=args.empurrao,
                   trajetoria=trajetoria, trafego=args.trafego, janela=args.janela)
    with open(os.path.join(pasta, nome + '.csv'), 'w', newline='', encoding='utf-8') as arq:
        escritor = csv.DictWriter(arq, fieldnames=COLUNAS)
        escritor.writeheader()
        escritor.writerows(linhas)
    texto = texto_do_resumo(nome, controlador.nome, linhas, cenario)
    tempos = getattr(controlador, 'tempos', None)
    if tempos:
        texto += '\nInferencia da rede: %.1f ms por quadro (mediana de %d quadros, CPU).\n' % (
            1000.0 * float(np.median(tempos)), len(tempos))
    with open(os.path.join(pasta, nome + '_resumo.md'), 'w', encoding='utf-8') as arq:
        arq.write(texto)
    print()
    print(texto)
    print('[regua] %d episodios em %.0f s; saidas em %s (%s.csv, %s_resumo.md)'
          % (len(linhas), time.time() - t0, pasta, nome, nome))
    if args.controlador == 'bc':
        encerrar_processo(0)             # TensorFlow + panda3d: ver ambiente.encerrar_processo
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
