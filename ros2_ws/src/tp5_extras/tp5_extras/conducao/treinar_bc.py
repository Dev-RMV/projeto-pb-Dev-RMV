"""
Behavioral Cloning: CNN (TensorFlow/Keras) que preve a direcao a partir do quadro da camera.

Entrada: o quadro do dataset preparado por `estrada.preparar()` (35 x 80 x 3, BGR). Saida: a
direcao (-1 a 1). E uma regressao: a perda e o erro quadratico e a metrica que se le e o MAE em
unidades de volante (0,01 = 0,4 grau nas rodas).

Rede: 3 blocos Conv2D 3x3 -> BatchNormalization (momento 0,9) -> ReLU -> MaxPooling (16, 32 e
64 filtros), Flatten, Dense(64), Dropout(0,3) e Dense(1) linear. Decisoes que vieram de medir:

  saida linear   com tanh a saida satura logo no comeco e o gradiente some; o corte em [-1, 1]
                 fica para a hora de dirigir.
  rotulo x 10    o volante de uma curva aqui vale uns 0,06; com o rotulo nessa escala o caminho
                 mais curto para baixar a perda e responder sempre zero. A rede aprende a direcao
                 multiplicada por 10 e uma ultima camada (Rescaling) divide de volta: o modelo
                 salvo ja devolve a direcao.
  validacao      por EPISODIO: o ultimo episodio do dataset fica fora do treino. Quadros vizinhos
                 sao quase iguais; sorteando quadros a validacao veria a mesma estrada do treino.
  espelhamento   cada quadro de treino entra tambem espelhado na horizontal, com a direcao de
                 sinal trocado: uma curva a direita espelhada e uma curva a esquerda. Equilibra
                 os dois lados (--sem_espelho desliga).

Linhas de base, no mesmo episodio de validacao: prever sempre a media do treino e prever sempre
zero. Se a rede nao ganhar delas, nao aprendeu nada que sirva para dirigir. Os pesos guardados
sao os da epoca de menor MAE de validacao.

Dispositivo: `--dispositivo auto` (padrao) usa a GPU se o TensorFlow a encontrar e a CPU caso
contrario; `gpu` exige a GPU; `cpu` ignora a GPU.

  ros2 run tp5_extras treinar_bc
  ros2 run tp5_extras treinar_bc --dispositivo cpu --epocas 20
  ros2 run tp5_extras treinar_bc --dataset outra/pasta/dataset --saida outra/pasta

Saidas em <ws>/log/tp5_extras/conducao/bc: bc.keras, bc_curvas.png, bc_treino.json e
bc_tabela.txt.
"""

import argparse
import csv
import json
import os
import time

import numpy as np

from tp5_extras.ambiente import expor_cuda, pasta_saida
from tp5_extras.conducao import estrada

ESCALA = 10.0
MOMENTO_BN = 0.9
CURVA = 0.02                      # |direcao| a partir da qual o quadro conta como curva


def preparar_dispositivo(escolha):
    """Importa o TensorFlow ja com o dispositivo escolhido; devolve (tf, descricao, usa_gpu)."""
    if escolha == 'cpu':
        os.environ['CUDA_VISIBLE_DEVICES'] = '-1'
    else:
        expor_cuda()                     # reinicia o processo uma vez, se houver CUDA do pip
    os.environ.setdefault('TF_CPP_MIN_LOG_LEVEL', '2')
    import tensorflow as tf

    gpus = [] if escolha == 'cpu' else tf.config.list_physical_devices('GPU')
    if gpus:
        for gpu in gpus:
            tf.config.experimental.set_memory_growth(gpu, True)
        detalhes = tf.config.experimental.get_device_details(gpus[0])
        return tf, 'GPU (%s)' % detalhes.get('device_name', gpus[0].name), True
    if escolha == 'gpu':
        raise SystemExit('[bc] --dispositivo gpu, mas o TensorFlow nao encontrou GPU (falta o '
                         'driver NVIDIA ou o extra and-cuda no venv). Use --dispositivo auto.')
    motivo = 'pedida' if escolha == 'cpu' else 'nenhuma GPU encontrada pelo TensorFlow'
    return tf, 'CPU (%s)' % motivo, False


def carregar(pasta):
    """Le o dataset; devolve (imagens preparadas uint8, direcoes, episodios, linhas do CSV)."""
    import cv2

    arquivo = os.path.join(pasta, 'acoes.csv')
    if not os.path.isfile(arquivo):
        raise SystemExit('[bc] dataset nao encontrado em %s: rode antes `coletar_bc`' % pasta)
    with open(arquivo, newline='', encoding='utf-8') as arq:
        linhas = list(csv.DictReader(arq))
    imagens = np.stack([estrada.preparar(cv2.imread(os.path.join(pasta, linha['arquivo'])))
                        for linha in linhas])
    direcoes = np.array([float(linha['direcao']) for linha in linhas], np.float32)
    episodios = np.array([int(linha['episodio']) for linha in linhas])
    return imagens, direcoes, episodios, linhas


def criar_modelo(tf, formato, taxa):
    """Monta e compila a CNN de regressao; o modelo devolve a direcao ja na escala real."""
    camadas = tf.keras.layers
    entrada = tf.keras.Input(shape=formato)
    x = camadas.Rescaling(1.0 / 255.0)(entrada)
    for filtros in (16, 32, 64):
        x = camadas.Conv2D(filtros, 3, padding='same', use_bias=False)(x)
        x = camadas.BatchNormalization(momentum=MOMENTO_BN)(x)
        x = camadas.Activation('relu')(x)
        x = camadas.MaxPooling2D()(x)
    x = camadas.Flatten()(x)
    x = camadas.Dense(64, activation='relu')(x)
    x = camadas.Dropout(0.3)(x)
    x = camadas.Dense(1)(x)
    saida = camadas.Rescaling(1.0 / ESCALA, name='direcao')(x)
    modelo = tf.keras.Model(entrada, saida)

    def perda_escalada(real, previsto):
        return tf.reduce_mean(tf.square(ESCALA * (real - previsto)))

    modelo.compile(optimizer=tf.keras.optimizers.Adam(taxa), loss=perda_escalada,
                   metrics=[tf.keras.metrics.MeanAbsoluteError(name='mae')])
    return modelo


def mae(real, previsto):
    """Erro absoluto medio entre dois vetores (nan se vazios)."""
    return float(np.mean(np.abs(real - previsto))) if len(real) else float('nan')


def plotar(historico, bases, arquivo, dispositivo):
    """Grava as curvas de MAE de treino e de validacao, com as linhas de base."""
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    epocas = range(1, len(historico['mae']) + 1)
    figura, eixo = plt.subplots(figsize=(8, 4.2))
    eixo.plot(epocas, historico['mae'], color='tab:gray', label='treino')
    eixo.plot(epocas, historico['val_mae'], color='tab:blue',
              label='validação (episódio fora do treino)')
    eixo.axhline(bases['media'], color='tab:red', linestyle='--',
                 label='linha de base: sempre a média (%.3f)' % bases['media'])
    eixo.set_ylim(0.0, max(bases['media'], bases['zero']) * 1.6)
    eixo.set_xlabel('época')
    eixo.set_ylabel('MAE da direção (unidades de volante)')
    eixo.set_title('Behavioral Cloning: erro da direção prevista; treino em %s' % dispositivo)
    eixo.grid(alpha=0.3)
    eixo.legend(loc='upper right')
    figura.tight_layout()
    figura.savefig(arquivo, dpi=120)
    plt.close(figura)


def main(argv=None):
    ap = argparse.ArgumentParser(description='Behavioral Cloning: CNN que preve a direcao')
    ap.add_argument('--dataset', default=None,
                    help='pasta do dataset (padrao <saida>/conducao/dataset)')
    ap.add_argument('--saida', default=None, help='pasta base (padrao <ws>/log/tp5_extras)')
    ap.add_argument('--dispositivo', choices=('auto', 'gpu', 'cpu'), default='auto',
                    help='auto = GPU se o TensorFlow a encontrar, senao CPU')
    ap.add_argument('--epocas', type=int, default=40)
    ap.add_argument('--lote', type=int, default=32)
    ap.add_argument('--taxa', type=float, default=3e-4, help='taxa de aprendizado do Adam')
    ap.add_argument('--sem_espelho', action='store_true',
                    help='nao junta ao treino os quadros espelhados')
    ap.add_argument('--semente', type=int, default=42)
    args = ap.parse_args(argv)

    tf, dispositivo, usa_gpu = preparar_dispositivo(args.dispositivo)
    print('[bc] TensorFlow %s, dispositivo: %s' % (tf.__version__, dispositivo), flush=True)
    base = pasta_saida('conducao', args.saida)
    pasta_dataset = os.path.abspath(os.path.expanduser(args.dataset)) if args.dataset else \
        os.path.join(base, 'dataset')
    pasta = os.path.join(base, 'bc')
    os.makedirs(pasta, exist_ok=True)
    imagens, direcoes, episodios, linhas = carregar(pasta_dataset)
    ultimo = int(episodios.max())
    if ultimo == int(episodios.min()):
        raise SystemExit('[bc] o dataset tem um episodio so: nao ha como separar a validacao')
    treino, validacao = episodios != ultimo, episodios == ultimo
    x_treino, y_treino = imagens[treino], direcoes[treino]
    x_val, y_val = imagens[validacao], direcoes[validacao]
    espelhar = not args.sem_espelho
    if espelhar:
        x_treino = np.concatenate([x_treino, x_treino[:, :, ::-1, :]])
        y_treino = np.concatenate([y_treino, -y_treino])
    pilotos = sorted({linha['piloto'] for linha in linhas})
    print('[bc] dataset %s: %d quadros de %d episodios, piloto %s; treino %d quadros%s, '
          'validacao %d (episodio %d)'
          % (pasta_dataset, len(linhas), ultimo + 1, ', '.join(pilotos), len(y_treino),
             ' (com os espelhados)' if espelhar else '', len(y_val), ultimo), flush=True)

    media = float(direcoes[treino].mean())
    curva = np.abs(y_val) >= CURVA
    bases = {'media': mae(y_val, media), 'zero': mae(y_val, 0.0),
             'media_reta': mae(y_val[~curva], media), 'media_curva': mae(y_val[curva], media)}

    # mesma semente e operacoes deterministicas: o treino se repete na mesma maquina e no mesmo
    # dispositivo (entre GPU e CPU, ou entre maquinas, os pesos mudam)
    tf.keras.utils.set_random_seed(args.semente)
    tf.config.experimental.enable_op_determinism()
    modelo = criar_modelo(tf, x_treino.shape[1:], args.taxa)
    melhor = {'mae': float('inf'), 'pesos': None, 'epoca': 0}

    class GuardarMelhor(tf.keras.callbacks.Callback):

        def on_epoch_end(self, epoch, logs=None):
            if float(logs['val_mae']) < melhor['mae']:
                melhor.update(mae=float(logs['val_mae']), pesos=self.model.get_weights(),
                              epoca=epoch + 1)

    t0 = time.time()
    historico = modelo.fit(x_treino, y_treino, validation_data=(x_val, y_val),
                           epochs=args.epocas, batch_size=args.lote, shuffle=True, verbose=2,
                           callbacks=[GuardarMelhor()]).history
    tempo = time.time() - t0
    modelo.set_weights(melhor['pesos'])
    previsto = modelo.predict(x_val, batch_size=args.lote, verbose=0).reshape(-1)
    previsto_treino = modelo.predict(imagens[treino], batch_size=args.lote,
                                     verbose=0).reshape(-1)
    modelo.save(os.path.join(pasta, 'bc.keras'))
    plotar(historico, bases, os.path.join(pasta, 'bc_curvas.png'), dispositivo)

    resumo = {
        'dataset': pasta_dataset, 'quadros': len(linhas), 'episodios': ultimo + 1,
        'piloto': pilotos, 'quadros_de_treino': int(len(y_treino)), 'espelhamento': espelhar,
        'quadros_de_validacao': int(len(y_val)), 'episodio_de_validacao': ultimo,
        'validacao_reta_curva': [int((~curva).sum()), int(curva.sum())],
        'entrada': list(x_treino.shape[1:]), 'parametros': int(modelo.count_params()),
        'epocas': args.epocas, 'lote': args.lote, 'taxa_de_aprendizado': args.taxa,
        'escala_do_rotulo': ESCALA, 'semente': args.semente, 'melhor_epoca': melhor['epoca'],
        'tempo_treino_s': round(tempo, 1), 'dispositivo': dispositivo, 'gpu': usa_gpu,
        'tensorflow': tf.__version__,
        'mae_treino': round(mae(direcoes[treino], previsto_treino), 4),
        'mae_validacao': round(mae(y_val, previsto), 4),
        'mae_validacao_reta': round(mae(y_val[~curva], previsto[~curva]), 4),
        'mae_validacao_curva': round(mae(y_val[curva], previsto[curva]), 4),
        'linha_de_base_media': {'valor': round(media, 4), 'mae': round(bases['media'], 4),
                                'mae_reta': round(bases['media_reta'], 4),
                                'mae_curva': round(bases['media_curva'], 4)},
        'linha_de_base_zero': {'mae': round(bases['zero'], 4)},
    }
    with open(os.path.join(pasta, 'bc_treino.json'), 'w', encoding='utf-8') as arq:
        json.dump(resumo, arq, indent=2, ensure_ascii=False)
    tabela = '\n'.join([
        'Behavioral Cloning: CNN que preve a direcao (MAE em unidades de volante)',
        'dados    : %d quadros, %d episodios, piloto %s'
        % (len(linhas), ultimo + 1, ', '.join(pilotos)),
        'treino   : %d quadros%s; validacao: episodio %d, %d quadros (%d de reta, %d de curva)'
        % (len(y_treino), ' (com os espelhados)' if espelhar else '', ultimo, len(y_val),
           int((~curva).sum()), int(curva.sum())),
        'rede     : %d parametros; entrada %s; %d epocas (melhor: %d); lote %d; Adam %g; %s; '
        'TensorFlow %s; %.0f s'
        % (resumo['parametros'], 'x'.join(str(v) for v in resumo['entrada']), args.epocas,
           melhor['epoca'], args.lote, args.taxa, dispositivo, tf.__version__, tempo),
        '',
        '                      MAE treino   MAE validacao     reta    curva',
        'rede (BC)                 %.4f          %.4f   %.4f   %.4f'
        % (resumo['mae_treino'], resumo['mae_validacao'], resumo['mae_validacao_reta'],
           resumo['mae_validacao_curva']),
        'sempre a media (%+.3f)        -          %.4f   %.4f   %.4f'
        % (media, bases['media'], bases['media_reta'], bases['media_curva']),
        'sempre zero                    -          %.4f' % bases['zero'], ''])
    with open(os.path.join(pasta, 'bc_tabela.txt'), 'w', encoding='utf-8') as arq:
        arq.write(tabela)
    print()
    print(tabela)
    print('[bc] saidas em %s' % pasta)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
