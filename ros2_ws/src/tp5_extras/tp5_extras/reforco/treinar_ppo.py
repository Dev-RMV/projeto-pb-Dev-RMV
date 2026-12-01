"""
Treina um agente PPO (Stable Baselines3) no highway-env, com checkpoints e retomada.

Ambiente: highway-fast-v0 (rodovia de 3 faixas com 20 carros; o agente escolhe entre 5 acoes:
trocar de faixa para a esquerda, manter, trocar para a direita, acelerar e frear; cada episodio
tem 30 decisoes, uma por segundo simulado). A observacao e uma tabela 5 x 5 (o carro e os 4
vizinhos mais proximos: presenca, x, y, vx, vy), por isso a politica e um MLP.

Hiperparametros: os do exemplo de PPO da documentacao do highway-env (rede 256 x 256, gamma 0,8,
768 passos por coleta, lotes de 64, 10 epocas, taxa 5e-4), e nao os padroes do SB3. O gamma
baixo vem do horizonte curto: com 30 decisoes por episodio, importa nao bater nos proximos
segundos.

Dispositivo: `--dispositivo auto` (padrao) poe a rede na GPU se o PyTorch a encontrar e na CPU
caso contrario; `gpu` exige a GPU; `cpu` ignora a GPU. O simulador roda sempre na CPU, em Python,
e e ele que dita os passos por segundo. Por isso o treino usa `--ambientes` copias do simulador
(8 por padrao), cada uma num processo: a coleta continua com 768 passos por atualizacao (96 de
cada copia). `--medir N` treina N passos em cada dispositivo disponivel e imprime os passos/s
de cada um, sem gravar modelo.

  ros2 run tp5_extras treinar_ppo                          # 300 mil passos
  ros2 run tp5_extras treinar_ppo --passos 20000 --saida /tmp/ppo_curto
  ros2 run tp5_extras treinar_ppo --retomar <pasta>/checkpoints/ppo_120000_steps.zip
  ros2 run tp5_extras treinar_ppo --medir 4096

Saidas em <ws>/log/tp5_extras/ppo (ou --saida):
  monitor.csv           uma linha por episodio de treino: r = recompensa, l = passos,
                        t = segundos desde o inicio, crashed = bateu
  checkpoints/          ppo_<passos>_steps.zip a cada --checkpoint passos
  modelo_final.zip      o modelo ao fim do treino
  config_ambiente.json  a configuracao exata do ambiente (a avaliacao tem de repetir)
  treino.json           passos, tempo, passos/s, dispositivo e versoes
  progresso.txt         as linhas de progresso (uma por minuto), tambem impressas na tela
"""

import argparse
import json
import os
import time

from tp5_extras.ambiente import pasta_saida

AMBIENTE = 'highway-fast-v0'
REDE = [256, 256]
TAXA_APRENDIZADO = 5e-4
PASSOS_POR_COLETA = 768
LOTE = 64
EPOCAS = 10
GAMMA = 0.8
PASSOS_PADRAO = 300_000
AMBIENTES_PADRAO = 8


def formatar_tempo(segundos):
    """Formata uma duracao em segundos como 'HhMMmin' ou 'MMmin SSs'."""
    segundos = max(0, int(round(segundos)))
    horas, resto = divmod(segundos, 3600)
    minutos, seg = divmod(resto, 60)
    if horas:
        return '%dh%02dmin' % (horas, minutos)
    return '%dmin %02ds' % (minutos, seg)


def escolher_dispositivo(escolha):
    """Devolve (nome para o SB3, descricao) do dispositivo: GPU se houver, senao CPU."""
    import torch

    tem_gpu = torch.cuda.is_available()
    if escolha == 'cpu':
        return 'cpu', 'CPU (pedida)'
    if tem_gpu:
        return 'cuda', 'GPU (%s)' % torch.cuda.get_device_name(0)
    if escolha == 'gpu':
        raise SystemExit('[ppo] --dispositivo gpu, mas o PyTorch nao encontrou GPU (falta o '
                         'driver NVIDIA ou o torch com CUDA no venv). Use --dispositivo auto.')
    return 'cpu', 'CPU (nenhuma GPU encontrada pelo PyTorch)'


def configuracao_em_json(config):
    """Troca tuplas e tipos do numpy da configuracao do highway-env por tipos do JSON."""
    def converter(valor):
        if isinstance(valor, dict):
            return {chave: converter(v) for chave, v in valor.items()}
        if isinstance(valor, (list, tuple)):
            return [converter(v) for v in valor]
        if hasattr(valor, 'item'):
            return valor.item()
        if isinstance(valor, (str, int, float, bool)) or valor is None:
            return valor
        return str(valor)
    return converter(dict(config))


def _fabrica(ambiente):
    """Devolve a funcao que cria uma copia do ambiente (roda dentro de cada processo)."""
    def criar():
        import gymnasium as gym
        import highway_env  # noqa: F401  (registra os ambientes highway-*)

        return gym.make(ambiente)
    return criar


def criar_vetor(ambiente, copias, semente, monitor=None, continuar=False):
    """
    Cria `copias` simuladores em paralelo, com um unico monitor.csv para todos.

    Com uma copia o simulador roda no proprio processo; com mais, um processo por copia.
    """
    from stable_baselines3.common.vec_env import DummyVecEnv, SubprocVecEnv, VecMonitor

    fabricas = [_fabrica(ambiente) for _ in range(copias)]
    vetor = DummyVecEnv(fabricas) if copias == 1 else SubprocVecEnv(fabricas)
    vetor.seed(semente)
    if monitor:
        if continuar and os.path.isfile(monitor):
            os.replace(monitor, monitor + '.anterior')
        vetor = VecMonitor(vetor, filename=monitor, info_keywords=('crashed',))
    return vetor


def criar_modelo(vetor, dispositivo, semente):
    """Cria o PPO com os hiperparametros do modulo."""
    from stable_baselines3 import PPO

    por_copia = max(1, PASSOS_POR_COLETA // vetor.num_envs)
    return PPO('MlpPolicy', vetor, learning_rate=TAXA_APRENDIZADO, n_steps=por_copia,
               batch_size=LOTE, n_epochs=EPOCAS, gamma=GAMMA,
               policy_kwargs={'net_arch': {'pi': REDE, 'vf': REDE}}, seed=semente,
               device=dispositivo, verbose=0)


def medir(passos, semente, ambiente, copias):
    """Treina `passos` em cada dispositivo disponivel e devolve {descricao: passos/s}."""
    import torch

    medidas = {}
    for escolha in ('cpu', 'gpu'):
        if escolha == 'gpu' and not torch.cuda.is_available():
            continue
        dispositivo, descricao = escolher_dispositivo(escolha)
        vetor = criar_vetor(ambiente, copias, semente)
        modelo = criar_modelo(vetor, dispositivo, semente)
        t0 = time.time()
        modelo.learn(total_timesteps=passos)
        tempo = time.time() - t0
        medidas[descricao] = round(modelo.num_timesteps / tempo, 1)
        print('[ppo] %-40s %d ambiente(s): %6d passos em %5.1f s: %6.1f passos/s'
              % (descricao, copias, modelo.num_timesteps, tempo, medidas[descricao]),
              flush=True)
        vetor.close()
    return medidas


def main(argv=None):
    ap = argparse.ArgumentParser(description='Treino do PPO (Stable Baselines3) no highway-env')
    ap.add_argument('--passos', type=int, default=PASSOS_PADRAO,
                    help='passos TOTAIS de treino (contando os do checkpoint retomado)')
    ap.add_argument('--semente', type=int, default=7)
    ap.add_argument('--saida', default=None, help='pasta (padrao <ws>/log/tp5_extras/ppo)')
    ap.add_argument('--ambiente', default=AMBIENTE)
    ap.add_argument('--dispositivo', choices=('auto', 'gpu', 'cpu'), default='auto',
                    help='auto = GPU se o PyTorch a encontrar, senao CPU')
    ap.add_argument('--ambientes', type=int, default=AMBIENTES_PADRAO,
                    help='copias do simulador em paralelo, uma por processo')
    ap.add_argument('--checkpoint', type=int, default=20_000,
                    help='grava um checkpoint a cada N passos')
    ap.add_argument('--retomar', default=None, help='checkpoint .zip de onde continuar')
    ap.add_argument('--threads', type=int, default=1,
                    help='threads do PyTorch na CPU (a rede e pequena: 1 basta)')
    ap.add_argument('--relatorio', type=float, default=60.0,
                    help='segundos entre duas linhas de progresso')
    ap.add_argument('--medir', type=int, default=0, metavar='N',
                    help='so mede os passos/s de N passos em cada dispositivo e sai')
    args = ap.parse_args(argv)

    import gymnasium as gym
    import stable_baselines3
    from stable_baselines3 import PPO
    from stable_baselines3.common.callbacks import BaseCallback, CheckpointCallback
    import torch

    torch.set_num_threads(args.threads)
    if args.medir:
        medir(args.medir, args.semente, args.ambiente, args.ambientes)
        return 0

    pasta = os.path.abspath(os.path.expanduser(args.saida)) if args.saida else pasta_saida('ppo')
    os.makedirs(os.path.join(pasta, 'checkpoints'), exist_ok=True)
    dispositivo, descricao = escolher_dispositivo(args.dispositivo)
    retomando = bool(args.retomar)
    registro = open(os.path.join(pasta, 'progresso.txt'), 'a', encoding='utf-8')

    def dizer(texto):
        print('[ppo] ' + texto, flush=True)
        registro.write(texto + '\n')
        registro.flush()

    # na retomada o monitor.csv da execucao anterior fica guardado como monitor.csv.anterior
    vetor = criar_vetor(args.ambiente, args.ambientes, args.semente,
                        os.path.join(pasta, 'monitor.csv'), continuar=retomando)
    with open(os.path.join(pasta, 'config_ambiente.json'), 'w', encoding='utf-8') as arq:
        json.dump({'ambiente': args.ambiente, 'copias_no_treino': args.ambientes,
                   'config': configuracao_em_json(vetor.get_attr('config', 0)[0])},
                  arq, indent=1, sort_keys=True)

    if retomando:
        modelo = PPO.load(args.retomar, env=vetor, device=dispositivo)
        feitos_antes = modelo.num_timesteps
        dizer('retomando de %s: %d passos ja feitos' % (args.retomar, feitos_antes))
    else:
        modelo = criar_modelo(vetor, dispositivo, args.semente)
        feitos_antes = 0
    faltam = args.passos - feitos_antes
    if faltam <= 0:
        dizer('nada a fazer: o checkpoint ja tem %d passos (alvo %d)'
              % (feitos_antes, args.passos))
        return 0

    class Progresso(BaseCallback):
        """Imprime passos, passos/s, tempo restante e as medias dos ultimos episodios."""

        def _on_training_start(self):
            self.inicio = time.time()
            self.passo_inicial = self.model.num_timesteps
            self.ultimo = self.inicio
            self.recompensas = []
            self.batidas = []

        def _on_step(self):
            for info in self.locals.get('infos', []):
                episodio = info.get('episode')
                if episodio:
                    self.recompensas.append(episodio['r'])
                    self.batidas.append(1 if info.get('crashed') else 0)
            agora = time.time()
            if agora - self.ultimo >= args.relatorio:
                self.ultimo = agora
                self.imprimir(agora)
            return True

        def imprimir(self, agora):
            feitos = self.model.num_timesteps - self.passo_inicial
            decorrido = agora - self.inicio
            taxa = feitos / decorrido if decorrido > 0 else 0.0
            resta = (faltam - min(feitos, faltam)) / taxa if taxa > 0 else 0.0
            ultimas_r, ultimas_b = self.recompensas[-50:], self.batidas[-50:]
            media = sum(ultimas_r) / len(ultimas_r) if ultimas_r else float('nan')
            bateu = 100.0 * sum(ultimas_b) / len(ultimas_b) if ultimas_b else float('nan')
            dizer('passos %7d/%d  %6.1f passos/s  decorrido %s  falta ~%s  ultimos %d ep: '
                  'recompensa %.2f, bateu %.0f%%'
                  % (self.model.num_timesteps, args.passos, taxa, formatar_tempo(decorrido),
                     formatar_tempo(resta), len(ultimas_r), media, bateu))

    dizer('treino PPO: %s em %d processo(s), alvo %d passos (faltam %d), semente %d'
          % (args.ambiente, args.ambientes, args.passos, faltam, args.semente))
    dizer('hiperparametros: taxa %g, %d passos por coleta, lote %d, %d epocas, gamma %g, rede %s'
          % (TAXA_APRENDIZADO, PASSOS_POR_COLETA, LOTE, EPOCAS, GAMMA, REDE))
    dizer('dispositivo: %s; PyTorch %s, Stable Baselines3 %s, %d thread(s) de CPU'
          % (descricao, torch.__version__, stable_baselines3.__version__, args.threads))
    dizer('a primeira linha de progresso sai em %.0f s; Ctrl+C interrompe e grava o modelo'
          % args.relatorio)
    progresso = Progresso()
    # o save_freq do SB3 conta chamadas do callback, e cada chamada vale um passo de CADA copia
    salvar = CheckpointCallback(save_freq=max(1, args.checkpoint // args.ambientes),
                                save_path=os.path.join(pasta, 'checkpoints'), name_prefix='ppo')
    t0 = time.time()
    try:
        modelo.learn(total_timesteps=faltam, callback=[salvar, progresso],
                     reset_num_timesteps=not retomando)
    except KeyboardInterrupt:
        nome = os.path.join(pasta, 'ppo_interrompido_%d_steps' % modelo.num_timesteps)
        modelo.save(nome)
        dizer('interrompido em %d passos; modelo em %s.zip' % (modelo.num_timesteps, nome))
        return 130
    progresso.imprimir(time.time())
    modelo.save(os.path.join(pasta, 'modelo_final'))
    tempo = time.time() - t0
    feitos = modelo.num_timesteps - feitos_antes
    resumo = {
        'ambiente': args.ambiente, 'passos': int(modelo.num_timesteps),
        'passos_desta_execucao': int(feitos), 'tempo_s': round(tempo, 1),
        'passos_por_segundo': round(feitos / tempo, 1) if tempo > 0 else 0.0,
        'dispositivo': descricao, 'gpu': dispositivo == 'cuda', 'semente': args.semente,
        'torch': torch.__version__, 'stable_baselines3': stable_baselines3.__version__,
        'gymnasium': gym.__version__, 'threads_cpu': args.threads,
        'ambientes_em_paralelo': args.ambientes,
        'hiperparametros': {'taxa_de_aprendizado': TAXA_APRENDIZADO,
                            'passos_por_coleta': PASSOS_POR_COLETA, 'lote': LOTE,
                            'epocas': EPOCAS, 'gamma': GAMMA, 'rede': REDE},
        'episodios_de_treino': len(progresso.recompensas),
    }
    with open(os.path.join(pasta, 'treino.json'), 'w', encoding='utf-8') as arq:
        json.dump(resumo, arq, indent=2, ensure_ascii=False)
    dizer('fim: %d passos em %s (%.1f passos/s) em %s; modelo em %s'
          % (modelo.num_timesteps, formatar_tempo(tempo), resumo['passos_por_segundo'],
             descricao, os.path.join(pasta, 'modelo_final.zip')))
    registro.close()
    vetor.close()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
