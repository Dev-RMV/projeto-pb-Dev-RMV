"""
Tres poses destino com o braco desviando do anteparo, e a cinematica inversa conferida.

O no faz duas coisas, nesta ordem:

1. CINEMATICA INVERSA. Para cada pose (a de coleta, as 3 de destino e duas que NAO devem dar
   certo) chama o servico /compute_ik: da pose da ponta do braco saem os angulos das 7 juntas.
   A solucao e conferida pela cinematica direta (/compute_fk): os angulos devolvidos tem de por
   a ponta de volta na pose pedida, e a diferenca sai em milimetros. A postura encontrada e
   publicada em /display_robot_state, e o RViz2 a mostra como um braco "fantasma" na pose
   destino, antes de o braco de verdade se mexer. As duas poses de controle:
     - dentro do anteparo: a cinematica inversa TEM solucao (sem checar colisao), mas nenhuma
       postura sem colisao existe; com a checagem ligada o servico responde NO_IK_SOLUTION, e o
       planejador recusa o objetivo;
     - fora de alcance: nao ha solucao com nem sem checagem.

2. AS TRES POSES. O braco sai da pose de coleta (lado das pecas), vai a cada destino (acima de
   cada suporte, do outro lado do anteparo) e volta, `rodadas` vezes SEM o anteparo na cena e
   `rodadas` vezes COM ele. Cada trecho e planejado (OMPL) e so depois executado pelo
   controlador do ros2_control. A tabela traz, por trecho, tempo de planejamento, pontos e
   comprimento da trajetoria no espaco das juntas. O OMPL sorteia: duas execucoes iguais dao
   trajetorias diferentes, por isso o que se compara e a FAIXA das rodadas, com e sem anteparo.

  ros2 run tp5_extras poses_destino
  ros2 run tp5_extras poses_destino --ros-args -p rodadas:=5 -p saida:=/tmp/manipulador

Precisa do manipulador.launch.py no ar. Saidas (com o parametro `saida`):
cinematica_inversa.txt, poses_destino.txt e poses_destino.csv.
"""

import csv
import math
import os

import rclpy

from tp5_extras.manipulacao import cenario, mensagens
from tp5_extras.manipulacao.cliente import Braco


def conferir_cinematica(no):
    """Roda a cinematica inversa e a direta para cada pose e devolve as linhas do relato."""
    poses = [cenario.pose_de_coleta()] + cenario.poses_destino() + [
        ('dentro_do_anteparo', cenario.POSE_DENTRO_DO_ANTEPARO),
        ('fora_de_alcance', cenario.POSE_FORA_DE_ALCANCE)]
    no.marcar_poses(poses[:4])
    linhas = ['Cinematica inversa (servico /compute_ik, solver KDL, grupo %s, ponta %s)'
              % (mensagens.GRUPO, mensagens.ELO_DA_PONTA),
              'orientacao pedida: garra para baixo (a do estado `ready`); cena com o anteparo',
              '',
              '%-20s %-22s %-36s %s' % ('pose', 'x, y, z (m)', 'IK checando colisao',
                                        'IK sem checar colisao')]
    for nome, posicao in poses:
        codigo, angulos = no.ik(posicao, evitar_colisao=True)
        codigo_livre, angulos_livre = no.ik(posicao, evitar_colisao=False)
        relato = mensagens.nome_do_codigo(codigo) if codigo is not None else 'sem resposta'
        if angulos:
            ponta = no.fk(angulos)
            erro = 1000.0 * math.dist((ponta.position.x, ponta.position.y, ponta.position.z),
                                      posicao)
            relato += ', erro FK %.2f mm' % erro
            no.mostrar_fantasma(angulos)
            no.fotografar('ik_%s' % nome)
        relato_livre = mensagens.nome_do_codigo(codigo_livre) \
            if codigo_livre is not None else 'sem resposta'
        linhas.append('%-20s %-22s %-36s %s' % (
            nome, '%.2f, %.2f, %.2f' % posicao, relato, relato_livre))
        if angulos:
            linhas.append('%-20s juntas (graus): %s' % ('', ', '.join(
                '%.1f' % math.degrees(a) for a in angulos)))
        elif angulos_livre:
            linhas.append('%-20s sem colisao nao ha postura; ignorando a colisao, juntas '
                          '(graus): %s' % ('', ', '.join(
                              '%.1f' % math.degrees(a) for a in angulos_livre)))
    # o planejador diante da pose dentro do anteparo: o objetivo e recusado
    recusado = no.ir_para_pose(cenario.POSE_DENTRO_DO_ANTEPARO, 'dentro_do_anteparo',
                               executar=False)
    linhas += ['', 'planejar ate a pose dentro do anteparo: %s' % recusado.texto()]
    return linhas


def rodar_travessias(no, rodadas):
    """Vai da coleta a cada destino e volta, sem e com o anteparo; devolve os registros."""
    coleta = cenario.pose_de_coleta()
    registros = []
    for com_anteparo in (False, True):
        situacao = 'com' if com_anteparo else 'sem'
        no.ir_para_juntas(mensagens.PRONTO, 'ready')
        if not no.trocar_anteparo(com_anteparo):
            no.dizer('nao consegui %s o anteparo' % ('por' if com_anteparo else 'tirar'))
            return registros
        no.dizer('===== %s o anteparo na cena: %d rodada(s) =====' % (situacao.upper(), rodadas))
        resultado = no.ir_para_pose(coleta[1], 'ready -> coleta')
        no.dizer('          ready -> coleta: %s' % resultado.texto())
        for rodada in range(1, rodadas + 1):
            for nome, posicao in cenario.poses_destino():
                for trecho, alvo in (('coleta -> %s' % nome, posicao),
                                     ('%s -> coleta' % nome, coleta[1])):
                    resultado = no.ir_para_pose(alvo, trecho)
                    no.dizer('rodada %d  %s: %s' % (rodada, trecho, resultado.texto()))
                    registros.append({
                        'anteparo': situacao, 'rodada': rodada, 'trecho': trecho,
                        'plano': mensagens.nome_do_codigo(resultado.codigo_plano),
                        'execucao': mensagens.nome_do_codigo(resultado.codigo_execucao)
                        if resultado.codigo_execucao is not None else '-',
                        'tempo_plano_s': '%.4f' % resultado.tempo_plano,
                        'pontos': resultado.pontos,
                        'comprimento_rad': '%.3f' % resultado.comprimento,
                        'duracao_s': '%.2f' % resultado.duracao, 'ok': int(resultado.ok)})
                    if trecho.startswith('coleta') and com_anteparo and rodada == 1:
                        no.fotografar('pose_%s' % nome)
    no.ir_para_juntas(mensagens.PRONTO, 'ready')
    return registros


def tabela(registros, rodadas):
    """Resume os registros: por trecho, a faixa do comprimento e do tempo, sem e com anteparo."""
    linhas = ['', 'Resumo de %d rodada(s): faixa (minimo a maximo) por trecho' % rodadas,
              '%-22s | %-34s | %-34s' % ('trecho', 'SEM o anteparo', 'COM o anteparo'),
              '%-22s | %-34s | %-34s' % ('', 'ok  comprimento (rad)  plano (s)',
                                         'ok  comprimento (rad)  plano (s)')]
    trechos = []
    for registro in registros:
        if registro['trecho'] not in trechos:
            trechos.append(registro['trecho'])
    for trecho in trechos:
        celulas = []
        for situacao in ('sem', 'com'):
            grupo = [r for r in registros if r['trecho'] == trecho and r['anteparo'] == situacao]
            bons = [r for r in grupo if r['ok']]
            if not bons:
                celulas.append('%d/%d' % (len(bons), len(grupo)))
                continue
            comprimentos = [float(r['comprimento_rad']) for r in bons]
            tempos = [float(r['tempo_plano_s']) for r in bons]
            celulas.append('%d/%d  %.2f a %.2f       %.3f a %.3f' % (
                len(bons), len(grupo), min(comprimentos), max(comprimentos), min(tempos),
                max(tempos)))
        linhas.append('%-22s | %-34s | %-34s' % (trecho, celulas[0], celulas[1]))
    total = len(registros)
    certos = sum(r['ok'] for r in registros)
    linhas += ['', '%d de %d trechos planejados e executados com SUCCESS' % (certos, total)]
    return linhas


def main(args=None):
    rclpy.init(args=args)
    no = Braco('poses_destino')
    no.declare_parameter('rodadas', 3)
    codigo = 1
    try:
        if no.esperar_pronto():
            rodadas = int(no.get_parameter('rodadas').value)
            no.limpar_cena()
            no.montar_cena(anteparo=True, pecas=False)
            no.ir_para_juntas(mensagens.PRONTO, 'ready')
            no.esperar_tela()
            for linha in conferir_cinematica(no):
                no.dizer(linha)
            no.gravar('cinematica_inversa.txt')
            no.linhas = []
            no.dizer('Tres poses destino, sem e com o anteparo (Collision Object %s)'
                     % cenario.ANTEPARO[0])
            for nome, posicao in [cenario.pose_de_coleta()] + cenario.poses_destino():
                no.dizer('  %-10s ponta do braco em x %.2f, y %.2f, z %.3f m, garra para baixo'
                         % ((nome,) + posicao))
            registros = rodar_travessias(no, rodadas)
            for linha in tabela(registros, rodadas):
                no.dizer(linha)
            no.gravar('poses_destino.txt')
            pasta = str(no.get_parameter('saida').value)
            if pasta and registros:
                with open(os.path.join(pasta, 'poses_destino.csv'), 'w', newline='',
                          encoding='utf-8') as arq:
                    escritor = csv.DictWriter(arq, fieldnames=list(registros[0]))
                    escritor.writeheader()
                    escritor.writerows(registros)
            codigo = 0 if registros and all(r['ok'] for r in registros) else 1
    except KeyboardInterrupt:
        pass
    finally:
        no.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return codigo


if __name__ == '__main__':
    raise SystemExit(main())
