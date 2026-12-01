"""
Pick-and-place com o MoveIt 2: tres pecas levadas aos suportes, contornando o anteparo.

Para cada peca (11 passos):

   1 abrir      a garra abre (acao GripperCommand do ros2_control)
   2 acima      a ponta do braco vai para 10 cm acima da peca (plano OMPL, com cinematica
                inversa para a pose)
   3 descer     desce em linha reta ate os dedos ficarem em volta da peca
   4 anexar     a peca passa a fazer parte da mao (AttachedCollisionObject); os dedos podem
                tocar nela
   5 fechar     a garra fecha em volta da peca
   6 subir      sobe em linha reta, com a peca
   7 levar      vai para cima do suporte, do OUTRO lado do anteparo: o planejador desvia do
                anteparo levando em conta o braco E a peca presa a mao
   8 descer     desce em linha reta ate a peca ficar 5 mm acima do suporte
   9 abrir      a garra abre
  10 soltar     a peca deixa de fazer parte da mao e volta a cena, pousada no suporte
  11 recuar     sobe em linha reta, com a mao vazia

Nao ha fisica: nada cai, e a garra nao sente a peca. O que faz a peca ir junto com a mao e a
anexacao. Sem ela, o braco levaria a mao vazia e a peca ficaria na bancada; com ela, a peca
entra na verificacao de colisao como parte do robo, e o caminho do passo 7 desvia do anteparo
tambem por causa dela.

Se um passo falha, o roteiro para naquela peca (anexar uma peca que nao foi pega nao faz
sentido), solta o que estiver preso e diz qual passo e qual codigo. No fim, o braco volta ao
estado `ready` e a contagem diz quantas pecas chegaram ao suporte: isso conta respostas do
move_group e dos controladores; quem mostra as pecas nos suportes e o RViz2.

  ros2 run tp5_extras pegar_e_soltar
  ros2 run tp5_extras pegar_e_soltar --ros-args -p pecas:=1 -p saida:=/tmp/manipulador

Precisa do manipulador.launch.py no ar. Saida (com o parametro `saida`): pegar_e_soltar.txt.
"""

import rclpy

from tp5_extras.manipulacao import cenario, mensagens
from tp5_extras.manipulacao.cliente import Braco


def levar_peca(no, i):
    """Faz os 11 passos da peca i; devolve (True, 11) ou (False, numero do passo que falhou)."""
    peca = cenario.id_peca(i)

    def movimento(numero, nome, resultado):
        no.dizer('%s passo %2d %-7s %s' % (peca, numero, nome, resultado.texto()))
        return resultado.ok

    def garra(numero, nome, posicao):
        chegou = no.mover_garra(posicao)
        no.dizer('%s passo %2d %-7s garra -> %.3f m por dedo: %s'
                 % (peca, numero, nome, posicao, 'chegou' if chegou else 'NAO chegou'))
        return chegou

    def cena(numero, nome, diferenca, texto):
        feito = no.aplicar_cena(diferenca)
        no.dizer('%s passo %2d %-7s %s: success = %s' % (peca, numero, nome, texto, feito))
        return feito

    passos = (
        lambda: garra(1, 'abrir', cenario.GARRA_ABERTA),
        lambda: movimento(2, 'acima', no.ir_para_pose(cenario.ponta_acima(i), 'acima')),
        lambda: movimento(3, 'descer', no.linha_reta(cenario.ponta_na_pegada(i), 'descer')),
        lambda: cena(4, 'anexar', mensagens.cena(anexados=[mensagens.anexar(peca)]),
                     'peca presa a mao'),
        lambda: garra(5, 'fechar', cenario.GARRA_FECHADA),
        lambda: movimento(6, 'subir', no.linha_reta(cenario.ponta_acima(i), 'subir')),
        lambda: movimento(7, 'levar', no.ir_para_pose(cenario.ponta_acima(i, True), 'levar')),
        lambda: movimento(8, 'descer', no.linha_reta(cenario.ponta_na_pegada(i, True),
                                                     'descer')),
        lambda: garra(9, 'abrir', cenario.GARRA_ABERTA),
        lambda: cena(10, 'soltar', mensagens.cena(anexados=[mensagens.soltar(peca)]),
                     'peca de volta a cena, no %s' % cenario.id_suporte(i)),
        lambda: movimento(11, 'recuar', no.linha_reta(cenario.ponta_acima(i, True), 'recuar')),
    )
    for numero, passo in enumerate(passos, start=1):
        if not passo():
            return False, numero
        if numero == 7:
            no.fotografar('levar_%s' % peca)
    return True, len(passos)


def main(args=None):
    rclpy.init(args=args)
    no = Braco('pegar_e_soltar')
    no.declare_parameter('pecas', 3)
    codigo = 1
    try:
        if no.esperar_pronto():
            quantas = max(1, min(3, int(no.get_parameter('pecas').value)))
            no.dizer('Pick-and-place: %d peca(s) da coleta (y = %.2f) para os suportes '
                     '(y = %+.2f), com o anteparo no meio' % (
                         quantas, cenario.PECAS[0][1], cenario.SUPORTES[0][1]))
            no.limpar_cena()
            pronto = no.ir_para_juntas(mensagens.PRONTO, 'ready')
            no.dizer('inicio: ready %s' % pronto.texto())
            montou = no.montar_cena(anteparo=True, pecas=True)
            no.marcar_poses(cenario.poses_destino())
            no.dizer('cena: bancada, anteparo, 3 suportes e 3 pecas: success = %s' % montou)
            no.esperar_tela(folga=2.0)
            no.fotografar('cena_inicial')
            entregues = 0
            for i in range(quantas):
                deu_certo, passo = levar_peca(no, i)
                if not deu_certo:
                    no.dizer('%s: parei no passo %d; soltando a peca e voltando ao ready'
                             % (cenario.id_peca(i), passo))
                    if cenario.id_peca(i) in no.ler_cena()[1]:
                        no.aplicar_cena(mensagens.cena(
                            anexados=[mensagens.soltar(cenario.id_peca(i))]))
                    break
                entregues += 1
            fim = no.ir_para_juntas(mensagens.PRONTO, 'ready')
            no.dizer('fim: ready %s' % fim.texto())
            no.fotografar('cena_final')
            no.dizer('pecas entregues nos suportes: %d de %d. Isto conta respostas do '
                     'move_group e dos controladores; as pecas nos suportes aparecem no RViz2.'
                     % (entregues, quantas))
            no.gravar('pegar_e_soltar.txt')
            codigo = 0 if entregues == quantas else 1
    except KeyboardInterrupt:
        pass
    finally:
        no.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return codigo


if __name__ == '__main__':
    raise SystemExit(main())
