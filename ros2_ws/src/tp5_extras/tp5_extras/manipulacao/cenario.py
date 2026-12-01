"""
O cenario do pick-and-place: geometria da cena, das pecas e das poses, num lugar so.

A historia: uma bancada de reposicao de alvos ao lado do estande de tiro do Robo Sniper. O braco
(Panda) fica fixo na bancada. De um lado (y < 0) ficam as pecas novas; do outro (y > 0), tres
suportes de alturas diferentes onde elas devem ser postas; no meio, um anteparo de protecao, que
o braco tem de contornar com a peca na mao.

            x (frente do braco)
            ^
   0,58  [peca_3]   |a|   [suporte_3] 24 cm
   0,46  [peca_2]   |n|   [suporte_2] 16 cm
   0,34  [peca_1]   |t|   [suporte_1]  8 cm
            .       |e|       .
         y = -0,30  y=0   y = +0,30          (braco na origem, y cresce para a esquerda)

Tudo em metros, no quadro panda_link0 (a base do braco; z para cima). Os objetos sao Collision
Objects DECLARADOS na cena de planejamento do MoveIt: o braco nao enxerga nada, ele desvia do
que foi declarado.

Folgas: a bancada fica 5 mm abaixo da base do braco e as pecas pousam 5 mm acima do apoio. O
verificador de colisao trata contato (distancia zero) como colisao: uma peca presa a mao e
encostada no suporte tornaria invalido o estado de partida do movimento seguinte.
"""

QUADRO = 'panda_link0'
FOLGA = 0.005

# (id, centro (x, y, z), tamanho (x, y, z), cor RGBA)
BANCADA = ('bancada', (0.35, 0.0, -0.015), (1.2, 1.4, 0.02), (0.55, 0.55, 0.55, 1.0))
ANTEPARO = ('anteparo', (0.48, 0.0, 0.20), (0.44, 0.06, 0.40), (0.85, 0.25, 0.15, 0.9))

PECA_TAMANHO = (0.04, 0.04, 0.06)
COR_PECA = (0.95, 0.80, 0.10, 1.0)
COR_SUPORTE = (0.15, 0.35, 0.75, 1.0)
SUPORTE_BASE = (0.08, 0.08)
# (x, y) de cada peca no lado de coleta e (x, y, altura) de cada suporte no lado de entrega
PECAS = ((0.34, -0.30), (0.46, -0.30), (0.58, -0.30))
SUPORTES = ((0.34, 0.30, 0.08), (0.46, 0.30, 0.16), (0.58, 0.30, 0.24))

# Da ponta do braco (panda_link8) ate o meio das pontas dos dedos, ao longo do eixo da garra:
# 0,0584 ate a base dos dedos mais ~0,042 ate o meio da almofada.
DISTANCIA_GARRA = 0.10
PONTO_DE_PEGADA = 0.035           # acima da base da peca (um pouco acima do meio)
APROXIMACAO = 0.10                # sobe e desce em linha reta nesta distancia
GARRA_ABERTA = 0.04               # posicao de UM dedo (abertura total de 8 cm)
GARRA_FECHADA = PECA_TAMANHO[1] / 2.0 + 0.001     # dedos a 1 mm de cada lado da peca
ELOS_DA_GARRA = ('panda_hand', 'panda_leftfinger', 'panda_rightfinger')

# poses que NAO devem ser alcancadas: a primeira poe a garra dentro do anteparo; a segunda fica
# alem do alcance do braco (uns 85 cm)
POSE_DENTRO_DO_ANTEPARO = (0.48, 0.0, 0.30)
POSE_FORA_DE_ALCANCE = (1.20, 0.0, 0.40)


def id_peca(i):
    """Devolve o id do Collision Object da peca i (0, 1 ou 2)."""
    return 'peca_%d' % (i + 1)


def id_suporte(i):
    """Devolve o id do Collision Object do suporte i (0, 1 ou 2)."""
    return 'suporte_%d' % (i + 1)


def caixa_da_peca(i, no_suporte=False):
    """Devolve (id, centro, tamanho, cor) da peca i, na coleta ou ja pousada no suporte i."""
    if no_suporte:
        x, y, altura = SUPORTES[i]
        base = altura + FOLGA
    else:
        (x, y), base = PECAS[i], 0.0
    return (id_peca(i), (x, y, base + PECA_TAMANHO[2] / 2.0), PECA_TAMANHO, COR_PECA)


def caixa_do_suporte(i):
    """Devolve (id, centro, tamanho, cor) do suporte i."""
    x, y, altura = SUPORTES[i]
    return (id_suporte(i), (x, y, altura / 2.0), SUPORTE_BASE + (altura,), COR_SUPORTE)


def ponta_na_pegada(i, no_suporte=False):
    """Devolve (x, y, z) do panda_link8 com os dedos em volta da peca i, garra para baixo."""
    _, centro, _, _ = caixa_da_peca(i, no_suporte)
    base = centro[2] - PECA_TAMANHO[2] / 2.0
    return (centro[0], centro[1], base + PONTO_DE_PEGADA + DISTANCIA_GARRA)


def ponta_acima(i, no_suporte=False):
    """Devolve a posicao do panda_link8 APROXIMACAO acima da pegada da peca i."""
    x, y, z = ponta_na_pegada(i, no_suporte)
    return (x, y, z + APROXIMACAO)


def poses_destino():
    """Devolve as 3 poses destino: a ponta do braco acima de cada suporte, pronta para descer."""
    return [('destino_%d' % (i + 1), ponta_acima(i, no_suporte=True)) for i in range(3)]


def pose_de_coleta():
    """Devolve a pose de partida das travessias: acima da peca do meio, do lado da coleta."""
    return ('coleta', ponta_acima(1))
