"""
Deteccao de faixas na camera sintetica do MetaDrive: HSV, Canny, Hough e vista de cima.

Etapas, por frame (BGR):
  (a) conversao para HSV e mascara de cor: branco (linhas tracejadas e bordas) e amarelo (linha
      central), so dentro da regiao de interesse (trapezio da pista, abaixo do horizonte);
  (b) Canny sobre o frame em tons de cinza limitado a mascara: restam as bordas das linhas;
  (c) transformada de Hough probabilistica (cv2.HoughLinesP): segmentos de reta, agrupados em
      linhas de faixa (um ajuste x = a*y + b por grupo). As duas linhas mais proximas do centro
      da imagem, uma de cada lado, delimitam a faixa do veiculo;
  (d) vista de cima: os segmentos de Hough sao levados ao plano do chao por uma transformacao de
      perspectiva (homografia calibrada com quatro pontos do chao) e cada linha troca a reta por
      X = c2*Y^2 + c1*Y + c0, em metros. No chao, um arco de curva e uma parabola ate a segunda
      ordem; na imagem, o mesmo arco aparece como um termo em 1/(v - horizonte), que nao e uma
      reta nem um polinomio em v. As duas linhas da faixa do veiculo tambem sao escolhidas no
      chao: a mais proxima de cada lado do carro.
O resultado e sobreposto ao frame: segmentos de Hough (vermelho), linhas ajustadas (ciano), as duas
linhas da faixa do veiculo (verde) e a area entre elas preenchida.

Conferencia: a geometria da pista no simulador da a posicao real das bordas da faixa do veiculo;
projetadas na imagem (8, 12 e 18 m a frente), elas medem o erro das duas linhas detectadas, em px.
O erro sai para os dois modelos nos mesmos frames: a curva da etapa (d) e a reta da etapa (c).

  ros2 run tp4_extras detectar_faixas                    # 600 passos -> <ws>/log/tp4_extras/faixas
  ros2 run tp4_extras detectar_faixas --ajuste reta      # sem a etapa (d): so a reta na imagem
  ros2 run tp4_extras detectar_faixas --video            # grava tambem faixas.mp4
  ros2 run tp4_extras detectar_faixas --mostrar          # janela com o resultado ao vivo (q sai)
  ros2 run tp4_extras detectar_faixas --mostrar --janela # e a do simulador, com o carro na via
  ros2 run tp4_extras detectar_faixas --mapa SXS --trafego 0.2 --semente 7

Saidas: faixas_etapas.jpg (original | mascara HSV | Canny | Hough sobreposto | vista de cima),
faixas_NN.jpg (amostras do resultado), faixas_reta_x_curva.jpg (as mesmas duas linhas com a reta e
com a curva, no frame de curva em que mais diferem; cruzes amarelas = bordas reais) e
faixas_resumo.json (taxas de deteccao, erro em px por modelo e por tipo de bloco, tempo por frame).
"""

import argparse
import json
import os
import time

import cv2
import numpy as np

from tp4_extras.ambiente import pasta_saida
from tp4_extras.desenho import rotulo, tira

# Limiares HSV no espaco do OpenCV (H 0-179, S 0-255, V 0-255), medidos nos frames do MetaDrive:
# linha branca V ~ 200 e S < 15; asfalto V 145-170; linha amarela H ~ 28, S ~ 255, V ~ 200; a grama
# tem o mesmo matiz do amarelo, mas V < 150.
PARAMETROS = {
    'branco': ((0, 0, 185), (179, 60, 255)),
    'amarelo': ((18, 150, 150), (36, 255, 255)),
    # trapezio da pista em fracoes de (largura, altura), no sentido horario a partir de baixo
    'roi': ((0.0, 1.0), (0.0, 0.64), (0.38, 0.47), (0.62, 0.47), (1.0, 0.64), (1.0, 1.0)),
    'canny': (50, 150),
    # Hough probabilistica; limiar, comprimento e lacuna em px para 640 de largura (escalados)
    'hough': {'rho': 1.0, 'theta_graus': 1.0, 'limiar': 15, 'comprimento_min': 12,
              'lacuna_max': 20},
    'inclinacao_min': 0.2,      # |dy/dx| minimo: descarta segmentos quase horizontais
    'zona_proxima': 0.58,       # so entram nas linhas os segmentos que descem abaixo desta altura
    'linha_ref': 0.80,          # altura (fracao) em que os segmentos sao comparados
    'tolerancia': 0.05,         # distancia maxima (fracao da largura) dentro de um grupo
    'comprimento_grupo': 30,    # soma minima dos comprimentos de um grupo (px em 640)
    # etapa (d), no chao: metros no referencial do carro (X para a direita, Y para a frente)
    'topo': {
        'y_min': 6.0, 'y_max': 40.0,    # trecho do chao usado no ajuste e mostrado na figura
        'x_max': 30.0,                  # |X| maximo de um ponto usado no ajuste
        'amostra_px': 5.0,              # um ponto a cada N px ao longo de cada segmento
        'alcance_grau2': 6.0,           # extensao minima em Y dos pontos para ajustar o grau 2
        'curvatura_max': 0.025,         # |c2| maximo (raio de 20 m); acima disso fica a reta
        'ganho_min': 0.03,              # o grau 2 so entra se baixar o residuo em pelo menos isto
        'tolerancia': (0.5, 0.02),      # distancia lateral maxima ate a curva: base + fracao de Y
        'passo': 6.0,                   # quanto a curva avanca, em Y, a cada rodada
        'rodadas': 6,
        # escolha das duas linhas da faixa do veiculo, no chao
        'y_ref': 8.0,                   # distancia a frente em que as linhas sao comparadas
        'apoio_max': 16.0,              # a curva tem de ter segmentos antes desta distancia
        'mesma_linha': 0.6,             # curvas a menos disto uma da outra sao a mesma linha
    },
}


def regiao_de_interesse(forma, par=PARAMETROS):
    """Devolve a mascara (uint8) do trapezio da pista para uma imagem de formato `forma`."""
    alt, larg = forma[:2]
    pontos = np.array([[int(x * (larg - 1)), int(y * (alt - 1))] for x, y in par['roi']], np.int32)
    roi = np.zeros((alt, larg), np.uint8)
    cv2.fillPoly(roi, [pontos], 255)
    return roi


def mascara_de_cor(frame, par=PARAMETROS):
    """Etapa (a): HSV + mascara. Devolve (mascara, branco, amarelo), ja restritas a regiao."""
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    roi = regiao_de_interesse(frame.shape, par)
    branco = cv2.bitwise_and(cv2.inRange(hsv, np.array(par['branco'][0], np.uint8),
                                         np.array(par['branco'][1], np.uint8)), roi)
    amarelo = cv2.bitwise_and(cv2.inRange(hsv, np.array(par['amarelo'][0], np.uint8),
                                          np.array(par['amarelo'][1], np.uint8)), roi)
    # a linha amarela tem 1-2 px de largura: engrossa antes de procurar bordas
    amarelo = cv2.dilate(amarelo, np.ones((3, 3), np.uint8))
    return cv2.bitwise_or(branco, amarelo), branco, amarelo


def bordas_canny(frame, mascara, par=PARAMETROS):
    """Etapa (b): Canny no frame em cinza, mantendo so o que a mascara de cor selecionou."""
    cinza = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    cinza = cv2.bitwise_and(cinza, mascara)
    cinza = cv2.GaussianBlur(cinza, (3, 3), 0)
    return cv2.Canny(cinza, par['canny'][0], par['canny'][1])


def segmentos_hough(bordas, par=PARAMETROS):
    """Etapa (c): cv2.HoughLinesP. Devolve um array (n, 4) de segmentos x1, y1, x2, y2."""
    escala = bordas.shape[1] / 640.0
    h = par['hough']
    linhas = cv2.HoughLinesP(bordas, h['rho'], np.radians(h['theta_graus']),
                             max(5, int(round(h['limiar'] * escala))),
                             minLineLength=max(4, int(round(h['comprimento_min'] * escala))),
                             maxLineGap=max(4, int(round(h['lacuna_max'] * escala))))
    if linhas is None:
        return np.zeros((0, 4), np.int32)
    return linhas.reshape(-1, 4).astype(np.int32)


def agrupar_em_linhas(segmentos, forma, par=PARAMETROS):
    """
    Agrupa os segmentos em linhas de faixa e ajusta uma reta x = a*y + b por grupo.

    Dois segmentos sao da mesma linha quando cruzam a altura de referencia (linha_ref) a menos de
    `tolerancia` um do outro. Devolve uma lista de dicts {a, b, x_base, y_topo, comprimento, n,
    indices}, ordenada da esquerda para a direita (x_base = x na ultima linha da imagem; indices =
    posicoes dos segmentos do grupo em `segmentos`).
    """
    alt, larg = forma[:2]
    escala = larg / 640.0
    y_ref = par['linha_ref'] * alt
    itens = []
    for indice, (x1, y1, x2, y2) in enumerate(segmentos.astype(float)):
        dx, dy = x2 - x1, y2 - y1
        if abs(dy) < 1.0 or abs(dy) < par['inclinacao_min'] * abs(dx):
            continue
        if max(y1, y2) < par['zona_proxima'] * alt:
            continue                     # longe demais: nas curvas ja nao segue a reta de perto
        a = dx / dy
        x_ref = x1 + a * (y_ref - y1)
        if abs(x_ref - larg / 2.0) > 2.5 * larg:
            continue
        itens.append((x_ref, (x1, y1, x2, y2), float(np.hypot(dx, dy)), indice))
    itens.sort(key=lambda item: item[0])
    grupos = []
    for item in itens:
        if grupos and item[0] - grupos[-1][-1][0] <= par['tolerancia'] * larg:
            grupos[-1].append(item)
        else:
            grupos.append([item])
    linhas = []
    for grupo in grupos:
        comprimento = sum(item[2] for item in grupo)
        if comprimento < par['comprimento_grupo'] * escala:
            continue
        xs, ys, pesos = [], [], []
        for _, (x1, y1, x2, y2), tamanho, _ in grupo:
            xs += [x1, x2]
            ys += [y1, y2]
            pesos += [tamanho, tamanho]
        if max(ys) - min(ys) < 3.0:
            continue
        a, b = np.polyfit(ys, xs, 1, w=pesos)
        linhas.append({'a': float(a), 'b': float(b), 'x_base': float(a * (alt - 1) + b),
                       'y_topo': float(min(ys)), 'comprimento': float(comprimento),
                       'n': len(grupo), 'indices': [item[3] for item in grupo]})
    linhas.sort(key=lambda linha: linha['x_base'])
    return linhas


def faixa_do_veiculo(linhas, forma):
    """Escolhe as linhas esquerda e direita da faixa do veiculo (as mais proximas do centro)."""
    alt, larg = forma[:2]
    centro = larg / 2.0
    esquerdas = [linha for linha in linhas if linha['x_base'] < centro]
    direitas = [linha for linha in linhas if linha['x_base'] >= centro]
    esq = max(esquerdas, key=lambda linha: linha['x_base']) if esquerdas else None
    dire = min(direitas, key=lambda linha: linha['x_base']) if direitas else None
    if esq and dire:
        # as duas tem de continuar na ordem esquerda/direita ate o topo da regiao
        y = max(esq['y_topo'], dire['y_topo'])
        if esq['a'] * y + esq['b'] >= dire['a'] * y + dire['b']:
            if abs(esq['x_base'] - centro) < abs(dire['x_base'] - centro):
                dire = None
            else:
                esq = None
    return esq, dire


def preparar_vista_de_cima(homografia, forma, par=PARAMETROS):
    """
    Monta as matrizes da etapa (d) a partir da homografia chao -> imagem (3x3).

    Devolve um dict com 'chao_imagem', 'imagem_chao' (a inversa), 'chao_figura' (metros -> px da
    figura da vista de cima, mesma escala nos dois eixos, o carro embaixo) e 'imagem_figura' (a
    matriz do cv2.warpPerspective que reprojeta a camera no chao), alem do tamanho da figura.
    """
    alt, larg = forma[:2]
    t = par['topo']
    escala = alt / (t['y_max'] - t['y_min'])            # px por metro
    chao_figura = np.array([[escala, 0.0, larg / 2.0],
                            [0.0, -escala, t['y_max'] * escala],
                            [0.0, 0.0, 1.0]])
    chao_imagem = np.asarray(homografia, np.float64)
    imagem_chao = np.linalg.inv(chao_imagem)
    return {'chao_imagem': chao_imagem, 'imagem_chao': imagem_chao, 'chao_figura': chao_figura,
            'imagem_figura': chao_figura @ imagem_chao, 'tamanho': (int(larg), int(alt))}


def _transformar(pontos, matriz):
    pontos = np.asarray(pontos, np.float64).reshape(-1, 1, 2)
    return cv2.perspectiveTransform(pontos, matriz).reshape(-1, 2)


def para_o_chao(pontos, vista):
    """Leva pontos (n, 2) da imagem, em px, ao chao: X (direita) e Y (frente), em metros."""
    return _transformar(pontos, vista['imagem_chao'])


def para_a_imagem(pontos, vista):
    """Leva pontos (n, 2) do chao, em metros, a imagem (px)."""
    return _transformar(pontos, vista['chao_imagem'])


def segmentos_no_chao(segmentos, vista, par=PARAMETROS):
    """
    Leva os segmentos de Hough ao chao, amostrados a cada `amostra_px` e recortados no trecho util.

    Um segmento longo de uma reta vai de perto do carro ate o horizonte, onde um pixel vale dezenas
    de metros; so ficam os pontos com Y entre 1 m e `y_max` e |X| ate `x_max`. Devolve um dict com
    'pontos' (n, 2), 'dono' (indice do segmento de cada ponto), 'usavel' (segmentos com pelo menos
    dois pontos no trecho) e 'perto' e 'longe' (as duas pontas de cada segmento, ja recortadas).
    """
    t = par['topo']
    seg = np.asarray(segmentos, np.float64).reshape(-1, 4)
    usavel = np.zeros(len(seg), bool)
    perto, longe = np.full((len(seg), 2), np.nan), np.full((len(seg), 2), np.nan)
    if not len(seg):
        return {'pontos': np.zeros((0, 2)), 'dono': np.zeros(0, int), 'usavel': usavel,
                'perto': perto, 'longe': longe}
    tamanho = np.hypot(seg[:, 2] - seg[:, 0], seg[:, 3] - seg[:, 1])
    amostras, dono = [], []
    for i in range(len(seg)):
        n = max(2, int(tamanho[i] / t['amostra_px']) + 1)
        fracao = np.linspace(0.0, 1.0, n)[:, None]
        amostras.append(seg[i, :2] + fracao * (seg[i, 2:] - seg[i, :2]))
        dono += [i] * n
    pontos = para_o_chao(np.vstack(amostras), vista)
    dono = np.asarray(dono)
    no_trecho = ((pontos[:, 1] >= 1.0) & (pontos[:, 1] <= t['y_max'])
                 & (np.abs(pontos[:, 0]) <= t['x_max']))
    pontos, dono = pontos[no_trecho], dono[no_trecho]
    inicio = np.flatnonzero(np.r_[True, dono[1:] != dono[:-1]])     # dono ja vem em ordem
    for a, b in zip(inicio, np.r_[inicio[1:], len(dono)]):
        if b - a < 2:
            continue
        i, do_segmento = dono[a], pontos[a:b]
        usavel[i] = True
        perto[i] = do_segmento[np.argmin(do_segmento[:, 1])]
        longe[i] = do_segmento[np.argmax(do_segmento[:, 1])]
    return {'pontos': pontos, 'dono': dono, 'usavel': usavel, 'perto': perto, 'longe': longe}


def _ajuste_no_chao(pontos, pesos, par):
    """Ajusta X = c2*Y^2 + c1*Y + c0 aos pontos do chao; devolve (coef, y0, y1) ou None."""
    t = par['topo']
    xs, ys = pontos[:, 0], pontos[:, 1]
    if len(ys) < 3:
        return None
    alcance = float(ys.max() - ys.min())
    if alcance < 0.5:
        return None

    def residuo(c):
        return float(np.sqrt(np.sum(((np.polyval(c, ys) - xs) * pesos) ** 2) / np.sum(pesos ** 2)))

    coef = np.concatenate(([0.0], np.polyfit(ys, xs, 1, w=pesos)))
    if alcance >= t['alcance_grau2'] and len(ys) >= 6:
        curva = np.polyfit(ys, xs, 2, w=pesos)
        # o grau 2 so fica se a curvatura for de pista e se ele explicar os pontos melhor que a
        # reta; numa reta, a curvatura ajustada seria so ruido
        if (abs(curva[0]) <= t['curvatura_max']
                and residuo(coef) - residuo(curva) >= t['ganho_min']):
            coef = curva
    return coef, float(ys.min()), float(ys.max())


def ajustar_curvas(linhas, segmentos, vista, par=PARAMETROS):
    """
    Etapa (d): na vista de cima, troca a reta de cada linha por X = c2*Y^2 + c1*Y + c0 (metros).

    Os segmentos de Hough sao levados ao chao pela homografia (segmentos_no_chao). Cada linha
    comeca com os segmentos do seu grupo e, a cada rodada, ganha os segmentos que continuam a
    curva ajustada ate ali: as duas pontas a menos de `tolerancia` dela, comecando no maximo
    `passo` metros alem do alcance atual. E assim que entram os trechos distantes que, nas curvas,
    a reta da imagem deixava de fora. Cada ponto pesa 1/Y: um pixel de erro na imagem vale mais
    metros quanto mais longe.

    Acrescenta a cada linha a chave 'curva': None quando nao ha pontos no chao para ajustar, ou um
    dict {coef [c2, c1, c0], grau, y0, y1, n, u, v, v_topo}, em que (u, v) e a curva amostrada na
    imagem, com v crescente, e v_topo a altura da imagem em que acaba o apoio dos segmentos.
    """
    t = par['topo']
    for linha in linhas:
        linha['curva'] = None
    if not linhas or not len(segmentos):
        return
    chao = segmentos_no_chao(segmentos, vista, par)
    pontos, dono, usavel = chao['pontos'], chao['dono'], chao['usavel']
    perto, longe = chao['perto'], chao['longe']
    if not usavel.any():
        return
    pesos = 1.0 / np.maximum(pontos[:, 1], 1.0)
    base, por_metro = t['tolerancia']
    for linha in linhas:
        membro = np.zeros(len(usavel), bool)
        membro[linha['indices']] = True
        membro &= usavel
        if not membro.any():
            continue
        modelo = _ajuste_no_chao(pontos[membro[dono]], pesos[membro[dono]], par)
        for _ in range(t['rodadas']):
            if modelo is None:
                break
            coef, y0, y1 = modelo
            novos = (usavel & ~membro
                     & (perto[:, 1] <= y1 + t['passo']) & (longe[:, 1] >= y0 - t['passo'])
                     & (np.abs(perto[:, 0] - np.polyval(coef, perto[:, 1]))
                        <= base + por_metro * perto[:, 1])
                     & (np.abs(longe[:, 0] - np.polyval(coef, longe[:, 1]))
                        <= base + por_metro * longe[:, 1]))
            if not novos.any():
                break
            membro |= novos
            modelo = _ajuste_no_chao(pontos[membro[dono]], pesos[membro[dono]], par)
        if modelo is None:
            continue
        coef, y0, y1 = modelo
        ys = np.linspace(5.0, t['y_max'], 80)
        uv = para_a_imagem(np.column_stack([np.polyval(coef, ys), ys]), vista)
        ordem = np.argsort(uv[:, 1])
        v_topo = para_a_imagem([[np.polyval(coef, y1), y1]], vista)[0, 1]
        linha['curva'] = {'coef': [float(c) for c in coef], 'grau': 2 if coef[0] != 0.0 else 1,
                          'y0': y0, 'y1': y1, 'n': int(membro.sum()),
                          'u': uv[ordem, 0], 'v': uv[ordem, 1], 'v_topo': float(v_topo)}


def faixa_do_veiculo_no_chao(linhas, par=PARAMETROS):
    """
    Escolhe as duas linhas da faixa do veiculo na vista de cima.

    De cada lado do carro (X < 0 a esquerda, X >= 0 a direita) fica a linha mais proxima dele a
    `y_ref` metros a frente, entre as que tem curva com segmentos perto do carro. Varios grupos da
    imagem podem ter chegado a mesma curva; entre os que coincidem fica o de mais segmentos.
    Na imagem, a escolha usava a reta levada ate a ultima linha do frame, que numa curva aponta
    para a linha errada.
    """
    t = par['topo']
    lados = {'esquerda': [], 'direita': []}
    for linha in linhas:
        curva = linha.get('curva')
        if curva is None or curva['y0'] > t['apoio_max']:
            continue
        x = float(np.polyval(curva['coef'], t['y_ref']))
        lados['esquerda' if x < 0.0 else 'direita'].append((abs(x), linha))
    escolha = []
    for lado in ('esquerda', 'direita'):
        if not lados[lado]:
            escolha.append(None)
            continue
        perto = min(distancia for distancia, _ in lados[lado])
        iguais = [linha for distancia, linha in lados[lado]
                  if distancia - perto <= t['mesma_linha']]
        escolha.append(max(iguais, key=lambda linha: linha['curva']['n']))
    return escolha[0], escolha[1]


def coluna_na_altura(linha, v, reta=False):
    """Coluna (px) em que a linha cruza a altura v da imagem: pela curva, se houver, ou a reta."""
    curva = None if reta else linha.get('curva')
    if curva is None:
        return linha['a'] * v + linha['b']
    return float(np.interp(v, curva['v'], curva['u']))


def detectar_faixas(frame, par=PARAMETROS, vista=None):
    """
    Roda as etapas num frame BGR e devolve um dict com as imagens e as linhas.

    Com `vista` (o dict de preparar_vista_de_cima) roda tambem a etapa (d): cada linha ganha a
    curva ajustada no chao e as duas linhas da faixa do veiculo sao escolhidas la. Sem ela, o
    resultado e so a reta da etapa (c), com a escolha feita na imagem.
    """
    mascara, branco, amarelo = mascara_de_cor(frame, par)
    bordas = bordas_canny(frame, mascara, par)
    segmentos = segmentos_hough(bordas, par)
    linhas = agrupar_em_linhas(segmentos, frame.shape, par)
    esq, dire = faixa_do_veiculo(linhas, frame.shape)
    if vista is not None:
        ajustar_curvas(linhas, segmentos, vista, par)
        esq, dire = faixa_do_veiculo_no_chao(linhas, par)
    return {'mascara': mascara, 'branco': branco, 'amarelo': amarelo, 'bordas': bordas,
            'segmentos': segmentos, 'linhas': linhas, 'esquerda': esq, 'direita': dire}


def _ponto(linha, y):
    return int(round(linha['a'] * y + linha['b'])), int(round(y))


def _topo(linha, reta=False):
    """Altura da imagem (px) em que acaba o apoio da linha."""
    curva = None if reta else linha.get('curva')
    return linha['y_topo'] if curva is None else min(linha['y_topo'], curva['v_topo'])


def _tracado(linha, forma, topo, reta=False):
    """Pontos (n, 2) int32 da linha na imagem, de baixo ate a altura `topo`, ou None."""
    alt, larg = forma[:2]
    curva = None if reta else linha.get('curva')
    if curva is None:
        return np.array([_ponto(linha, alt - 1), _ponto(linha, topo)], np.int32)
    dentro = (curva['v'] >= topo) & (curva['v'] <= alt + 40)
    if dentro.sum() < 2:
        return None
    pontos = np.column_stack([curva['u'][dentro], curva['v'][dentro]])[::-1]
    return np.clip(np.round(pontos), -4 * larg, 4 * larg).astype(np.int32)


def sobrepor(frame, resultado, texto=True, reta=False, gabarito=None):
    """
    Desenha sobre o frame os segmentos de Hough, as linhas ajustadas e a faixa do veiculo.

    reta=True desenha a reta da etapa (c) mesmo quando ha curva; `gabarito` (bordas_da_faixa)
    marca com cruzes amarelas as bordas reais da faixa a 8, 12 e 18 m.
    """
    alt, larg = frame.shape[:2]
    saida = frame.copy()
    esq, dire = resultado['esquerda'], resultado['direita']
    if esq and dire:
        topo = max(_topo(esq, reta), _topo(dire, reta))
        lado_e = _tracado(esq, frame.shape, topo, reta)
        lado_d = _tracado(dire, frame.shape, topo, reta)
        if lado_e is not None and lado_d is not None:
            camada = saida.copy()
            cv2.fillPoly(camada, [np.vstack([lado_e, lado_d[::-1]])], (0, 200, 0))
            saida = cv2.addWeighted(camada, 0.3, saida, 0.7, 0)
    espessura = max(1, int(round(larg / 320.0)))
    for x1, y1, x2, y2 in resultado['segmentos']:
        cv2.line(saida, (int(x1), int(y1)), (int(x2), int(y2)), (0, 0, 255), 1, cv2.LINE_AA)
    for linha in resultado['linhas']:
        propria = linha is esq or linha is dire
        cor = (0, 255, 0) if propria else (255, 255, 0)
        pontos = _tracado(linha, frame.shape, _topo(linha, reta), reta)
        if pontos is None:
            continue
        if len(pontos) == 2:             # reta: recorta antes, porque pode sair muito da imagem
            ok, p1, p2 = cv2.clipLine((0, 0, larg, alt), tuple(int(c) for c in pontos[0]),
                                      tuple(int(c) for c in pontos[1]))
            if not ok:
                continue
            pontos = np.array([p1, p2], np.int32)
        cv2.polylines(saida, [pontos], False, cor, espessura + (1 if propria else 0),
                      cv2.LINE_AA)
    for par_de_bordas in gabarito or ():
        for u, v in par_de_bordas:
            cv2.drawMarker(saida, (int(round(u)), int(round(v))), (0, 255, 255),
                           cv2.MARKER_CROSS, 4 * espessura + 5, espessura, cv2.LINE_AA)
    if texto:
        estado = 'esq+dir' if esq and dire else 'esq' if esq else 'dir' if dire else 'nenhuma'
        rotulo(saida, 'linhas: %d | faixa do veiculo: %s' % (len(resultado['linhas']), estado),
               escala=larg / 1200.0)
    return saida


def painel_vista_de_cima(frame, resultado, vista, par=PARAMETROS):
    """
    Figura da etapa (d): a camera reprojetada no chao (cv2.warpPerspective), o carro embaixo.

    Em vermelho, os segmentos de Hough levados ao chao; em ciano, as curvas das outras linhas; em
    verde, as curvas das duas linhas da faixa do veiculo; em magenta, a reta da etapa (c) dessas
    duas linhas, que no chao continua reta.
    """
    t = par['topo']
    larg, alt = vista['tamanho']
    figura = cv2.warpPerspective(frame, vista['imagem_figura'], (larg, alt),
                                 flags=cv2.INTER_LINEAR)

    def na_figura(pontos_do_chao):
        return np.round(_transformar(pontos_do_chao, vista['chao_figura'])).astype(np.int32)

    chao = segmentos_no_chao(resultado['segmentos'], vista, par)
    if chao['usavel'].any():
        for p, q in zip(na_figura(chao['perto'][chao['usavel']]),
                        na_figura(chao['longe'][chao['usavel']])):
            cv2.line(figura, tuple(int(c) for c in p), tuple(int(c) for c in q), (0, 0, 255), 1,
                     cv2.LINE_AA)
    esq, dire = resultado['esquerda'], resultado['direita']
    for linha in resultado['linhas']:
        propria = linha is esq or linha is dire
        if propria:
            # a reta da imagem, por dois pontos dela levados ao chao
            ys_img = np.array([alt - 1.0, 0.72 * alt])
            chao = para_o_chao(np.column_stack([linha['a'] * ys_img + linha['b'], ys_img]), vista)
            if chao[1, 1] - chao[0, 1] > 0.5:
                m = (chao[1, 0] - chao[0, 0]) / (chao[1, 1] - chao[0, 1])
                ys = np.array([t['y_min'], t['y_max']])
                cv2.polylines(figura, [na_figura(np.column_stack(
                    [chao[0, 0] + m * (ys - chao[0, 1]), ys]))], False, (255, 0, 255), 1,
                    cv2.LINE_AA)
        curva = linha.get('curva')
        if curva is not None:
            ys = np.linspace(t['y_min'], max(t['y_min'] + 1.0, min(curva['y1'], t['y_max'])), 40)
            tracado = na_figura(np.column_stack([np.polyval(curva['coef'], ys), ys]))
            cv2.polylines(figura, [tracado], False, (0, 255, 0) if propria else (255, 255, 0),
                          2 if propria else 1, cv2.LINE_AA)
    return figura


def paineis_das_etapas(frame, resultado, largura=480, vista=None):
    """Monta a tira original | mascara HSV | Canny | Hough sobreposto | vista de cima."""
    mascara = np.zeros_like(frame)
    mascara[resultado['branco'] > 0] = (255, 255, 255)
    mascara[resultado['amarelo'] > 0] = (0, 215, 255)
    roi = regiao_de_interesse(frame.shape)
    contorno, _ = cv2.findContours(roi, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    cv2.drawContours(mascara, contorno, -1, (90, 90, 90), 1)
    paineis = [('camera sintetica', frame), ('(a) HSV + mascara de cor', mascara),
               ('(b) Canny', resultado['bordas']),
               ('(c) Hough + faixas sobrepostas', sobrepor(frame, resultado, False))]
    if vista is not None:
        paineis.append(('(d) vista de cima + grau 2',
                        painel_vista_de_cima(frame, resultado, vista)))
    return tira(paineis, largura)


def erro_das_bordas(resultado, gabarito, reta=False):
    """
    Devolve os erros (px) das linhas esquerda e direita contra o gabarito do simulador.

    reta=False usa a curva da etapa (d) quando a linha tem uma; reta=True usa sempre a reta.
    """
    erros = {'esquerda': [], 'direita': []}
    for (u_esq, v_esq), (u_dir, v_dir) in gabarito:
        if resultado['esquerda']:
            erros['esquerda'].append(
                abs(coluna_na_altura(resultado['esquerda'], v_esq, reta) - u_esq))
        if resultado['direita']:
            erros['direita'].append(
                abs(coluna_na_altura(resultado['direita'], v_dir, reta) - u_dir))
    return erros


def _estatistica(valores):
    if not valores:
        return None
    v = np.asarray(valores, dtype=float)
    return {'n': int(v.size), 'mediana': round(float(np.median(v)), 2),
            'media': round(float(v.mean()), 2), 'p90': round(float(np.percentile(v, 90)), 2)}


def main(argv=None):
    from tp4_extras.simulador import (bloco_do_no, bordas_da_faixa, criar_ambiente, frame_bgr,
                                      homografia_do_chao, situacao_cruzamento)

    ap = argparse.ArgumentParser(description='Deteccao de faixas (HSV, Canny, Hough) no MetaDrive')
    ap.add_argument('--passos', type=int, default=600, help='passos de simulacao (0,1 s cada)')
    ap.add_argument('--cada', type=int, default=2, help='processa um frame a cada N passos')
    ap.add_argument('--mapa', default='SCSCS', help='blocos do mapa (S reta, C curva, X, T, O)')
    ap.add_argument('--semente', type=int, default=0)
    ap.add_argument('--cenarios', type=int, default=5, help='cenarios (sementes) disponiveis')
    ap.add_argument('--trafego', type=float, default=0.08, help='densidade de trafego (0-1)')
    ap.add_argument('--largura', type=int, default=640)
    ap.add_argument('--altura', type=int, default=360)
    ap.add_argument('--amostras', type=int, default=8, help='frames com o resultado a salvar')
    ap.add_argument('--ajuste', choices=('curva', 'reta'), default='curva',
                    help='curva: grau 2 na vista de cima, etapa (d); reta: so a reta na imagem')
    ap.add_argument('--saida', default=None, help='pasta base (padrao <ws>/log/tp4_extras)')
    ap.add_argument('--video', action='store_true', help='grava faixas.mp4 com o resultado')
    ap.add_argument('--mostrar', action='store_true', help='janela ao vivo (precisa de DISPLAY)')
    ap.add_argument('--janela', action='store_true',
                    help='abre tambem a janela do simulador, com o carro visto de fora')
    args = ap.parse_args(argv)

    pasta = pasta_saida('faixas', args.saida)
    env = criar_ambiente(args.largura, args.altura, mapa=args.mapa, semente=args.semente,
                         cenarios=args.cenarios, trafego=args.trafego, janela=args.janela)
    semente = args.semente
    obs, _ = env.reset(seed=semente)
    total = max(1, args.passos // max(1, args.cada))
    salvar_a_cada = max(1, total // max(1, args.amostras))
    guardar_a_cada = max(1, total // 30)        # candidatos ao mosaico das etapas
    video = None
    vista, calibrar = None, args.ajuste == 'curva'
    contagem = {'frames': 0, 'na_via': 0, 'com_linha': 0, 'com_faixa': 0, 'no_cruzamento': 0}
    ajustes = {'grau_2': 0, 'grau_1': 0, 'so_a_reta': 0}
    n_linhas, n_segmentos, tempos = [], [], []
    por_bloco = {}
    modelos = ('curva', 'reta') if calibrar else ('reta',)
    erros = {m: {'esquerda': [], 'direita': []} for m in modelos}
    erros_bloco = {}
    candidatos, salvos = [], 0
    contraste = None                    # frame de curva em que a reta e a curva mais diferem
    try:
        for passo in range(args.passos):
            obs, _, terminou, truncou, _ = env.step([0.0, 0.0])
            if passo % max(1, args.cada) == 0:
                frame = frame_bgr(obs)
                if calibrar:                    # uma vez: a camera nao muda de lugar no carro
                    calibrar = False
                    homografia = homografia_do_chao(env)
                    if homografia is None:
                        print('[faixas] aviso: nao foi possivel calibrar a vista de cima; '
                              'o ajuste fica so com a reta')
                        modelos = ('reta',)
                    else:
                        vista = preparar_vista_de_cima(homografia, frame.shape)
                t0 = time.perf_counter()
                resultado = detectar_faixas(frame, vista=vista)
                tempos.append((time.perf_counter() - t0) * 1000.0)
                dentro = situacao_cruzamento(env)[0]
                contagem['frames'] += 1
                n_linhas.append(len(resultado['linhas']))
                n_segmentos.append(len(resultado['segmentos']))
                completa = bool(resultado['esquerda'] and resultado['direita'])
                gabarito = None
                if dentro:
                    contagem['no_cruzamento'] += 1
                else:
                    contagem['na_via'] += 1
                    contagem['com_linha'] += bool(resultado['linhas'])
                    contagem['com_faixa'] += completa
                    letra = bloco_do_no(env.agent.lane_index[1])[1]
                    bloco = por_bloco.setdefault(letra, {'frames': 0, 'com_faixa': 0})
                    bloco['frames'] += 1
                    bloco['com_faixa'] += completa
                    for linha in (resultado['esquerda'], resultado['direita']):
                        if linha:
                            curva = linha.get('curva')
                            ajustes['so_a_reta' if curva is None
                                    else 'grau_%d' % curva['grau']] += 1
                    gabarito = bordas_da_faixa(env)
                    if gabarito:
                        do_frame = {}
                        for modelo in modelos:
                            e = erro_das_bordas(resultado, gabarito, reta=modelo == 'reta')
                            do_frame[modelo] = e
                            no_bloco = erros_bloco.setdefault(letra, {
                                m: {'esquerda': [], 'direita': []} for m in modelos})
                            for lado in ('esquerda', 'direita'):
                                erros[modelo][lado] += e[lado]
                                no_bloco[modelo][lado] += e[lado]
                        if vista is not None and completa and letra == 'C':
                            pior = {m: max(e['esquerda'] + e['direita'])
                                    for m, e in do_frame.items()}
                            ganho = pior['reta'] - pior['curva']
                            if contraste is None or ganho > contraste[0]:
                                contraste = (ganho, frame, resultado, gabarito)
                imagem = sobrepor(frame, resultado)
                if completa and not dentro and contagem['com_faixa'] % guardar_a_cada == 0:
                    candidatos.append((passo, frame, resultado))
                if contagem['frames'] % salvar_a_cada == 0 and salvos < args.amostras:
                    salvos += 1
                    cv2.imwrite(os.path.join(pasta, 'faixas_%02d.jpg' % salvos), imagem,
                                [cv2.IMWRITE_JPEG_QUALITY, 92])
                if args.video:
                    if video is None:
                        video = cv2.VideoWriter(os.path.join(pasta, 'faixas.mp4'),
                                                cv2.VideoWriter_fourcc(*'mp4v'),
                                                10.0 / max(1, args.cada),
                                                (imagem.shape[1], imagem.shape[0]))
                    video.write(imagem)
                if args.mostrar:
                    cv2.imshow('faixas (q sai)', imagem)
                    if cv2.waitKey(1) & 0xFF == ord('q'):
                        break
            if terminou or truncou:
                semente = args.semente + (semente - args.semente + 1) % max(1, args.cenarios)
                obs, _ = env.reset(seed=semente)
    finally:
        env.close()
        if video is not None:
            video.release()
        if args.mostrar:
            cv2.destroyAllWindows()

    if candidatos:
        escolhidos = [candidatos[int(i)] for i in
                      np.linspace(0, len(candidatos) - 1, min(3, len(candidatos)))]
        tiras = [paineis_das_etapas(frame, resultado, vista=vista)
                 for _, frame, resultado in escolhidos]
        cv2.imwrite(os.path.join(pasta, 'faixas_etapas.jpg'), np.vstack(tiras),
                    [cv2.IMWRITE_JPEG_QUALITY, 90])
    if contraste is not None:
        _, frame, resultado, gabarito = contraste
        cv2.imwrite(os.path.join(pasta, 'faixas_reta_x_curva.jpg'), tira([
            ('(c) reta na imagem', sobrepor(frame, resultado, False, reta=True,
                                            gabarito=gabarito)),
            ('(d) grau 2 na vista de cima', sobrepor(frame, resultado, False,
                                                     gabarito=gabarito)),
            ('vista de cima', painel_vista_de_cima(frame, resultado, vista))], 640),
            [cv2.IMWRITE_JPEG_QUALITY, 92])
    na_via = max(1, contagem['na_via'])
    principal = modelos[0]
    resumo = {
        'mapa': args.mapa, 'semente': args.semente, 'trafego': args.trafego,
        'resolucao': [args.largura, args.altura], 'passos': args.passos, 'cada': args.cada,
        'ajuste': ('grau 2 na vista de cima' if principal == 'curva' else 'reta na imagem'),
        'frames_processados': contagem['frames'],
        'frames_dentro_de_cruzamento': contagem['no_cruzamento'],
        'frames_na_via': contagem['na_via'],
        'na_via_com_alguma_linha': contagem['com_linha'],
        'na_via_com_as_duas_linhas_da_faixa': contagem['com_faixa'],
        'taxa_alguma_linha': round(contagem['com_linha'] / na_via, 4),
        'taxa_faixa_do_veiculo': round(contagem['com_faixa'] / na_via, 4),
        'faixa_do_veiculo_por_bloco': {
            letra: dict(b, taxa=round(b['com_faixa'] / max(1, b['frames']), 4))
            for letra, b in sorted(por_bloco.items())},
        'linhas_por_frame': round(float(np.mean(n_linhas)), 2) if n_linhas else 0.0,
        'segmentos_hough_por_frame': round(float(np.mean(n_segmentos)), 1) if n_segmentos else 0.0,
        'ms_por_frame': round(float(np.mean(tempos)), 2) if tempos else None,
        'erro_px_borda_esquerda': _estatistica(erros[principal]['esquerda']),
        'erro_px_borda_direita': _estatistica(erros[principal]['direita']),
    }
    if principal == 'curva' and vista is not None:
        resumo['linhas_da_faixa_por_ajuste'] = ajustes
        resumo['erro_px_so_com_a_reta'] = {
            lado: _estatistica(erros['reta'][lado]) for lado in ('esquerda', 'direita')}
        resumo['homografia_chao_imagem'] = [[round(float(c), 6) for c in linha]
                                            for linha in vista['chao_imagem']]
    resumo['erro_px_por_bloco'] = {
        letra: {m: {lado: _estatistica(b[m][lado]) for lado in ('esquerda', 'direita')}
                for m in modelos}
        for letra, b in sorted(erros_bloco.items())}
    resumo['parametros'] = {k: v for k, v in PARAMETROS.items()}
    with open(os.path.join(pasta, 'faixas_resumo.json'), 'w', encoding='utf-8') as arquivo:
        json.dump(resumo, arquivo, indent=2, ensure_ascii=False)
    print('[faixas] %d frames (%d na via, %d dentro de cruzamento)'
          % (contagem['frames'], contagem['na_via'], contagem['no_cruzamento']))
    print('[faixas] na via: alguma linha em %.1f%%, as duas linhas da faixa do veiculo em %.1f%%'
          % (100.0 * resumo['taxa_alguma_linha'], 100.0 * resumo['taxa_faixa_do_veiculo']))
    print('[faixas] faixa do veiculo por bloco (I inicio, S reta, C curva): '
          + ', '.join('%s %d/%d' % (letra, b['com_faixa'], b['frames'])
                      for letra, b in sorted(por_bloco.items())))
    nomes = {'curva': 'grau 2 na vista de cima', 'reta': 'reta na imagem'}
    for modelo in modelos:
        for lado in ('esquerda', 'direita'):
            e = _estatistica(erros[modelo][lado])
            if e:
                print('[faixas] %s, borda %s contra o simulador: mediana %.1f px, p90 %.1f px '
                      '(%d medidas)' % (nomes[modelo], lado, e['mediana'], e['p90'], e['n']))
    for letra, b in sorted(erros_bloco.items()):
        partes = []
        for modelo in modelos:
            for lado in ('esquerda', 'direita'):
                e = _estatistica(b[modelo][lado])
                if e:
                    partes.append('%s %s p90 %.1f' % (modelo, lado, e['p90']))
        print('[faixas] bloco %s: %s (px)' % (letra, ', '.join(partes)))
    if principal == 'curva':
        print('[faixas] linhas da faixa do veiculo: %d com grau 2, %d com grau 1 no chao, '
              '%d so com a reta da imagem'
              % (ajustes['grau_2'], ajustes['grau_1'], ajustes['so_a_reta']))
    print('[faixas] %.1f ms por frame; saidas em %s' % (resumo['ms_por_frame'] or 0.0, pasta))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
