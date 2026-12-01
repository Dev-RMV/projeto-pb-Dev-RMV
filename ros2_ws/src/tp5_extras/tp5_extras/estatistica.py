"""Contas pequenas usadas pelas avaliacoes: intervalo de Wilson e media com desvio-padrao."""

import math


def wilson(sucessos, total, z=1.96):
    """
    Devolve o intervalo de confianca de Wilson (95% por padrao) de uma proporcao.

    Para taxas medidas em poucos episodios (8 de 10, 0 de 10) o desvio-padrao nao serve: daria
    barras que passam de 100% ou que somem no zero. O intervalo de Wilson fica sempre entre 0
    e 1, e 0 de 10 vira "entre 0% e 28%", nao "nunca".
    """
    if total <= 0:
        return 0.0, 1.0
    p = sucessos / total
    denominador = 1.0 + z * z / total
    centro = (p + z * z / (2.0 * total)) / denominador
    meia = z * math.sqrt(p * (1.0 - p) / total + z * z / (4.0 * total * total)) / denominador
    return max(0.0, centro - meia), min(1.0, centro + meia)


def media_desvio(valores):
    """Devolve (media, desvio-padrao amostral) de uma lista; o desvio de um valor so e 0."""
    valores = [float(v) for v in valores]
    if not valores:
        return float('nan'), float('nan')
    media = sum(valores) / len(valores)
    if len(valores) < 2:
        return media, 0.0
    return media, math.sqrt(sum((v - media) ** 2 for v in valores) / (len(valores) - 1))


def taxa_com_intervalo(sucessos, total):
    """Formata uma taxa como '8/10 (49% a 94%)'."""
    baixo, alto = wilson(sucessos, total)
    return '%d/%d (%.0f%% a %.0f%%)' % (sucessos, total, 100.0 * baixo, 100.0 * alto)
