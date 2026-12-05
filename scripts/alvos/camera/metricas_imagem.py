# Metricas de "cara de camera", usadas para calibrar a degradacao dos renders.
# Todas trabalham em imagens BGR uint8 (formato do OpenCV).
import cv2
import numpy as np

LARGURA_REDE = 640      # a rede ve o quadro 1280x720 reduzido para 640x360


def para_escala_rede(img, largura=LARGURA_REDE):
    """Reduz como o Ultralytics/Hailo fazem antes da rede (bilinear)."""
    h, w = img.shape[:2]
    return cv2.resize(img, (largura, round(h * largura / w)), interpolation=cv2.INTER_LINEAR)


def _cinza(img):
    return cv2.cvtColor(img, cv2.COLOR_BGR2GRAY).astype(np.float64)


def ruido_espacial(img):
    """Desvio-padrao do ruido (0-255) estimado numa unica imagem (metodo de Immerkaer, 1996),
    so nas regioes lisas e sem saturacao."""
    g = _cinza(img)
    m = np.array([[1, -2, 1], [-2, 4, -2], [1, -2, 1]], float)
    r = np.abs(cv2.filter2D(g, -1, m))[1:-1, 1:-1]
    mag = np.hypot(cv2.Sobel(g, cv2.CV_64F, 1, 0), cv2.Sobel(g, cv2.CV_64F, 0, 1))[1:-1, 1:-1]
    gi = g[1:-1, 1:-1]
    liso = (mag < np.percentile(mag, 50)) & (gi > 8) & (gi < 247)
    if liso.sum() < 1000:
        return float("nan")
    return float(np.sqrt(np.pi / 2) * r[liso].mean() / 6)


def ruido_temporal(quadros):
    """Desvio-padrao do ruido (0-255) pela diferenca entre quadros seguidos de uma cena parada."""
    vals = []
    for a, b in zip(quadros, quadros[1:]):
        d = (_cinza(a) - _cinza(b)) / np.sqrt(2)
        vals.append(1.4826 * np.median(np.abs(d - np.median(d))))     # MAD: robusto a movimento
    return float(np.median(vals))


def largura_borda(img, n_max=4000, seed=0):
    """Mediana da largura 10-90% das bordas fortes, em pixels (e quantas bordas foram medidas)."""
    larg = larguras_borda(img, n_max, seed)
    if len(larg) < 30:
        return float("nan"), len(larg)
    return float(np.median(larg)), int(len(larg))


def percentis_borda(img, n_max=4000, seed=0):
    """p10 e p20 da largura das bordas. As bordas mais estreitas da imagem mostram o desfoque da
    LENTE/processamento (as mais largas podem ser sombras suaves da propria cena)."""
    larg = larguras_borda(img, n_max, seed)
    if len(larg) < 30:
        return float("nan"), float("nan")
    return float(np.percentile(larg, 10)), float(np.percentile(larg, 20))


def larguras_borda(img, n_max=4000, seed=0):
    """Largura 10-90% de cada borda forte amostrada, em pixels. Mede o desfoque sem depender do conteudo:
    borda perfeita ~1 px; quanto maior, mais 'macia' a imagem."""
    g = _cinza(img).astype(np.float32)
    gs = cv2.GaussianBlur(g, (0, 0), 1.0)
    gx, gy = cv2.Sobel(gs, cv2.CV_32F, 1, 0), cv2.Sobel(gs, cv2.CV_32F, 0, 1)
    mag = np.hypot(gx, gy) + 1e-6
    bordas = cv2.Canny(np.clip(gs, 0, 255).astype(np.uint8), 40, 120)
    h, w = g.shape
    ys, xs = np.nonzero(bordas[8:h - 8, 8:w - 8])
    ys, xs = ys + 8, xs + 8
    if len(xs) < 50:
        return np.array([])
    rng = np.random.default_rng(seed)
    if len(xs) > n_max:
        sel = rng.choice(len(xs), n_max, replace=False)
        ys, xs = ys[sel], xs[sel]
    nx, ny = gx[ys, xs] / mag[ys, xs], gy[ys, xs] / mag[ys, xs]
    t = np.arange(-6, 6.001, 0.25, dtype=np.float32)
    px = (xs[:, None] + nx[:, None] * t[None, :]).astype(np.float32)
    py = (ys[:, None] + ny[:, None] * t[None, :]).astype(np.float32)
    prof = cv2.remap(g, px, py, cv2.INTER_LINEAR)
    a, b = prof[:, :4].mean(1), prof[:, -4:].mean(1)
    c = b - a
    ok = c > 30                                          # so bordas de bom contraste
    p = (prof[ok] - a[ok, None]) / c[ok, None]
    ok2 = (p.max(1) < 1.25) & (p.min(1) > -0.25)         # sem outra borda colada
    p = p[ok2]
    i10 = np.argmax(p >= 0.1, axis=1)
    i90 = np.argmax(p >= 0.9, axis=1)
    larg = (i90 - i10) * 0.25
    return larg[larg > 0]


def cor_media(img):
    """Media de B, G, R (0-255) e razoes R/G e B/G."""
    b, g, r = [float(img[..., i].mean()) for i in range(3)]
    return {"B": round(b, 1), "G": round(g, 1), "R": round(r, 1), "R/G": round(r / g, 3), "B/G": round(b / g, 3)}


def qualidade_jpeg(buf):
    """Estima a qualidade (escala IJG 1-100) de um JPEG a partir da tabela de quantizacao de luminancia."""
    padrao = np.array([16, 11, 10, 16, 24, 40, 51, 61, 12, 12, 14, 19, 26, 58, 60, 55, 14, 13, 16, 24, 40, 57, 69, 56,
                       14, 17, 22, 29, 51, 87, 80, 62, 18, 22, 37, 56, 68, 109, 103, 77, 24, 35, 55, 64, 81, 104, 113,
                       92, 49, 64, 78, 87, 103, 121, 120, 101, 72, 92, 95, 98, 112, 100, 103, 99], float)
    zigzag = [0, 1, 8, 16, 9, 2, 3, 10, 17, 24, 32, 25, 18, 11, 4, 5, 12, 19, 26, 33, 40, 48, 41, 34, 27, 20, 13, 6, 7,
              14, 21, 28, 35, 42, 49, 56, 57, 50, 43, 36, 29, 22, 15, 23, 30, 37, 44, 51, 58, 59, 52, 45, 38, 31, 39,
              46, 53, 60, 61, 54, 47, 55, 62, 63]
    buf = bytes(buf)
    i = buf.find(b"\xff\xdb")
    if i < 0:
        return None
    pq_tq = buf[i + 4]
    if pq_tq >> 4:                                      # tabela de 16 bits: raro
        return None
    q_zz = np.frombuffer(buf[i + 5:i + 69], dtype=np.uint8).astype(float)
    q = np.empty(64)
    q[zigzag] = q_zz
    escala = np.mean(q / padrao) * 100
    return round(float((200 - escala) / 2 if escala <= 100 else 5000 / escala), 1)
