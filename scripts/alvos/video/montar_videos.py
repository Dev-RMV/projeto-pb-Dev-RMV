# Monta os videos de teste a partir dos quadros renderizados por gerar_video.py:
#   alvos_limpo.mp4     render direto
#   alvos_dv20.mp4      com a "cara" da camera DV20 (degradacao FIXA, como uma camera de verdade)
#   alvos_gabarito.mp4  render limpo com as caixas e IDs do gabarito desenhados (conferencia)
# e gabarito_mosaico.jpg (12 quadros com o gabarito) para conferir rapido.
# Uso: python scripts/alvos/video/montar_videos.py
# O alvos_dv20.mp4 usado no projeto esta versionado em ros2_ws/midia/.
import glob
import sys
from collections import defaultdict
from pathlib import Path

import cv2
import numpy as np

AQUI = Path(__file__).resolve().parent
sys.path.insert(0, str(AQUI.parent / "camera"))
import metricas_imagem as mi  # noqa: E402

FPS = 30
CORES = {1: (60, 220, 60), 2: (255, 180, 0), 3: (0, 200, 255), 4: (255, 80, 200), 5: (80, 80, 255)}


def dv20(img, semente):
    """Degradacao fixa tipo DV20 na resolucao da camera (1280x720).
    sigma 1,5 aqui equivale a ~0,75 na escala de 640 px, o valor calibrado em treino\\degradacao_dv20.py."""
    rng = np.random.default_rng(semente)
    x = cv2.GaussianBlur(img, (0, 0), 1.5).astype(np.float32)
    x = (x - 128) * 0.90 + 128                              # contraste mais baixo
    x *= np.array([1.03, 1.0, 0.98], np.float32)            # BGR: leve puxada para o azul
    x += rng.normal(0, 1.0, x.shape).astype(np.float32)     # ~1 nivel de ruido entre quadros
    x = np.clip(x, 0, 255).astype(np.uint8)
    ok, buf = cv2.imencode(".jpg", x, [cv2.IMWRITE_JPEG_QUALITY, 70])   # compressao do MJPEG
    return cv2.imdecode(buf, cv2.IMREAD_COLOR)


def escritor(nome, w, h):
    v = cv2.VideoWriter(str(AQUI / nome), cv2.VideoWriter_fourcc(*"mp4v"), FPS, (w, h))
    if not v.isOpened():
        raise SystemExit("OpenCV sem suporte a MP4 (mp4v) nesta instalacao")
    return v


def main():
    quadros = sorted(glob.glob(str(AQUI / "quadros" / "quadro_*.jpg")))
    if not quadros:
        raise SystemExit("Nenhum quadro em video\\quadros (rode gerar_video.py antes)")
    gt = defaultdict(list)
    for linha in open(AQUI / "gabarito" / "gt_mot.txt"):
        if linha.strip():
            f, i, x, y, w, h, _, _, vis = linha.split(",")
            gt[int(f)].append((int(i), float(x), float(y), float(w), float(h), float(vis)))
    h, w = cv2.imread(quadros[0]).shape[:2]
    v_limpo, v_dv20, v_gab = escritor("alvos_limpo.mp4", w, h), escritor("alvos_dv20.mp4", w, h), escritor("alvos_gabarito.mp4", w, h)
    amostras_dv20, mosaico = [], []
    escolhidos = set(np.linspace(1, len(quadros), 12).round().astype(int))
    for k, q in enumerate(quadros, start=1):
        img = cv2.imread(q)
        v_limpo.write(img)
        d = dv20(img, k)
        v_dv20.write(d)
        if k % 60 == 0:
            amostras_dv20.append(d)
        g = img.copy()
        for i, x, y, bw, bh, vis in gt.get(k, []):
            c = CORES.get(i, (255, 255, 255))
            cv2.rectangle(g, (int(x), int(y)), (int(x + bw), int(y + bh)), c, 2)
            cv2.putText(g, f"id {i}  vis {vis:.0%}", (int(x), max(14, int(y) - 6)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, c, 1, cv2.LINE_AA)
        cv2.putText(g, f"quadro {k}  t={(k - 1) / FPS:.1f}s", (10, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2, cv2.LINE_AA)
        v_gab.write(g)
        if k in escolhidos:
            mosaico.append(cv2.resize(g, (w // 2, h // 2), interpolation=cv2.INTER_AREA))
    for v in (v_limpo, v_dv20, v_gab):
        v.release()
    linhas = [np.hstack(mosaico[i:i + 4]) for i in range(0, 12, 4)]
    cv2.imwrite(str(AQUI / "gabarito_mosaico.jpg"), np.vstack(linhas), [cv2.IMWRITE_JPEG_QUALITY, 88])

    # confere a degradacao com as mesmas metricas da calibracao (escala de 640 px)
    p = np.array([mi.percentis_borda(mi.para_escala_rede(a)) for a in amostras_dv20])
    limpos = [mi.para_escala_rede(cv2.imread(quadros[i])) for i in range(59, len(quadros), 60)]
    pl = np.array([mi.percentis_borda(a) for a in limpos])
    print(f"{len(quadros)} quadros -> alvos_limpo.mp4, alvos_dv20.mp4, alvos_gabarito.mp4, gabarito_mosaico.jpg")
    print(f"bordas p10/p20 (640 px): limpo {np.nanmedian(pl[:, 0]):.2f}/{np.nanmedian(pl[:, 1]):.2f} | "
          f"DV20 simulada {np.nanmedian(p[:, 0]):.2f}/{np.nanmedian(p[:, 1]):.2f} | camera real 1.75/2.25")


if __name__ == "__main__":
    main()
