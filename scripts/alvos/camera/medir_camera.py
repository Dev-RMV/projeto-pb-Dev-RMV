# Mede o "perfil" da camera (ruido, nitidez, cor, qualidade do MJPEG) com a cena PARADA.
# Deixe a camera imovel apontada para uma cena com bordas (estante, moveis) durante ~5 s.
# Uso: python scripts/alvos/camera/medir_camera.py [indice]
# Saida: scripts/alvos/camera/perfil_dv20.json e quadros_dv20/quadro_XX.png
import json
import sys
import time
from pathlib import Path

import cv2
import numpy as np

from metricas_imagem import (cor_media, largura_borda, para_escala_rede, qualidade_jpeg, ruido_espacial,
                             ruido_temporal)

AQUI = Path(__file__).resolve().parent
IDX = int(sys.argv[1]) if len(sys.argv) > 1 else 0
N_QUADROS = 40


def abrir(converter=True):
    cap = cv2.VideoCapture(IDX, cv2.CAP_DSHOW)
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)
    cap.set(cv2.CAP_PROP_FPS, 30)
    if not converter:
        cap.set(cv2.CAP_PROP_CONVERT_RGB, 0)
    return cap


def main():
    cap = abrir()
    if not cap.isOpened():
        raise SystemExit("Nao consegui abrir a camera")
    t0 = time.time()
    while time.time() - t0 < 2.0:                       # deixa a auto-exposicao estabilizar
        cap.read()
    quadros = []
    for _ in range(N_QUADROS):
        ok, f = cap.read()
        if ok:
            quadros.append(f)
    cap.release()
    if len(quadros) < 10:
        raise SystemExit("Poucos quadros capturados")
    h, w = quadros[0].shape[:2]

    # qualidade do MJPEG: pede o quadro ainda comprimido (nem todo driver permite)
    q_jpeg = None
    cap = abrir(converter=False)
    for _ in range(5):
        ok, raw = cap.read()
        if ok and raw is not None and raw.ndim <= 2 and raw.size > 1000 and raw.reshape(-1)[:2].tobytes() == b"\xff\xd8":
            q_jpeg = qualidade_jpeg(raw.reshape(-1))
            break
    cap.release()

    rede = [para_escala_rede(f) for f in quadros]
    media_rede = para_escala_rede(np.mean(quadros, axis=0).clip(0, 255).astype(np.uint8))
    bw_media, n_bw = largura_borda(media_rede)
    bw_unico = [largura_borda(f)[0] for f in rede[:10]]
    perfil = {
        "camera": "DV20 USB CAMERA",
        "resolucao_captura": [w, h],
        "quadros": len(quadros),
        "ruido_temporal_1280": round(ruido_temporal(quadros), 2),
        "ruido_temporal_640": round(ruido_temporal(rede), 2),
        "ruido_espacial_640_mediana": round(float(np.nanmedian([ruido_espacial(f) for f in rede])), 2),
        "largura_borda_640_media_dos_quadros": round(bw_media, 2),
        "largura_borda_640_quadro_unico_mediana": round(float(np.nanmedian(bw_unico)), 2),
        "bordas_medidas": n_bw,
        "largura_borda_1280_media_dos_quadros": round(largura_borda(np.mean(quadros, axis=0).clip(0, 255).astype(np.uint8))[0], 2),
        "cor_media": cor_media(np.mean(quadros, axis=0).astype(np.uint8)),
        "qualidade_mjpeg_estimada": q_jpeg,
        "observacao": "ruido e bordas medidos em escala de cinza; 640 = escala que a rede ve",
    }
    pasta = AQUI / "quadros_dv20"
    pasta.mkdir(exist_ok=True)
    for i, f in enumerate(quadros[:8]):
        cv2.imwrite(str(pasta / f"quadro_{i:02d}.png"), f)
    with open(AQUI / "perfil_dv20.json", "w", encoding="utf-8") as fh:
        json.dump(perfil, fh, indent=1, ensure_ascii=False)
    print(json.dumps(perfil, indent=1, ensure_ascii=False))


if __name__ == "__main__":
    main()
