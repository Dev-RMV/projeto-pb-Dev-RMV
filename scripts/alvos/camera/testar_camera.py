# Testa a camera USB: resolucoes e FPS reais (MJPG e YUY2) e salva um quadro de teste.
# Uso: python scripts/alvos/camera/testar_camera.py [indice_da_camera]
import json
import sys
import time
from pathlib import Path

import cv2

AQUI = Path(__file__).resolve().parent
IDX = int(sys.argv[1]) if len(sys.argv) > 1 else 0
CANDIDATAS = [(320, 240), (640, 360), (640, 480), (800, 600), (1024, 768), (1280, 720), (1280, 960),
              (1600, 1200), (1920, 1080), (2560, 1440), (2592, 1944), (3840, 2160)]


def medir(fourcc, w, h, n=40):
    cap = cv2.VideoCapture(IDX, cv2.CAP_DSHOW)
    if not cap.isOpened():
        return None
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*fourcc))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, w)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, h)
    cap.set(cv2.CAP_PROP_FPS, 60)
    for _ in range(5):                      # descarta os primeiros quadros (auto-exposicao)
        cap.read()
    ok, frame = cap.read()
    if not ok:
        cap.release()
        return None
    t0 = time.time()
    lidos = 0
    for _ in range(n):
        ok, frame = cap.read()
        lidos += ok
    fps = lidos / (time.time() - t0)
    real = (frame.shape[1], frame.shape[0])
    fc = int(cap.get(cv2.CAP_PROP_FOURCC))
    fc = "".join(chr((fc >> 8 * i) & 0xFF) for i in range(4))
    cap.release()
    return real, round(fps, 1), fc, frame


def main():
    modos = {}
    melhor = None
    for fourcc in ("MJPG", "YUY2"):
        for w, h in CANDIDATAS:
            r = medir(fourcc, w, h)
            if r is None:
                continue
            (rw, rh), fps, fc, frame = r
            chave = (rw, rh, fc)
            if chave not in modos or fps > modos[chave]:
                modos[chave] = fps
            if melhor is None or rw * rh > melhor[1].shape[1] * melhor[1].shape[0]:
                melhor = ((rw, rh), frame)
    if not modos:
        raise SystemExit(f"Nao consegui abrir a camera {IDX} (em uso por outro programa?)")
    print(f"Camera {IDX}: modos que funcionaram (largura x altura, formato, FPS medido):")
    lista = []
    for (w, h, fc), fps in sorted(modos.items(), key=lambda kv: (kv[0][0] * kv[0][1], kv[0][2])):
        print(f"  {w:5d} x {h:<5d} {fc:5s} {fps:5.1f} fps")
        lista.append({"largura": w, "altura": h, "formato": fc, "fps_medido": fps})
    (w, h), frame = melhor
    foto = AQUI / f"teste_camera_{w}x{h}.jpg"
    cv2.imwrite(str(foto), frame)
    print("Quadro de teste salvo em", foto)
    with open(AQUI / "modos_camera.json", "w", encoding="utf-8") as f:
        json.dump({"indice": IDX, "modos": lista}, f, indent=1)


if __name__ == "__main__":
    main()
