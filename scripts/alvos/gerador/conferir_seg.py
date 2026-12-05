# Conferencia visual dos labels de SEGMENTACAO (datasets/alvos_seg): mosaico com as mascaras pintadas
# (vermelho, 50% de transparencia) e o contorno do poligono sobre a imagem.
# Uso: python scripts/alvos/gerador/conferir_seg.py [--split val] [--n 12] [--seed 0]
# Saida: datasets/alvos_seg/conferencia/mosaico_seg_<split>.jpg
# As imagens sao lidas de <dataset>/images; se essa pasta nao existir, de datasets/alvos/images.
import argparse
import os
import random

import cv2
import numpy as np

DATASETS = os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))), "datasets")
ap = argparse.ArgumentParser()
ap.add_argument("--dataset", default=os.path.join(DATASETS, "alvos_seg"))
ap.add_argument("--split", default="val")
ap.add_argument("--n", type=int, default=12)
ap.add_argument("--seed", type=int, default=0)
ap.add_argument("--largura", type=int, default=640, help="largura de cada celula do mosaico")
args = ap.parse_args()

pasta_lab = os.path.join(args.dataset, "labels", args.split)
pasta_img = os.path.join(args.dataset, "images", args.split)
if not os.path.isdir(pasta_img):          # as imagens ficam so no dataset de deteccao
    pasta_img = os.path.join(DATASETS, "alvos", "images", args.split)
com_alvo = [f for f in sorted(os.listdir(pasta_lab)) if os.path.getsize(os.path.join(pasta_lab, f)) > 0]
rng = random.Random(args.seed)
escolhidos = rng.sample(com_alvo, min(args.n, len(com_alvo)))

celulas = []
for f in escolhidos:
    img = cv2.imread(os.path.join(pasta_img, f[:-4] + ".jpg"))
    h, w = img.shape[:2]
    capa = img.copy()
    contornos = []
    for linha in open(os.path.join(pasta_lab, f)):
        v = linha.split()
        if len(v) < 7:
            continue
        pts = np.array([(float(v[i]) * w, float(v[i + 1]) * h) for i in range(1, len(v) - 1, 2)], np.int32)
        cv2.fillPoly(capa, [pts], (0, 0, 255))
        contornos.append(pts)
    out = cv2.addWeighted(capa, 0.5, img, 0.5, 0)
    cv2.polylines(out, contornos, True, (0, 255, 255), 2, cv2.LINE_AA)
    cv2.putText(out, f"{f[:-4]}  alvos={len(contornos)}", (10, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.8,
                (255, 255, 255), 2, cv2.LINE_AA)
    esc = args.largura / w
    celulas.append(cv2.resize(out, (args.largura, int(h * esc)), interpolation=cv2.INTER_AREA))

cols = 3
linhas = [np.hstack(celulas[i:i + cols]) for i in range(0, len(celulas) - len(celulas) % cols, cols)]
mosaico = np.vstack(linhas)
os.makedirs(os.path.join(args.dataset, "conferencia"), exist_ok=True)
saida = os.path.join(args.dataset, "conferencia", f"mosaico_seg_{args.split}.jpg")
cv2.imwrite(saida, mosaico, [cv2.IMWRITE_JPEG_QUALITY, 85])
print(saida, mosaico.shape)
