# Desenha os rotulos sobre as imagens e monta mosaicos para conferencia visual.
#   verde  = caixa rotulada (vai para o treino)
#   cinza  = alvo na cena mas NAO rotulado (muito ocluido, pequeno demais ou folha negativa)
#   x vermelho = centro real do alvo (projecao do centro 3D)
#   ponto ciano = centro da caixa
# Uso: python scripts/alvos/gerador/conferir.py [DIR_DATASET] [split] [qtd]   (padrao: datasets/alvos train 16)
# Saida: <DIR_DATASET>/conferencia/mosaico_<split>.jpg
import glob
import json
import os
import sys

from PIL import Image, ImageDraw

base = sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))), "datasets", "alvos")
split = sys.argv[2] if len(sys.argv) > 2 else "train"
qtd = int(sys.argv[3]) if len(sys.argv) > 3 else 16
COLS, TW = 4, 480

metas = sorted(glob.glob(os.path.join(base, "meta", split, "*.json")))[:qtd]
out_dir = os.path.join(base, "conferencia")
os.makedirs(out_dir, exist_ok=True)
tiles = []
for mp in metas:
    m = json.load(open(mp, encoding="utf-8"))
    im = Image.open(os.path.join(base, "images", split, m["arquivo"])).convert("RGB")
    d = ImageDraw.Draw(im)
    lw = max(2, im.width // 400)
    for a in m["alvos"]:
        if "bbox_px" not in a:
            continue
        x0, y0, x1, y1 = a["bbox_px"]
        cor = (40, 230, 60) if a["rotulado"] else (150, 150, 150)
        d.rectangle((x0, y0, x1, y1), outline=cor, width=lw)
        cx, cy = a["centro_real_px"]
        k = 3 * lw
        d.line((cx - k, cy - k, cx + k, cy + k), fill=(255, 30, 30), width=lw)
        d.line((cx - k, cy + k, cx + k, cy - k), fill=(255, 30, 30), width=lw)
        bx, by = a["centro_bbox_px"]
        d.ellipse((bx - lw, by - lw, bx + lw, by + lw), fill=(0, 230, 255))
        txt = f"vis {a['visivel']:.0%} {a['montagem']} {a.get('corte', '')}" + (" NEG" if a["negativo"] else "")
        d.text((x0 + 3, max(0, y0 - 12)), txt, fill=cor)
    th = round(im.height * TW / im.width)
    t = im.resize((TW, th), Image.LANCZOS)
    ImageDraw.Draw(t).text((4, 4), m["arquivo"], fill=(255, 255, 0))
    tiles.append(t)

for n0 in range(0, len(tiles), COLS * 4):
    grupo = tiles[n0:n0 + COLS * 4]
    th = grupo[0].height
    rows = (len(grupo) + COLS - 1) // COLS
    sheet = Image.new("RGB", (COLS * TW + (COLS - 1) * 4, rows * th + (rows - 1) * 4), (30, 30, 30))
    for i, t in enumerate(grupo):
        sheet.paste(t, ((i % COLS) * (TW + 4), (i // COLS) * (th + 4)))
    p = os.path.join(out_dir, f"mosaico_{split}_{n0 // (COLS * 4):03d}.jpg")
    sheet.save(p, quality=90)
    print("salvo", p)
