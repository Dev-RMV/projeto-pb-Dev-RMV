# Compara o que a rede ve: quadro REAL da DV20 x render LIMPO x render DEGRADADO (tipo DV20).
# Tudo na escala de 640 px. Os recortes sao ampliados 4x SEM suavizar, para ver os pixels.
# Uso: python scripts/alvos/treino/comparar_degradacao.py
# Saida: scripts/alvos/treino/comparacao_dv20.png e comparacao_dv20.json
# Precisa dos quadros reais da camera em scripts/alvos/camera/quadros_dv20/ (gravados por
# camera/medir_camera.py; nao sao versionados). Os numeros da comparacao usada no projeto estao em
# docs/evidencias/tp2/treino_alvo_yolov8s_640/comparacao_dv20.json.
import glob
import json
import sys
from pathlib import Path

import albumentations as A
import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont

AQUI = Path(__file__).resolve().parent
RAIZ = AQUI.parent
sys.path.insert(0, str(RAIZ / "camera"))
import metricas_imagem as mi  # noqa: E402
from degradacao_dv20 import degradacao_dv20  # noqa: E402

DATASET = RAIZ.parent.parent / "datasets" / "alvos"
W, H = 640, 360
CW, CH, ZOOM = 160, 90, 4            # recorte 160x90 ampliado 4x = 640x360


def rgb(img_bgr):
    return Image.fromarray(cv2.cvtColor(img_bgr, cv2.COLOR_BGR2RGB))


def recorte(img, cx, cy):
    x0 = int(min(max(cx - CW / 2, 0), img.shape[1] - CW))
    y0 = int(min(max(cy - CH / 2, 0), img.shape[0] - CH))
    c = img[y0:y0 + CH, x0:x0 + CW]
    return cv2.resize(c, (CW * ZOOM, CH * ZOOM), interpolation=cv2.INTER_NEAREST)


def centro_de_bordas(img):
    """Ponto com mais bordas (para recortar o quadro real num lugar com detalhe)."""
    g = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    e = cv2.Canny(g, 40, 120).astype(np.float32)
    d = cv2.boxFilter(e, -1, (CW, CH))
    y, x = np.unravel_index(np.argmax(d[CH:-CH, CW:-CW]), d[CH:-CH, CW:-CW].shape)
    return x + CW, y + CH


def escolher_renders(n=3):
    """Renders com um alvo rotulado de tamanho medio, de montagens diferentes."""
    escolhidos, montagens = [], set()
    for mp in sorted(glob.glob(str(DATASET / "meta" / "train" / "*.json"))):
        m = json.load(open(mp, encoding="utf-8"))
        alvos = [a for a in m["alvos"] if a["rotulado"] and 90 <= a["bbox_px"][2] - a["bbox_px"][0] <= 360
                 and a["visivel"] > 0.9 and a["montagem"] not in montagens]
        if alvos:
            escolhidos.append((m["arquivo"], alvos[0]))
            montagens.add(alvos[0]["montagem"])
        if len(escolhidos) == n:
            break
    return escolhidos


def degradar(img, semente, forcar=True):
    return A.Compose(degradacao_dv20(forcar=forcar), seed=semente)(image=img)["image"]


def estatisticas(imgs):
    p = np.array([mi.percentis_borda(i) for i in imgs])
    r = [mi.ruido_espacial(i) for i in imgs]
    return {"borda_p10": round(float(np.nanmedian(p[:, 0])), 2), "borda_p20": round(float(np.nanmedian(p[:, 1])), 2),
            "ruido": round(float(np.nanmedian(r)), 2)}


def main():
    reais = [mi.para_escala_rede(cv2.imread(f)) for f in sorted(glob.glob(str(RAIZ / "camera" / "quadros_dv20" / "*.png")))]
    if not reais:
        raise SystemExit("Rode antes camera\\medir_camera.py")
    real = reais[0]
    renders = escolher_renders()
    if not renders:
        raise SystemExit("Nenhum render adequado em " + str(DATASET))

    # ---- numeros: 40 renders, degradacao do treino (com as probabilidades reais), 3 sorteios cada
    amostra = [mi.para_escala_rede(cv2.imread(str(DATASET / "images" / "train" / json.load(open(p, encoding="utf-8"))["arquivo"])))
               for p in sorted(glob.glob(str(DATASET / "meta" / "train" / "*.json")))[:40]]
    num = {
        "camera_DV20": {**estatisticas(reais), "cor": mi.cor_media(np.mean(reais, axis=0).astype(np.uint8))},
        "render_limpo": estatisticas(amostra),
        "render_degradado_treino": estatisticas([degradar(i, 100 * k + j, forcar=False)
                                                 for k, i in enumerate(amostra) for j in range(3)]),
        "render_degradado_sempre": estatisticas([degradar(i, 100 * k) for k, i in enumerate(amostra)]),
    }

    # ---- figura
    try:
        fonte = ImageFont.truetype("arial.ttf", 22)
        fonte_p = ImageFont.truetype("arial.ttf", 17)
    except OSError:
        fonte = fonte_p = ImageFont.load_default()
    paineis = []                       # (titulo, imagem BGR)
    arq, alvo = renders[0]
    r0 = mi.para_escala_rede(cv2.imread(str(DATASET / "images" / "train" / arq)))
    d0 = degradar(r0, 7)
    x0, y0, x1, y1 = [v / 2 for v in alvo["bbox_px"]]
    cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
    rx, ry = centro_de_bordas(real)
    paineis += [("Camera DV20 (real)", real), ("Render limpo", r0), ("Render com degradacao DV20", d0),
                ("DV20 real - pixels 4x", recorte(real, rx, ry)), ("Limpo - pixels 4x", recorte(r0, cx, cy)),
                ("Degradado - pixels 4x", recorte(d0, cx, cy))]
    for arq, alvo in renders[1:]:
        r = mi.para_escala_rede(cv2.imread(str(DATASET / "images" / "train" / arq)))
        x0, y0, x1, y1 = [v / 2 for v in alvo["bbox_px"]]
        cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
        paineis += [(f"Limpo - pixels 4x ({alvo['montagem']}, {alvo['corte']})", recorte(r, cx, cy)),
                    ("Degradado (sorteio A) - 4x", recorte(degradar(r, 11), cx, cy)),
                    ("Degradado (sorteio B) - 4x", recorte(degradar(r, 23), cx, cy))]

    cols, gap, tit = 3, 8, 30
    rows = (len(paineis) + cols - 1) // cols
    rodape = 150
    fig = Image.new("RGB", (cols * W + (cols + 1) * gap, rows * (H + tit + gap) + gap + rodape), (24, 24, 24))
    dr = ImageDraw.Draw(fig)
    for k, (titulo, img) in enumerate(paineis):
        x = gap + (k % cols) * (W + gap)
        y = gap + (k // cols) * (H + tit + gap)
        dr.text((x + 4, y + 3), titulo, fill=(255, 230, 120), font=fonte)
        fig.paste(rgb(img), (x, y + tit))
    y = gap + rows * (H + tit + gap)
    c, l, d, s = (num["camera_DV20"], num["render_limpo"], num["render_degradado_treino"], num["render_degradado_sempre"])
    linhas = [
        "Medido na escala da rede (640 px). Borda = largura 10-90% das bordas mais nitidas (p10 / p20); menor = mais nitido.",
        f"Camera DV20 real:            borda {c['borda_p10']:.2f} / {c['borda_p20']:.2f} px    ruido {c['ruido']:.2f}",
        f"Render limpo:                borda {l['borda_p10']:.2f} / {l['borda_p20']:.2f} px    ruido {l['ruido']:.2f}",
        f"Render degradado (sempre):   borda {s['borda_p10']:.2f} / {s['borda_p20']:.2f} px    ruido {s['ruido']:.2f}",
        f"Render degradado (treino, 20% passam limpos e cada efeito tem sua probabilidade): "
        f"borda {d['borda_p10']:.2f} / {d['borda_p20']:.2f} px    ruido {d['ruido']:.2f}",
    ]
    for i, t in enumerate(linhas):
        dr.text((gap + 4, y + 6 + i * 27), t, fill=(230, 230, 230), font=fonte_p)
    saida = AQUI / "comparacao_dv20.png"
    fig.save(saida)
    with open(AQUI / "comparacao_dv20.json", "w", encoding="utf-8") as f:
        json.dump(num, f, indent=1, ensure_ascii=False)
    print(json.dumps(num, indent=1, ensure_ascii=False))
    print("salvo", saida)


if __name__ == "__main__":
    main()
