# Gera a arte do alvo (textura usada no Blender) e o PDF para impressao.
# A mesma imagem vai para o render e para a impressora, entao a rede treina
# exatamente no que sera impresso.
# Uso: python scripts/alvos/gerador/arte_alvo.py   (precisa de Pillow, numpy e img2pdf)
import json
import os

import img2pdf
from PIL import Image, ImageDraw

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "arte")

DPI = 300
PAGINA_MM = (210.0, 297.0)          # A4 retrato
RAIO_MM = 95.0                      # alvo de 19 cm de diametro, centrado na folha
SS = 2                              # supersampling para bordas suaves
PAPEL = (250, 250, 247)
PRETO = (20, 20, 20)

# nome, aneis, linhas pretas, anel do X, vermelho, peso no sorteio do dataset
VARIANTES = [
    ("principal", 10, True, True, (205, 22, 28), 0.50),
    ("sem_linhas", 10, False, False, (195, 28, 32), 0.14),
    ("8_aneis", 8, True, False, (215, 32, 30), 0.12),
    ("6_aneis", 6, False, False, (182, 16, 22), 0.12),
    ("5_aneis", 5, True, True, (208, 38, 36), 0.12),
]


def mm2px(mm):
    return mm / 25.4 * DPI * SS


def desenhar(aneis, linhas, anel_x, vermelho):
    w, h = round(mm2px(PAGINA_MM[0])), round(mm2px(PAGINA_MM[1]))
    img = Image.new("RGB", (w, h), PAPEL)
    d = ImageDraw.Draw(img)
    cx, cy = w / 2, h / 2
    raio = mm2px(RAIO_MM)
    passo = raio / aneis
    lw = max(1, round(mm2px(0.7)))

    def circulo(r, fill=None, outline=None, width=0):
        d.ellipse((cx - r, cy - r, cx + r, cy + r), fill=fill, outline=outline, width=width)

    for k in range(aneis - 1, -1, -1):              # de fora para dentro; k=0 e a mosca
        circulo((k + 1) * passo, fill=vermelho if k % 2 == 0 else PAPEL)
    if linhas:
        for k in range(aneis, 0, -1):
            circulo(k * passo, outline=PRETO, width=lw)
    else:
        circulo(raio, outline=PRETO, width=lw)          # contorno externo sempre visivel
    if anel_x:
        circulo(passo / 2, outline=PRETO, width=lw)
    return img.resize((w // SS, h // SS), Image.LANCZOS)


def main():
    os.makedirs(OUT, exist_ok=True)
    spec = {"pagina_mm": PAGINA_MM, "raio_mm": RAIO_MM, "dpi": DPI, "variantes": []}
    for nome, aneis, linhas, anel_x, vermelho, peso in VARIANTES:
        arq = f"alvo_{nome}.png"
        desenhar(aneis, linhas, anel_x, vermelho).save(os.path.join(OUT, arq), dpi=(DPI, DPI))
        spec["variantes"].append({"nome": nome, "arquivo": arq, "aneis": aneis, "peso": peso})
        print("gerado", arq)
    with open(os.path.join(OUT, "variantes.json"), "w", encoding="utf-8") as f:
        json.dump(spec, f, indent=2, ensure_ascii=False)

    a4 = (img2pdf.mm_to_pt(PAGINA_MM[0]), img2pdf.mm_to_pt(PAGINA_MM[1]))
    pdf = os.path.join(OUT, "alvo_principal_A4.pdf")
    with open(pdf, "wb") as f:
        f.write(img2pdf.convert(os.path.join(OUT, "alvo_principal.png"),
                                layout_fun=img2pdf.get_layout_fun(a4)))
    print("gerado", pdf, "(imprimir em 100%, sem ajustar a pagina)")


if __name__ == "__main__":
    main()
