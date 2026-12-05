# Labels de SEGMENTACAO (poligonos YOLO-seg) para o dataset ja renderizado, sem renderizar de novo.
#
# Cada cena e reconstruida no Blender a partir da semente guardada em meta\<split>\<nome>.json
# (so a camera e os alvos: suportes, ambiente, distratores e luzes nao influem no contorno).
# Para cada alvo ROTULADO no meta, os 96 pontos da borda externa do alvo (os mesmos que geram a
# caixa, acompanhando curvatura e rugas) sao projetados na camera, cortados na borda do quadro e
# gravados como um poligono normalizado: "0 x1 y1 x2 y2 ...". A mascara e AMODAL (como a caixa):
# cobre o alvo inteiro mesmo com um objeto na frente, para o centro continuar sendo o ponto de mira.
#
# Conferencia: a caixa do poligono reconstruido e comparada com bbox_amodal_px do meta. Se nao
# bater (tolerancia 2 px), a cena mudou desde a geracao e entra o FALLBACK: elipse inscrita na
# bbox_amodal_px. O resumo no fim diz quantos alvos usaram o fallback.
#
# Uso (na raiz do repositorio):
#   blender --background --factory-startup --python scripts/alvos/gerador/gerar_labels_seg.py
#   (--factory-startup: Blender sem add-ons; opcoes: --dataset DIR  --out DIR  --splits train,val  --limite N)
# Entrada: datasets/alvos (images, labels e meta). Saida em datasets/alvos_seg:
#   labels/<split>/<nome>.txt, data.yaml e labels_seg_resumo.json.
# As imagens sao as mesmas do datasets/alvos e nao sao duplicadas no repositorio. Antes de treinar,
# crie datasets/alvos_seg/images com hard links (nao use juncao de pasta: o Ultralytics resolve o
# caminho e le os labels de caixa):
#   python scripts/alvos/gerador/ligar_imagens_seg.py
# e treine com
#   python scripts/alvos/treino/treinar.py --modelo yolov8n-seg.pt --data datasets/alvos_seg/data.yaml --imgsz 416
import argparse
import json
import math
import os
import random
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
DATASETS = os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(HERE))), "datasets")

ap = argparse.ArgumentParser()
ap.add_argument("--dataset", default=os.path.join(DATASETS, "alvos"), help="dataset com images/labels/meta")
ap.add_argument("--out", default=os.path.join(DATASETS, "alvos_seg"))
ap.add_argument("--splits", default="train,val")
ap.add_argument("--limite", type=int, default=0, help="so as N primeiras imagens de cada split (teste)")
ap.add_argument("--tolerancia", type=float, default=2.0, help="px de diferenca aceita entre a caixa reconstruida e o meta")
args = ap.parse_args(sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else [])

# o gerador parseia sys.argv ao ser importado: entrega uma linha vazia (todos os padroes)
sys.argv = [sys.argv[0]]
sys.path.insert(0, HERE)
import bpy  # noqa: E402
from bpy_extras.object_utils import world_to_camera_view  # noqa: E402
import gerar_dataset as g  # noqa: E402

RES_X, RES_Y = g.RES_X, g.RES_Y
g.scene.render.resolution_x, g.scene.render.resolution_y = RES_X, RES_Y
g.scene.render.resolution_percentage = 100


def clipar(poly, w, h):
    """Sutherland-Hodgman: poligono (lista de (x, y)) cortado no retangulo [0,w]x[0,h]."""
    def corta(pts, dentro, intersecao):
        saida = []
        if not pts:
            return saida
        prev = pts[-1]
        for cur in pts:
            if dentro(cur):
                if not dentro(prev):
                    saida.append(intersecao(prev, cur))
                saida.append(cur)
            elif dentro(prev):
                saida.append(intersecao(prev, cur))
            prev = cur
        return saida

    def inter_x(p, q, x):
        t = (x - p[0]) / (q[0] - p[0])
        return (x, p[1] + t * (q[1] - p[1]))

    def inter_y(p, q, y):
        t = (y - p[1]) / (q[1] - p[1])
        return (p[0] + t * (q[0] - p[0]), y)

    poly = corta(poly, lambda p: p[0] >= 0, lambda p, q: inter_x(p, q, 0.0))
    poly = corta(poly, lambda p: p[0] <= w, lambda p, q: inter_x(p, q, float(w)))
    poly = corta(poly, lambda p: p[1] >= 0, lambda p, q: inter_y(p, q, 0.0))
    poly = corta(poly, lambda p: p[1] <= h, lambda p, q: inter_y(p, q, float(h)))
    return poly


def elipse(bbox, n=g.N_BORDA):
    x0, y0, x1, y1 = bbox
    cx, cy, a, b = (x0 + x1) / 2, (y0 + y1) / 2, (x1 - x0) / 2, (y1 - y0) / 2
    return [(cx + a * math.cos(2 * math.pi * i / n), cy + b * math.sin(2 * math.pi * i / n)) for i in range(n)]


def contornos_da_cena(seed):
    """Reconstroi camera + alvos da semente; devolve {idx: (pontos_px ou None se atras da camera)}."""
    rng = random.Random(seed)
    g.limpar()
    cam = g.Cam(rng)
    alvos, _ = g.colocar_alvos(rng, cam, {})
    bpy.context.view_layer.update()
    dg = bpy.context.evaluated_depsgraph_get()
    angs = [2 * math.pi * i / g.N_BORDA for i in range(g.N_BORDA)]
    saida = {}
    for a in alvos:
        amostra = a.amostrador(dg)
        borda = [amostra(a.R * math.cos(t), a.R * math.sin(t)) for t in angs]
        proj = [world_to_camera_view(g.scene, cam.obj, p) for p in borda]
        if any(p.z <= 0.01 for p in proj):
            saida[a.idx] = None
            continue
        saida[a.idx] = [(p.x * RES_X, (1 - p.y) * RES_Y) for p in proj]
    return saida


def main():
    t0 = time.time()
    resumo = {"imagens": 0, "poligonos": 0, "fallback_elipse": 0, "sem_alvo_no_meta": 0,
              "divergencias": [], "resolucao": [RES_X, RES_Y], "tolerancia_px": args.tolerancia}
    os.makedirs(args.out, exist_ok=True)
    with open(os.path.join(args.out, "data.yaml"), "w", encoding="utf-8") as f:
        # sem a chave "path": o Ultralytics usa a pasta do proprio data.yaml
        f.write("train: images/train\nval: images/val\nnames:\n  0: alvo\n")
    for split in args.splits.split(","):
        pasta_meta = os.path.join(args.dataset, "meta", split)
        pasta_out = os.path.join(args.out, "labels", split)
        os.makedirs(pasta_out, exist_ok=True)
        nomes = sorted(n for n in os.listdir(pasta_meta) if n.endswith(".json"))
        if args.limite:
            nomes = nomes[:args.limite]
        for k, nome in enumerate(nomes, 1):
            with open(os.path.join(pasta_meta, nome), encoding="utf-8") as f:
                meta = json.load(f)
            rotulados = [a for a in meta.get("alvos", []) if a.get("rotulado")]
            linhas = []
            if rotulados:
                contornos = contornos_da_cena(meta["seed"])
                for a in rotulados:
                    pts = contornos.get(a["idx"])
                    bb = a["bbox_amodal_px"]
                    ok, rec = False, None
                    if pts is not None:
                        xs, ys = [p[0] for p in pts], [p[1] for p in pts]
                        rec = [min(xs), min(ys), max(xs), max(ys)]
                        ok = max(abs(r - m) for r, m in zip(rec, bb)) <= args.tolerancia
                    if not ok:
                        resumo["fallback_elipse"] += 1
                        if len(resumo["divergencias"]) < 50:
                            resumo["divergencias"].append({"arquivo": meta["arquivo"], "idx": a["idx"],
                                                           "meta": bb, "reconstruida": rec})
                        pts = elipse(bb)
                    poly = clipar(pts, RES_X, RES_Y)
                    if len(poly) < 3:
                        continue
                    coords = " ".join(f"{min(max(x / RES_X, 0), 1):.5f} {min(max(y / RES_Y, 0), 1):.5f}"
                                      for x, y in poly)
                    linhas.append("0 " + coords)
            else:
                resumo["sem_alvo_no_meta"] += 1
            with open(os.path.join(pasta_out, nome[:-5] + ".txt"), "w") as f:
                f.write("\n".join(linhas) + ("\n" if linhas else ""))
            resumo["imagens"] += 1
            resumo["poligonos"] += len(linhas)
            if k % 100 == 0 or k == len(nomes):
                dt = time.time() - t0
                print(f"[{split} {k}/{len(nomes)}] poligonos={resumo['poligonos']} "
                      f"fallback={resumo['fallback_elipse']} {dt / resumo['imagens']:.2f}s/img", flush=True)
    resumo["tempo_s"] = round(time.time() - t0, 1)
    with open(os.path.join(args.out, "labels_seg_resumo.json"), "w", encoding="utf-8") as f:
        json.dump(resumo, f, indent=1, ensure_ascii=False)
    print("RESUMO:", {k: v for k, v in resumo.items() if k != "divergencias"}, flush=True)


main()
