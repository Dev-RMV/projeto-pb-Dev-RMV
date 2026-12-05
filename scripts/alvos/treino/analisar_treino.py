# Graficos de analise do treino e da rede treinada.
# Uso: python scripts/alvos/treino/analisar_treino.py [pasta_do_treino]
#      (sem argumento, usa o treino mais recente em scripts/alvos/treino/runs)
# Saida: <pasta_do_treino>\analise\  (PNGs numerados, video anotado e resumo.json)
import csv
import json
import sys
from collections import defaultdict
from pathlib import Path

import cv2
import matplotlib
import numpy as np

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

AQUI = Path(__file__).resolve().parent
RAIZ = AQUI.parent                      # scripts/alvos
REPO = RAIZ.parent.parent               # raiz do repositorio
DATASET = REPO / "datasets" / "alvos"
VIDEO = RAIZ / "video"                  # gabarito do video de teste (gabarito/gt_mot.txt e gabarito.json)
MIDIA = REPO / "ros2_ws" / "midia"      # onde o alvos_dv20.mp4 esta versionado


def achar_video(nome):
    """O video montado em scripts/alvos/video tem prioridade; senao, a copia versionada em ros2_ws/midia."""
    for pasta in (VIDEO, MIDIA):
        if (pasta / nome).exists():
            return pasta / nome
    return None
C_TR, C_VA, C_OK, C_ERR = "#1f77b4", "#ff7f0e", "#2ca02c", "#d62728"
plt.rcParams.update({"figure.dpi": 110, "axes.grid": True, "grid.alpha": 0.3, "font.size": 10})


# ------------------------------------------------------------------ utilidades
def achar_treino():
    if len(sys.argv) > 1:
        return Path(sys.argv[1])
    runs = sorted((AQUI / "runs").glob("*/results.csv"), key=lambda p: p.stat().st_mtime)
    if not runs:
        raise SystemExit("Nenhum treino encontrado em treino\\runs")
    return runs[-1].parent


def iou(a, b):
    ix = max(0.0, min(a[2], b[2]) - max(a[0], b[0]))
    iy = max(0.0, min(a[3], b[3]) - max(a[1], b[1]))
    inter = ix * iy
    return inter / ((a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter + 1e-9)


def casar(preds, gts, ignorar=(), negativos=(), limiar=0.5, status=None):
    """preds: [(x0,y0,x1,y1,conf)]; gts: [bbox]. Casamento guloso por confianca, IoU >= 0.5.
    Devolve: indice do pred casado com cada GT (ou None), numero de FP e de FP em folhas negativas.
    Deteccoes sobre alvos presentes mas nao rotulados (muito escondidos) sao ignoradas.
    Se `status` for uma lista, recebe o tipo de cada pred: tp, ignorado, localizacao (encosta num alvo
    rotulado mas com IoU < 0,5: caixa imprecisa ou duplicada), negativa (folha negativa) ou fundo."""
    ordem = sorted(range(len(preds)), key=lambda i: -preds[i][4])
    casado = [None] * len(gts)
    tipo = ["fundo"] * len(preds)
    fp = fp_neg = 0
    for i in ordem:
        p = preds[i]
        melhor, mj = limiar, None
        for j, g in enumerate(gts):
            if casado[j] is None:
                v = iou(p, g)
                if v >= melhor:
                    melhor, mj = v, j
        if mj is not None:
            casado[mj] = i
            tipo[i] = "tp"
            continue
        if any(iou(p, g) >= limiar for g in ignorar):
            tipo[i] = "ignorado"
            continue
        cx, cy = (p[0] + p[2]) / 2, (p[1] + p[3]) / 2
        if any(n[0] - 0.25 * (n[2] - n[0]) <= cx <= n[2] + 0.25 * (n[2] - n[0]) and
               n[1] - 0.25 * (n[3] - n[1]) <= cy <= n[3] + 0.25 * (n[3] - n[1]) for n in negativos):
            fp_neg += 1
            tipo[i] = "negativa"
        elif any(iou(p, g) >= 0.1 for g in list(gts) + list(ignorar)):
            tipo[i] = "localizacao"
        fp += 1
    if status is not None:
        status[:] = tipo
    return casado, fp, fp_neg


def salvar(fig, pasta, nome):
    fig.tight_layout()
    fig.savefig(pasta / nome)
    plt.close(fig)
    print("  ", nome)


# ------------------------------------------------------------------ 1-3) curvas do treino
def curvas(pasta, saida, resumo):
    with open(pasta / "results.csv", newline="") as f:
        linhas = list(csv.DictReader(f))
    chaves = {k.strip(): k for k in linhas[0]}

    def col(nome):
        return np.array([float(l[chaves[nome]]) for l in linhas])

    ep = col("epoch")
    m5095 = col("metrics/mAP50-95(B)")
    melhor = int(np.argmax(m5095))
    ep_m = ep[melhor]
    resumo["epocas_treinadas"] = int(ep[-1])
    resumo["melhor_epoca"] = int(ep_m)
    resumo["validacao_melhor_epoca"] = {k: round(float(col(f"metrics/{k}(B)")[melhor]), 4)
                                        for k in ("precision", "recall", "mAP50", "mAP50-95")}

    # 1) convergencia treino x validacao
    perdas = [("box_loss", "Perda de caixa (box)"), ("cls_loss", "Perda de classificacao (cls)"),
              ("dfl_loss", "Perda de borda (dfl)")]
    fig, axs = plt.subplots(2, 2, figsize=(13, 8.5))
    tot_tr, tot_va = 0, 0
    for ax, (k, titulo) in zip(axs.flat, perdas):
        tr, va = col(f"train/{k}"), col(f"val/{k}")
        tot_tr, tot_va = tot_tr + tr, tot_va + va
        ax.plot(ep, tr, color=C_TR, lw=2, label="treino")
        ax.plot(ep, va, color=C_VA, lw=2, label="validacao")
        ax.axvline(ep_m, color="gray", ls=":", label=f"melhor epoca ({int(ep_m)})")
        ax.set_title(titulo); ax.set_xlabel("epoca"); ax.legend()
    ax = axs.flat[3]
    ax.plot(ep, tot_tr, color=C_TR, lw=2.5, label="treino")
    ax.plot(ep, tot_va, color=C_VA, lw=2.5, label="validacao")
    ax.fill_between(ep, tot_tr, tot_va, color="gray", alpha=0.15, label="diferenca")
    ax.axvline(ep_m, color="gray", ls=":")
    ax.set_title("Perda total (box + cls + dfl)"); ax.set_xlabel("epoca"); ax.legend()
    fig.suptitle("Convergencia: treino x validacao por epoca\n(o treino usa augmentations e a degradacao DV20; "
                 "a validacao usa as imagens limpas)", fontsize=12)
    salvar(fig, saida, "01_convergencia_treino_validacao.png")

    # 2) metricas por epoca
    fig, axs = plt.subplots(2, 3, figsize=(15, 8))
    for ax, (k, titulo) in zip(axs.flat, [("precision", "Precisao"), ("recall", "Recall"),
                                          ("mAP50", "mAP50"), ("mAP50-95", "mAP50-95")]):
        y = col(f"metrics/{k}(B)")
        ax.plot(ep, y, color=C_VA, lw=2)
        ax.axvline(ep_m, color="gray", ls=":")
        ax.scatter([ep_m], [y[melhor]], color="k", zorder=5)
        ax.annotate(f"{y[melhor]:.3f}", (ep_m, y[melhor]), textcoords="offset points", xytext=(6, -14))
        ax.set_title(f"{titulo} (validacao)"); ax.set_xlabel("epoca"); ax.set_ylim(0, 1.02)
    ax = axs.flat[4]
    for g in ("pg0", "pg1", "pg2"):
        if f"lr/{g}" in chaves:
            ax.plot(ep, col(f"lr/{g}"), label=g)
    ax.set_title("Taxa de aprendizado"); ax.set_xlabel("epoca"); ax.legend()
    ax = axs.flat[5]
    if "time" in chaves:
        t = col("time")
        ax.bar(ep, np.diff(np.concatenate([[0], t])), color="#888")
        ax.set_title(f"Tempo por epoca (total {t[-1] / 60:.0f} min)"); ax.set_xlabel("epoca"); ax.set_ylabel("s")
        resumo["tempo_total_min"] = round(float(t[-1]) / 60, 1)
    fig.suptitle("Metricas de validacao por epoca", fontsize=12)
    salvar(fig, saida, "02_metricas_por_epoca.png")

    # 3) lacuna de generalizacao
    fig, ax = plt.subplots(figsize=(10, 4.5))
    gap = tot_va - tot_tr
    ax.plot(ep, gap, color="k", lw=2)
    ax.axhline(0, color="gray", lw=1)
    ax.fill_between(ep, 0, gap, where=gap > 0, color=C_ERR, alpha=0.2, label="validacao pior que treino")
    ax.fill_between(ep, 0, gap, where=gap <= 0, color=C_OK, alpha=0.2, label="validacao melhor que treino")
    ax.set_title("Lacuna de generalizacao (perda total de validacao - perda total de treino)\n"
                 "subindo ao longo das epocas = sinal de overfitting")
    ax.set_xlabel("epoca"); ax.legend()
    salvar(fig, saida, "03_lacuna_generalizacao.png")


# ------------------------------------------------------------------ 4-6, 8) avaliacao na validacao
def avaliar_validacao(modelo, saida, resumo):
    metas = [json.load(open(p, encoding="utf-8")) for p in sorted((DATASET / "meta" / "val").glob("*.json"))]
    caminhos = [str(DATASET / "images" / "val" / m["arquivo"]) for m in metas]
    registros = []
    for m, r in zip(metas, modelo.predict(caminhos, imgsz=640, conf=0.05, device=0, stream=True, verbose=False)):
        preds = [(*b, c) for b, c in zip(r.boxes.xyxy.cpu().numpy().tolist(), r.boxes.conf.cpu().numpy().tolist())]
        gts = [a for a in m["alvos"] if a["rotulado"]]
        ign = [a["bbox_px"] for a in m["alvos"] if not a["rotulado"] and not a["negativo"] and "bbox_px" in a]
        neg = [a["bbox_px"] for a in m["alvos"] if a["negativo"] and "bbox_px" in a]
        registros.append({"arquivo": m["arquivo"], "preds": preds, "gts": gts, "ign": ign, "neg": neg})

    # limiar de confianca: varre e escolhe o de maior F1
    limiares = np.round(np.arange(0.05, 0.96, 0.01), 2)
    P, R, F = [], [], []
    for t in limiares:
        tp = fp = n_gt = 0
        for reg in registros:
            ps = [p for p in reg["preds"] if p[4] >= t]
            cas, f, _ = casar(ps, [g["bbox_px"] for g in reg["gts"]], reg["ign"], reg["neg"])
            tp += sum(c is not None for c in cas); fp += f; n_gt += len(reg["gts"])
        p = tp / max(tp + fp, 1); rr = tp / max(n_gt, 1)
        P.append(p); R.append(rr); F.append(2 * p * rr / max(p + rr, 1e-9))
    i_op = int(np.argmax(F))
    t_op = float(limiares[i_op])
    resumo["limiar_operacao"] = t_op
    resumo["validacao_no_limiar"] = {"precisao": round(P[i_op], 4), "recall": round(R[i_op], 4), "F1": round(F[i_op], 4)}
    i50 = int(np.where(limiares == 0.5)[0][0])
    resumo["validacao_conf_0.5"] = {"precisao": round(P[i50], 4), "recall": round(R[i50], 4), "F1": round(F[i50], 4)}

    # casamento no limiar escolhido: por alvo
    alvos, conf_tp, conf_fp, erros = [], [], [], []
    fp_total = fp_neg_total = 0
    tipos_fp = defaultdict(int)
    for reg in registros:
        ps = [p for p in reg["preds"] if p[4] >= t_op]
        st = []
        cas, f, fn = casar(ps, [g["bbox_px"] for g in reg["gts"]], reg["ign"], reg["neg"], status=st)
        fp_total += f; fp_neg_total += fn
        for p, s in zip(ps, st):
            if s == "tp":
                conf_tp.append(p[4])
            elif s != "ignorado":
                conf_fp.append(p[4])
                tipos_fp[s] += 1
                erros.append(("FP " + s, reg["arquivo"], p[:4], f"conf {p[4]:.2f}"))
        for g, c in zip(reg["gts"], cas):
            item = {"g": g, "ok": c is not None}
            if c is not None:
                p = ps[c]
                item["centro_pred"] = ((p[0] + p[2]) / 2, (p[1] + p[3]) / 2)
            else:
                erros.append(("PERDIDO", reg["arquivo"], g["bbox_px"], f"{g['corte']}, {g['montagem']}, vis {g['visivel']:.0%}"))
            alvos.append(item)
    resumo["validacao_falsos_positivos"] = {"total": fp_total, "por_tipo": dict(tipos_fp)}

    # 4) recall por categoria
    def faixa(v, cortes, nomes):
        for c, n in zip(cortes, nomes):
            if v < c:
                return n
        return nomes[-1]

    cats = [
        ("Largura do alvo na imagem (px)", lambda g: faixa(g["bbox_px"][2] - g["bbox_px"][0], [16, 32, 64, 128, 256, 1e9],
                                                          ["<16", "16-32", "32-64", "64-128", "128-256", ">=256"])),
        ("Recorte do papel", lambda g: g["corte"]),
        ("Montagem", lambda g: g["montagem"]),
        ("Inclinacao do alvo (graus)", lambda g: faixa(g["inclinacao_graus"], [30, 50, 65, 91], ["0-30", "30-50", "50-65", "65-90"])),
        ("Fracao visivel", lambda g: faixa(g["visivel"], [0.5, 0.8, 1.01], ["30-50%", "50-80%", "80-100%"])),
        ("Variante da arte", lambda g: g["variante"]),
    ]
    fig, axs = plt.subplots(2, 3, figsize=(16, 9))
    resumo["recall_por_categoria"] = {}
    for ax, (titulo, fn) in zip(axs.flat, cats):
        grupos = defaultdict(lambda: [0, 0])
        for a in alvos:
            k = fn(a["g"]); grupos[k][0] += a["ok"]; grupos[k][1] += 1
        nomes = list(grupos.keys())
        if titulo.startswith(("Largura", "Inclinacao", "Fracao")):
            ordem = {"<16": 0, "16-32": 1, "32-64": 2, "64-128": 3, "128-256": 4, ">=256": 5, "0-30": 0, "30-50": 1,
                     "50-65": 2, "65-90": 3, "30-50%": 0, "50-80%": 1, "80-100%": 2}
            nomes.sort(key=lambda n: ordem.get(n, 99))
        rec = [grupos[n][0] / grupos[n][1] for n in nomes]
        barras = ax.bar(nomes, rec, color=[C_OK if r >= 0.9 else ("#e6a100" if r >= 0.7 else C_ERR) for r in rec])
        for b, n in zip(barras, nomes):
            ax.text(b.get_x() + b.get_width() / 2, b.get_height() + 0.01, f"{b.get_height():.0%}\n(n={grupos[n][1]})",
                    ha="center", va="bottom", fontsize=8)
        ax.set_ylim(0, 1.18); ax.set_title(titulo); ax.set_ylabel("recall")
        ax.tick_params(axis="x", rotation=20)
        resumo["recall_por_categoria"][titulo] = {n: {"recall": round(grupos[n][0] / grupos[n][1], 3), "n": grupos[n][1]} for n in nomes}
    fig.suptitle(f"Recall na validacao por categoria (limiar de confianca {t_op:.2f}, IoU >= 0,5)\n"
                 "verde >= 90%, amarelo >= 70%, vermelho < 70%", fontsize=12)
    salvar(fig, saida, "04_recall_por_categoria.png")

    # 5) erro de mira
    ok = [a for a in alvos if a["ok"] and a["g"]["no_quadro"] >= 0.999]
    e_pred = np.array([np.hypot(a["centro_pred"][0] - a["g"]["centro_real_px"][0],
                                a["centro_pred"][1] - a["g"]["centro_real_px"][1]) for a in ok])
    e_box = np.array([np.hypot(a["g"]["centro_bbox_px"][0] - a["g"]["centro_real_px"][0],
                               a["g"]["centro_bbox_px"][1] - a["g"]["centro_real_px"][1]) for a in ok])
    larg = np.array([a["g"]["bbox_px"][2] - a["g"]["bbox_px"][0] for a in ok])
    dist = np.array([a["g"]["distancia_m"] for a in ok])
    fig, axs = plt.subplots(1, 3, figsize=(16, 4.8))
    ax = axs[0]
    for e, cor, rot in ((e_pred, C_VA, "centro da caixa PREVISTA"), (e_box, C_TR, "centro da caixa IDEAL (limite da perspectiva)")):
        s = np.sort(e); ax.plot(s, np.arange(1, len(s) + 1) / len(s), color=cor, lw=2, label=rot)
    ax.set_xscale("log"); ax.set_xlabel("erro ate o centro real do alvo (px, imagem 1280x720)")
    ax.set_ylabel("fracao dos alvos"); ax.set_title("Distribuicao acumulada do erro de mira"); ax.legend(fontsize=8)
    ax = axs[1]
    ax.scatter(larg, 100 * e_pred / larg, s=8, alpha=0.5, color=C_VA)
    ax.set_xscale("log"); ax.set_xlabel("largura do alvo na imagem (px)"); ax.set_ylabel("erro (% da largura do alvo)")
    ax.set_title("Erro relativo x tamanho do alvo"); ax.set_ylim(0, max(10, np.percentile(100 * e_pred / larg, 98)))
    ax = axs[2]
    faixas = [(0, 1), (1, 2), (2, 4), (4, 8), (8, 30)]
    med = [np.median(e_pred[(dist >= a) & (dist < b)]) if np.any((dist >= a) & (dist < b)) else np.nan for a, b in faixas]
    p90 = [np.percentile(e_pred[(dist >= a) & (dist < b)], 90) if np.any((dist >= a) & (dist < b)) else np.nan for a, b in faixas]
    rot = [f"{a}-{b} m" for a, b in faixas]
    ax.bar(rot, p90, color="#f5c39a", label="90% dos alvos abaixo de")
    ax.bar(rot, med, color=C_VA, label="mediana")
    ax.set_ylabel("erro (px)"); ax.set_title("Erro de mira por distancia"); ax.legend()
    fig.suptitle("Erro de mira: centro da caixa prevista x centro REAL do alvo (alvos inteiros no quadro)", fontsize=12)
    salvar(fig, saida, "05_erro_de_mira.png")
    resumo["erro_mira_px"] = {"mediana": round(float(np.median(e_pred)), 2), "p90": round(float(np.percentile(e_pred, 90)), 2),
                              "mediana_pct_largura": round(float(np.median(100 * e_pred / larg)), 2),
                              "limite_perspectiva_mediana": round(float(np.median(e_box)), 2), "n": int(len(e_pred))}

    # 6) limiar de confianca
    fig, axs = plt.subplots(1, 2, figsize=(14, 4.8))
    ax = axs[0]
    ax.plot(limiares, P, label="precisao", lw=2); ax.plot(limiares, R, label="recall", lw=2)
    ax.plot(limiares, F, label="F1", lw=2, color="k")
    ax.axvline(t_op, color="gray", ls=":", label=f"maior F1: {t_op:.2f}")
    ax.set_xlabel("limiar de confianca"); ax.set_ylim(0, 1.02); ax.legend(); ax.set_title("Precisao, recall e F1 x limiar")
    ax = axs[1]
    bins = np.linspace(0.05, 1, 40)
    ax.hist(conf_tp, bins=bins, color=C_OK, alpha=0.7, label=f"acertos (n={len(conf_tp)})")
    ax.hist(conf_fp, bins=bins, color=C_ERR, alpha=0.7, label=f"falsos positivos (n={len(conf_fp)})")
    ax.set_yscale("log"); ax.set_xlabel("confianca"); ax.legend(); ax.set_title(f"Confianca das deteccoes (limiar {t_op:.2f})")
    salvar(fig, saida, "06_limiar_de_confianca.png")

    # 8) mosaico de erros
    perdidos = [e for e in erros if e[0] == "PERDIDO"][:12]
    fps = sorted([e for e in erros if e[0].startswith("FP")], key=lambda e: -float(e[3].split()[-1]))[:12]
    tiles = []
    for tipo, arq, b, txt in perdidos + fps:
        img = cv2.imread(str(DATASET / "images" / "val" / arq))
        w, h = b[2] - b[0], b[3] - b[1]
        m = max(w, h) * 0.6 + 20
        x0, y0 = int(max(0, b[0] - m)), int(max(0, b[1] - m))
        x1, y1 = int(min(img.shape[1], b[2] + m)), int(min(img.shape[0], b[3] + m))
        cor = (40, 40, 220) if tipo == "PERDIDO" else (0, 160, 255)
        cv2.rectangle(img, (int(b[0]), int(b[1])), (int(b[2]), int(b[3])), cor, 2)
        t = cv2.resize(img[y0:y1, x0:x1], (240, 240))
        cv2.rectangle(t, (0, 0), (239, 34), (0, 0, 0), -1)
        cv2.putText(t, tipo, (4, 13), cv2.FONT_HERSHEY_SIMPLEX, 0.45, cor, 1, cv2.LINE_AA)
        cv2.putText(t, txt[:34], (4, 29), cv2.FONT_HERSHEY_SIMPLEX, 0.38, (255, 255, 255), 1, cv2.LINE_AA)
        tiles.append(t)
    if tiles:
        while len(tiles) % 6:
            tiles.append(np.zeros((240, 240, 3), np.uint8))
        grade = np.vstack([np.hstack(tiles[i:i + 6]) for i in range(0, len(tiles), 6)])
        cv2.imwrite(str(saida / "08_exemplos_de_erros.jpg"), grade, [cv2.IMWRITE_JPEG_QUALITY, 90])
        print("   08_exemplos_de_erros.jpg")
    return t_op


# ------------------------------------------------------------------ 7) video de teste
def avaliar_video(modelo, t_op, saida, resumo):
    gt = defaultdict(list)
    for linha in open(VIDEO / "gabarito" / "gt_mot.txt"):
        if linha.strip():
            f, i, x, y, w, h, _, _, vis = linha.split(",")
            gt[int(f)].append((int(i), float(x), float(y), float(x) + float(w), float(y) + float(h), float(vis)))
    gab = json.load(open(VIDEO / "gabarito" / "gabarito.json", encoding="utf-8"))
    centros = {int(f): {d["id"]: d["centro_real_px"] for d in lst} for f, lst in gab["por_quadro"].items()}
    resultado = {}
    for nome in ("alvos_dv20.mp4", "alvos_limpo.mp4"):
        caminho = achar_video(nome)
        if caminho is None:               # o alvos_limpo.mp4 so existe depois de montar_videos.py
            continue
        cap = cv2.VideoCapture(str(caminho))
        anotado = None
        if nome == "alvos_dv20.mp4":
            w, h = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)), int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
            anotado = cv2.VideoWriter(str(saida / "video_dv20_com_deteccoes.mp4"), cv2.VideoWriter_fourcc(*"mp4v"), 30, (w, h))
        linha_tempo = defaultdict(dict)                 # id -> quadro -> True/False
        fps_quadro, erros_centro = [], []
        f = 0
        while True:
            ok, frame = cap.read()
            if not ok:
                break
            f += 1
            r = modelo.predict(frame, imgsz=640, conf=t_op, device=0, verbose=False)[0]
            preds = [(*b, c) for b, c in zip(r.boxes.xyxy.cpu().numpy().tolist(), r.boxes.conf.cpu().numpy().tolist())]
            obrig = [g for g in gt.get(f, []) if g[5] >= 0.3 and g[3] - g[1] >= 5 and g[4] - g[2] >= 5]
            ign = [g[1:5] for g in gt.get(f, []) if g not in obrig]
            cas, nfp, _ = casar(preds, [g[1:5] for g in obrig], ign)
            fps_quadro.append(nfp)
            for g, c in zip(obrig, cas):
                linha_tempo[g[0]][f] = c is not None
                if c is not None and g[1] > 0 and g[3] < 1280 and g[2] > 0 and g[4] < 720:
                    p = preds[c]
                    cr = centros[f][g[0]]
                    erros_centro.append(np.hypot((p[0] + p[2]) / 2 - cr[0], (p[1] + p[3]) / 2 - cr[1]))
            if anotado is not None:
                for g in gt.get(f, []):
                    cv2.rectangle(frame, (int(g[1]), int(g[2])), (int(g[3]), int(g[4])), (255, 255, 255), 1)
                for p in preds:
                    cv2.rectangle(frame, (int(p[0]), int(p[1])), (int(p[2]), int(p[3])), (60, 220, 60), 2)
                    cv2.putText(frame, f"alvo {p[4]:.2f}", (int(p[0]), max(14, int(p[1]) - 5)),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (60, 220, 60), 1, cv2.LINE_AA)
                    cx, cy = int((p[0] + p[2]) / 2), int((p[1] + p[3]) / 2)
                    cv2.drawMarker(frame, (cx, cy), (0, 0, 255), cv2.MARKER_CROSS, 12, 2)
                cv2.putText(frame, f"t={(f - 1) / 30:.1f}s  verde = rede, branco = gabarito", (10, 24),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2, cv2.LINE_AA)
                anotado.write(frame)
        cap.release()
        if anotado is not None:
            anotado.release()
        tot = sum(len(v) for v in linha_tempo.values())
        det = sum(sum(v.values()) for v in linha_tempo.values())
        resultado[nome] = {
            "recall": round(det / max(tot, 1), 4),
            "falsos_positivos_por_quadro": round(float(np.mean(fps_quadro)), 3),
            "recall_por_alvo": {i: round(sum(v.values()) / len(v), 3) for i, v in sorted(linha_tempo.items())},
            "erro_mira_mediana_px": round(float(np.median(erros_centro)), 2) if erros_centro else None,
            "linha_tempo": linha_tempo, "fps": fps_quadro, "quadros": f,
        }
    resumo["video_teste"] = {k: {kk: vv for kk, vv in v.items() if kk not in ("linha_tempo", "fps", "quadros")}
                             for k, v in resultado.items()}

    # figura: linha do tempo por alvo (DV20)
    d = resultado["alvos_dv20.mp4"]
    nomes_id = {1: "fardo 1", 2: "fardo 2", 3: "fardo 3", 4: "folha A4 (caixa)", 5: "recorte (placa)"}
    fig, axs = plt.subplots(2, 1, figsize=(15, 6.5), gridspec_kw={"height_ratios": [3, 1]}, sharex=True)
    ax = axs[0]
    for k, i in enumerate(sorted(nomes_id)):
        lt = d["linha_tempo"].get(i, {})
        ok_t = [(q - 1) / 30 for q, v in lt.items() if v]
        er_t = [(q - 1) / 30 for q, v in lt.items() if not v]
        ax.scatter(ok_t, [k] * len(ok_t), marker="|", s=250, color=C_OK)
        ax.scatter(er_t, [k] * len(er_t), marker="|", s=250, color=C_ERR)
        rec = d["recall_por_alvo"].get(i)
        ax.text(24.3, k, f"{rec:.0%}" if rec is not None else "-", va="center")
    ax.set_yticks(range(len(nomes_id))); ax.set_yticklabels([nomes_id[i] for i in sorted(nomes_id)])
    ax.set_title(f"Video de teste com a 'cara' da DV20: verde = detectado, vermelho = perdido (limiar {t_op:.2f})   |   "
                 f"recall {d['recall']:.0%}  (limpo: {resultado['alvos_limpo.mp4']['recall']:.0%})")
    ax.set_xlim(0, 25.5)
    ax = axs[1]
    t = np.arange(len(d["fps"])) / 30
    ax.fill_between(t, 0, d["fps"], step="mid", color=C_ERR, alpha=0.6)
    ax.set_ylabel("falsos\npositivos"); ax.set_xlabel("tempo (s)")
    salvar(fig, saida, "07_video_teste_linha_do_tempo.png")


# ------------------------------------------------------------------ principal
def main():
    pasta = achar_treino()
    saida = pasta / "analise"
    saida.mkdir(exist_ok=True)
    print("Treino:", pasta)
    resumo = {"treino": str(pasta)}
    curvas(pasta, saida, resumo)
    pesos = pasta / "weights" / "best.pt"
    if pesos.exists():
        from ultralytics import YOLO
        modelo = YOLO(str(pesos))
        t_op = avaliar_validacao(modelo, saida, resumo)
        if achar_video("alvos_dv20.mp4") is not None:
            avaliar_video(modelo, t_op, saida, resumo)
    with open(saida / "resumo.json", "w", encoding="utf-8") as f:
        json.dump(resumo, f, indent=1, ensure_ascii=False)
    print(json.dumps(resumo, indent=1, ensure_ascii=False))


if __name__ == "__main__":
    main()
