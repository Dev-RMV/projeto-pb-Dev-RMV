# Deteccao ao vivo de alvos com a camera USB (DV20) e a rede treinada.
#
# Uso:  python scripts/alvos/camera/detectar_camera.py
#       python scripts/alvos/camera/detectar_camera.py --fonte ros2_ws/midia/alvos_dv20.mp4   (testar com um video)
# Opcoes: --camera 0  --modelo best.pt  --conf 0.57  --imgsz 640  --diametro-cm 19  --hfov 70
#
# Teclas:  ESC sair | S salvar foto (crua + anotada) | G gravar video cru (liga/desliga)
#          T rastreador com IDs (liga/desliga) | + / - limiar de confianca
import argparse
import json
import math
import threading
import time
from pathlib import Path

import cv2

AQUI = Path(__file__).resolve().parent
RAIZ = AQUI.parent                      # scripts/alvos
REPO = RAIZ.parent.parent               # raiz do repositorio
JANELA = "Deteccao de alvos - ESC para sair"


def modelo_mais_recente():
    pesos = sorted((RAIZ / "treino" / "runs").glob("*/weights/best.pt"), key=lambda p: p.stat().st_mtime)
    if pesos:
        return str(pesos[-1])
    # sem treino novo: o detector versionado no pacote (YOLOv8s 640, TP2)
    padrao = REPO / "ros2_ws" / "src" / "projeto_bloco" / "modelos" / "alvo_yolov8s_640.pt"
    if not padrao.exists():
        raise SystemExit("Nenhum modelo em scripts/alvos/treino/runs nem em " + str(padrao))
    return str(padrao)


class CameraThread:
    """Le a camera numa thread e guarda so o quadro mais recente (sem acumular atraso)."""

    def __init__(self, indice, largura, altura, fps):
        self.cap = cv2.VideoCapture(indice, cv2.CAP_DSHOW)
        self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, largura)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, altura)
        self.cap.set(cv2.CAP_PROP_FPS, fps)
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        if not self.cap.isOpened():
            raise SystemExit(f"Nao consegui abrir a camera {indice} (em uso por outro programa?)")
        self.quadro, self.n, self.rodando = None, 0, True
        self.trava = threading.Lock()
        self.t_ultimo, self.fps_camera = time.time(), 0.0
        threading.Thread(target=self._ler, daemon=True).start()

    def _ler(self):
        while self.rodando:
            ok, f = self.cap.read()
            if not ok:
                time.sleep(0.01)
                continue
            agora = time.time()
            self.fps_camera = 0.9 * self.fps_camera + 0.1 / max(agora - self.t_ultimo, 1e-3)
            self.t_ultimo = agora
            with self.trava:
                self.quadro, self.n = f, self.n + 1

    def ler(self, ultimo_n):
        """Espera um quadro mais novo que `ultimo_n`."""
        t0 = time.time()
        while time.time() - t0 < 2.0:
            with self.trava:
                if self.quadro is not None and self.n != ultimo_n:
                    return self.quadro.copy(), self.n
            time.sleep(0.001)
        return None, ultimo_n

    def fechar(self):
        self.rodando = False
        time.sleep(0.05)
        self.cap.release()


class ArquivoVideo:
    def __init__(self, caminho):
        self.cap = cv2.VideoCapture(caminho)
        if not self.cap.isOpened():
            raise SystemExit(f"Nao consegui abrir {caminho}")
        self.fps_camera = self.cap.get(cv2.CAP_PROP_FPS) or 30.0
        self.n = 0

    def ler(self, _):
        ok, f = self.cap.read()
        if not ok:                                   # recomeca o video
            self.cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
            ok, f = self.cap.read()
        self.n += 1
        return (f if ok else None), self.n

    def fechar(self):
        self.cap.release()


def texto(img, s, org, escala=0.55, cor=(255, 255, 255), esp=1):
    """Texto com contorno preto (mesma espessura, deslocado: espessura maior desalinha as letras)."""
    x, y = org
    for dx, dy in ((-1, 0), (1, 0), (0, -1), (0, 1), (1, 1)):
        cv2.putText(img, s, (x + dx, y + dy), cv2.FONT_HERSHEY_SIMPLEX, escala, (0, 0, 0), esp, cv2.LINE_AA)
    cv2.putText(img, s, org, cv2.FONT_HERSHEY_SIMPLEX, escala, cor, esp, cv2.LINE_AA)


def cor_conf(c):
    """Verde (alta confianca) -> amarelo -> laranja (perto do limiar). BGR."""
    if c >= 0.85:
        return (60, 220, 60)
    if c >= 0.7:
        return (0, 220, 255)
    return (0, 140, 255)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--camera", type=int, default=0)
    ap.add_argument("--fonte", default=None, help="arquivo de video no lugar da camera")
    ap.add_argument("--modelo", default=None, help="padrao: best.pt do treino mais recente")
    ap.add_argument("--conf", type=float, default=0.57, help="limiar de confianca (0.57 = maior F1 na validacao)")
    ap.add_argument("--imgsz", type=int, default=640)
    ap.add_argument("--largura", type=int, default=1280)
    ap.add_argument("--altura", type=int, default=720)
    ap.add_argument("--diametro-cm", type=float, default=19.0, help="diametro real do alvo (para estimar a distancia)")
    ap.add_argument("--hfov", type=float, default=70.0, help="campo de visao horizontal da camera (graus)")
    ap.add_argument("--rastrear", action="store_true", help="comeca com o rastreador (IDs) ligado")
    ap.add_argument("--teste", type=int, default=0, help="processa N quadros sem janela e salva o ultimo (diagnostico)")
    args = ap.parse_args()

    import torch
    from ultralytics import YOLO

    caminho_modelo = args.modelo or modelo_mais_recente()
    dispositivo = 0 if torch.cuda.is_available() else "cpu"
    print("Modelo:", caminho_modelo, "| dispositivo:", "GPU " + torch.cuda.get_device_name(0) if dispositivo == 0 else "CPU")
    modelo = YOLO(caminho_modelo)

    fonte = ArquivoVideo(args.fonte) if args.fonte else CameraThread(args.camera, args.largura, args.altura, 30)
    pasta_cap = AQUI / "capturas"
    conf = args.conf
    rastrear, gravador, arq_gravacao = args.rastrear, None, None
    fps_ema, ms_ema, n_ult = 0.0, 0.0, -1
    t_ant = time.time()
    if not args.teste:
        cv2.namedWindow(JANELA, cv2.WINDOW_NORMAL)
        cv2.resizeWindow(JANELA, args.largura, args.altura)

    k = 0
    try:
        while True:
            quadro, n_ult = fonte.ler(n_ult)
            if quadro is None:
                print("Sem imagem da camera.")
                break
            cru = quadro
            H, W = quadro.shape[:2]
            f_px = (W / 2) / math.tan(math.radians(args.hfov / 2))

            t0 = time.perf_counter()
            if rastrear:
                r = modelo.track(quadro, persist=True, tracker="bytetrack.yaml", conf=conf, imgsz=args.imgsz,
                                 device=dispositivo, verbose=False)[0]
            else:
                r = modelo.predict(quadro, conf=conf, imgsz=args.imgsz, device=dispositivo, verbose=False)[0]
            ms = (time.perf_counter() - t0) * 1000
            caixas = r.boxes.xyxy.cpu().numpy().tolist()
            confs = r.boxes.conf.cpu().numpy().tolist()
            ids = r.boxes.id.int().cpu().tolist() if (rastrear and r.boxes.id is not None) else [None] * len(caixas)

            vis = quadro.copy()
            # mira do robo: cruz no centro da imagem
            cv2.drawMarker(vis, (W // 2, H // 2), (200, 200, 200), cv2.MARKER_CROSS, 30, 1)
            deteccoes = []
            principal = max(range(len(confs)), key=lambda i: confs[i]) if confs else None
            for i, ((x0, y0, x1, y1), c, tid) in enumerate(zip(caixas, confs, ids)):
                cor = cor_conf(c)
                cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
                diam_px = max(x1 - x0, y1 - y0)          # o eixo maior da elipse ~ diametro do alvo
                dist = f_px * (args.diametro_cm / 100) / diam_px
                esp = 3 if i == principal else 2
                cv2.rectangle(vis, (int(x0), int(y0)), (int(x1), int(y1)), cor, esp)
                cv2.drawMarker(vis, (int(cx), int(cy)), (0, 0, 255), cv2.MARKER_CROSS, 18, 2)
                rotulo = f"alvo {c * 100:.0f}%" + (f"  id {tid}" if tid is not None else "") + f"  ~{dist:.1f} m"
                (tw, th), _ = cv2.getTextSize(rotulo, cv2.FONT_HERSHEY_SIMPLEX, 0.6, 2)
                yt = int(y0) - 8 if y0 > th + 12 else int(y1) + th + 8
                cv2.rectangle(vis, (int(x0), yt - th - 6), (int(x0) + tw + 8, yt + 4), cor, -1)
                cv2.putText(vis, rotulo, (int(x0) + 4, yt), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 2, cv2.LINE_AA)
                dx, dy = cx - W / 2, cy - H / 2
                deteccoes.append({"caixa_px": [round(v, 1) for v in (x0, y0, x1, y1)], "confianca": round(c, 3),
                                  "centro_px": [round(cx, 1), round(cy, 1)], "id": tid, "distancia_m_estimada": round(dist, 2),
                                  "desvio_px": [round(dx, 1), round(dy, 1)],
                                  "desvio_graus": [round(math.degrees(math.atan(dx / f_px)), 2),
                                                   round(-math.degrees(math.atan(dy / f_px)), 2)]})
            if principal is not None:
                d = deteccoes[principal]
                cx, cy = d["centro_px"]
                cv2.line(vis, (W // 2, H // 2), (int(cx), int(cy)), (0, 0, 255), 1, cv2.LINE_AA)

            # FPS (media movel) e painel de informacoes
            agora = time.time()
            fps_ema = 0.9 * fps_ema + 0.1 / max(agora - t_ant, 1e-3) if fps_ema else 1 / max(agora - t_ant, 1e-3)
            ms_ema = 0.9 * ms_ema + 0.1 * ms if ms_ema else ms
            t_ant = agora
            ov = vis.copy()
            cv2.rectangle(ov, (0, 0), (W, 86), (0, 0, 0), -1)
            cv2.rectangle(ov, (0, H - 28), (W, H), (0, 0, 0), -1)
            vis = cv2.addWeighted(ov, 0.45, vis, 0.55, 0)
            texto(vis, f"FPS {fps_ema:4.1f}  (camera {fonte.fps_camera:4.1f})   inferencia {ms_ema:4.1f} ms   "
                       f"{'GPU' if dispositivo == 0 else 'CPU'}   {W}x{H}", (10, 22))
            texto(vis, f"limiar {conf * 100:.0f}%   alvos: {len(caixas)}   rastreador: {'LIGADO' if rastrear else 'desligado'}", (10, 46))
            if principal is not None:
                d = deteccoes[principal]
                texto(vis, f"principal: {d['confianca'] * 100:.0f}%  ~{d['distancia_m_estimada']:.1f} m   desvio "
                           f"x {d['desvio_px'][0]:+.0f} px ({d['desvio_graus'][0]:+.1f} graus)  "
                           f"y {d['desvio_px'][1]:+.0f} px ({d['desvio_graus'][1]:+.1f} graus)", (10, 70), cor=(120, 255, 120))
            else:
                texto(vis, "nenhum alvo", (10, 70), cor=(160, 160, 160))
            texto(vis, f"ESC sair | S foto | G gravar | T rastreador | +/- limiar      "
                       f"distancia estimada p/ alvo de {args.diametro_cm:.0f} cm e FOV {args.hfov:.0f} graus",
                  (10, H - 9), escala=0.45, cor=(200, 200, 200))
            if gravador is not None:
                gravador.write(cru)
                cv2.circle(vis, (W - 24, 24), 9, (0, 0, 255), -1)
                texto(vis, "REC", (W - 70, 30), cor=(0, 0, 255))

            k += 1
            if args.teste:
                if k >= args.teste:
                    pasta_cap.mkdir(exist_ok=True)
                    cv2.imwrite(str(pasta_cap / "teste_deteccao.jpg"), vis)
                    print(f"TESTE: {k} quadros, FPS {fps_ema:.1f}, inferencia {ms_ema:.1f} ms, alvos no ultimo quadro: {len(caixas)}")
                    print("salvo", pasta_cap / "teste_deteccao.jpg")
                    break
                continue

            cv2.imshow(JANELA, vis)
            espera = 1 if not args.fonte else max(1, int(1000 / fonte.fps_camera - ms))
            tecla = cv2.waitKey(espera) & 0xFF
            if tecla == 27 or cv2.getWindowProperty(JANELA, cv2.WND_PROP_VISIBLE) < 1:
                break
            if tecla in (ord("+"), ord("=")):
                conf = min(0.95, conf + 0.05)
            elif tecla in (ord("-"), ord("_")):
                conf = max(0.05, conf - 0.05)
            elif tecla in (ord("t"), ord("T")):
                rastrear = not rastrear
            elif tecla in (ord("s"), ord("S")):
                pasta_cap.mkdir(exist_ok=True)
                base = pasta_cap / time.strftime("foto_%Y%m%d_%H%M%S")
                cv2.imwrite(str(base) + "_crua.png", cru)
                cv2.imwrite(str(base) + "_anotada.jpg", vis)
                with open(str(base) + ".json", "w", encoding="utf-8") as fh:
                    json.dump({"limiar": conf, "deteccoes": deteccoes}, fh, indent=1)
                print("foto salva:", base)
            elif tecla in (ord("g"), ord("G")):
                if gravador is None:
                    pasta_cap.mkdir(exist_ok=True)
                    arq_gravacao = pasta_cap / time.strftime("video_%Y%m%d_%H%M%S.avi")
                    gravador = cv2.VideoWriter(str(arq_gravacao), cv2.VideoWriter_fourcc(*"MJPG"), 30, (W, H))
                    print("gravando video cru em", arq_gravacao)
                else:
                    gravador.release()
                    gravador = None
                    print("gravacao encerrada:", arq_gravacao)
    finally:
        if gravador is not None:
            gravador.release()
        fonte.fechar()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
