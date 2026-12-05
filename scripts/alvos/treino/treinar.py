# Treina o detector de alvos (YOLO / Ultralytics) no dataset sintetico de datasets/alvos.
#
# Uso (na raiz do repositorio, com um Python que tenha ultralytics e PyTorch com CUDA):
#   python scripts/alvos/treino/treinar.py                                  (YOLOv8s 640, o detector do TP2)
#   python scripts/alvos/treino/treinar.py --modelo yolov8n.pt --imgsz 416  (detector leve do TP3)
#   python scripts/alvos/treino/treinar.py --modelo yolov8n-seg.pt --data datasets/alvos_seg/data.yaml --imgsz 416
#   python scripts/alvos/treino/treinar.py --retomar   (continua o ultimo treino interrompido)
#
# Resultados em scripts/alvos/treino/runs/<nome>/ (weights/best.pt = melhor modelo; results.png, confusao etc.)
# Os tres treinos usados no projeto estao em docs/evidencias/tp2 e tp3 (pastas treino_alvo_*), e os
# best.pt deles sao os modelos de ros2_ws/src/projeto_bloco/modelos/.
import argparse
import os
from pathlib import Path

AQUI = Path(__file__).resolve().parent
RAIZ = AQUI.parent                      # scripts/alvos
REPO = RAIZ.parent.parent               # raiz do repositorio
MODELO_PADRAO = "yolov8s.pt"   # mais rapido no Hailo-8 (491 fps no Model Zoo v2.19) e exporta deteccao + pose


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--modelo", default=MODELO_PADRAO,
                    help="pesos pre-treinados (baixados em treino\\pesos na primeira vez)")
    ap.add_argument("--data", default=str(REPO / "datasets" / "alvos" / "data.yaml"))
    ap.add_argument("--imgsz", type=int, default=640,
                    help="640 = resolucao padrao do Hailo (o HEF e compilado com esse tamanho fixo); 960 preserva alvos pequenos")
    ap.add_argument("--epocas", type=int, default=100)
    ap.add_argument("--batch", type=float, default=-1,
                    help="-1 = automatico (~60%% da memoria da GPU); ou um numero fixo, ex. 16")
    ap.add_argument("--workers", type=int, default=8)
    ap.add_argument("--nome", default=None, help="nome da pasta do treino em treino\\runs")
    ap.add_argument("--retomar", action="store_true", help="retoma o ultimo treino (last.pt)")
    ap.add_argument("--sem-degradacao", action="store_true",
                    help="treina com os renders limpos (sem a degradacao tipo DV20 de degradacao_dv20.py)")
    args = ap.parse_args()

    import torch
    from ultralytics import YOLO

    if not torch.cuda.is_available():
        raise SystemExit("CUDA indisponivel: o treino na CPU seria lento demais. Verifique o driver da NVIDIA.")
    print(f"GPU: {torch.cuda.get_device_name(0)} | torch {torch.__version__}")

    pesos_dir = AQUI / "pesos"
    runs_dir = AQUI / "runs"
    pesos_dir.mkdir(exist_ok=True)

    if args.retomar:
        ultimos = sorted(runs_dir.glob("*/weights/last.pt"), key=os.path.getmtime)
        if not ultimos:
            raise SystemExit("Nenhum treino anterior para retomar em " + str(runs_dir))
        print("Retomando", ultimos[-1])
        YOLO(str(ultimos[-1])).train(resume=True)
        return

    # degradacao tipo camera DV20 (imagem macia, ruido leve, contraste, cor, JPEG), sorteada a cada epoca
    extras = {}
    if not args.sem_degradacao:
        from degradacao_dv20 import degradacao_dv20
        extras["augmentations"] = degradacao_dv20()
        print("Degradacao tipo DV20: ligada (use --sem-degradacao para desligar)")

    # pesos pre-treinados ficam em treino\pesos (o Ultralytics baixa no diretorio atual)
    os.chdir(pesos_dir)
    modelo = YOLO(args.modelo)
    nome = args.nome or f"alvo_{Path(args.modelo).stem}_{args.imgsz}" + ("_limpo" if args.sem_degradacao else "")
    modelo.train(
        data=args.data,
        imgsz=args.imgsz,
        epochs=args.epocas,
        batch=int(args.batch) if args.batch >= 1 or args.batch == -1 else args.batch,
        device=0,
        workers=args.workers,
        project=str(runs_dir),
        name=nome,
        patience=30,          # para cedo se a validacao parar de melhorar por 30 epocas
        seed=0,
        plots=True,
        # augmentations: o alvo e simetrico, entao espelhar e girar um pouco e seguro
        fliplr=0.5,
        degrees=5.0,
        **extras,
    )
    print("Melhor modelo:", runs_dir / nome / "weights" / "best.pt")


if __name__ == "__main__":      # obrigatorio no Windows (os workers do DataLoader reimportam o script)
    main()
