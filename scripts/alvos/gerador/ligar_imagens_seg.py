# Prepara datasets/alvos_seg/images para o treino de segmentacao.
#
# As imagens do dataset de segmentacao sao as mesmas do datasets/alvos e so existem la (nao sao
# duplicadas no repositorio). O YOLO acha os labels trocando "images" por "labels" no caminho de cada
# imagem, entao datasets/alvos_seg precisa ter a sua propria pasta images. Este script cria, para
# cada JPG, um HARD LINK (mesmo arquivo no disco, sem ocupar espaco); se o sistema de arquivos nao
# aceitar, copia.
#
# Nao use juncao nem link simbolico da PASTA: o Ultralytics resolve o caminho, cai em
# datasets/alvos/labels (caixas) e aborta com "Segment dataset requires equal numbers of boxes and
# segments".
#
# Uso (na raiz do repositorio): python scripts/alvos/gerador/ligar_imagens_seg.py [--copiar]
import argparse
import os
import shutil

DATASETS = os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))), "datasets")

ap = argparse.ArgumentParser()
ap.add_argument("--origem", default=os.path.join(DATASETS, "alvos", "images"))
ap.add_argument("--destino", default=os.path.join(DATASETS, "alvos_seg", "images"))
ap.add_argument("--copiar", action="store_true", help="copia os arquivos em vez de criar hard links")
args = ap.parse_args()

ligados = copiados = existentes = 0
for split in sorted(os.listdir(args.origem)):
    pasta_o = os.path.join(args.origem, split)
    if not os.path.isdir(pasta_o):
        continue
    pasta_d = os.path.join(args.destino, split)
    os.makedirs(pasta_d, exist_ok=True)
    for nome in sorted(os.listdir(pasta_o)):
        origem, destino = os.path.join(pasta_o, nome), os.path.join(pasta_d, nome)
        if os.path.exists(destino):
            existentes += 1
            continue
        if not args.copiar:
            try:
                os.link(origem, destino)
                ligados += 1
                continue
            except OSError:               # outro volume ou sistema de arquivos sem hard link
                pass
        shutil.copy2(origem, destino)
        copiados += 1

print(f"{args.destino}: {ligados} hard links, {copiados} copias, {existentes} ja existiam")
