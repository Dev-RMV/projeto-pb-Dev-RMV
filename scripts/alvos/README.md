# Alvos impressos: dataset sintético com Blender e treino das redes YOLO

Material com que foram gerados o dataset e os três modelos da classe `alvo` usados pelo Robô Sniper (`ros2_ws/src/projeto_bloco/modelos/`): o detector YOLOv8s 640 do TP2 e, no TP3, o detector leve YOLOv8n 416 e a segmentação por instância YOLOv8n-seg 416. O trabalho começou em 28/09/2026 numa pasta separada, no Windows, e foi trazido para o repositório em 04/12/2026, para que o treino possa ser refeito a partir de um clone.

**Uso de IA:** o dataset e este pipeline do Blender foram feitos com auxílio de IA (Claude).

## Onde está cada coisa no repositório

| O quê | Onde |
|---|---|
| Gerador do dataset, arte do alvo e PDF para imprimir | `scripts/alvos/gerador/` |
| Treino, degradação tipo câmera DV20 e análise do treino | `scripts/alvos/treino/` |
| Vídeo de teste: cena, montagem e gabarito | `scripts/alvos/video/` (o `alvos_dv20.mp4` pronto está em `ros2_ws/midia/`) |
| Medição da câmera DV20 e detecção ao vivo | `scripts/alvos/camera/` |
| Dataset de detecção: 2000 + 400 imagens, labels e metadados | `datasets/alvos/` |
| Labels de segmentação (polígonos) do mesmo dataset | `datasets/alvos_seg/` (as imagens são as de `datasets/alvos/`; ver o terceiro treino, na seção 11) |
| Resultados dos três treinos: curvas, matrizes de confusão, análise e logs | `docs/evidencias/tp2/treino_alvo_yolov8s_640/`, `docs/evidencias/tp3/treino_alvo_yolov8n_416/` e `docs/evidencias/tp3/treino_alvo_yolov8n_seg_416/` |
| Modelos treinados (o `best.pt` de cada treino) | `ros2_ws/src/projeto_bloco/modelos/` |

Como ler os caminhos deste documento:

- Os comandos são para o PowerShell, **na raiz do repositório**, com o ambiente do treino ativado (seção 11). O gerador roda dentro do Blender.
- Caminhos curtos como `gerador\...`, `treino\...`, `camera\...` e `video\...` são relativos a `scripts\alvos\`.
- Um treino novo sai em `scripts\alvos\treino\runs\<nome>\`, fora do git. Onde o texto cita `treino\runs\alvo_yolov8s_640` e os outros dois, os gráficos e números estão nas pastas de evidências da tabela, e o `weights\best.pt` é o modelo de mesmo nome em `ros2_ws/src/projeto_bloco/modelos/`.
- Não vieram para o repositório: o ambiente virtual do treino, os pesos pré-treinados (o Ultralytics baixa), os `last.pt` e as exportações ONNX e NCNN de cada treino, os 720 quadros do vídeo de teste com os labels YOLO por quadro e as versões `alvos_limpo.mp4` e `alvos_gabarito.mp4` (o `gerar_video.py` e o `montar_videos.py` refazem), o `video_dv20_com_deteccoes.mp4` de cada análise (o `analisar_treino.py` refaz), os quadros reais da câmera DV20 e a imagem de comparação feita com eles, o lote 1 antigo (`dataset_v1_so_folhas`) e as 13 imagens da quarentena.

**Objetivo:** treinar uma rede que encontre, na câmera de um robô, **alvos redondos impressos** (anéis alternando vermelho e branco, com a mosca vermelha no centro). A rede devolve uma **caixa (bounding box)** em volta de cada alvo, e **o centro da caixa é usado como ponto de mira**. Os mesmos dados servem para testar **rastreadores** em vídeo sintético.

**Premissas:**
- A câmera fica num robô que anda **devagar** e **pode parar**.
- O alvo ainda não existe impresso. Por isso a arte foi criada aqui, e é **a mesma imagem** que vai para o render e para a impressora.
- A ideia é usar o **YOLO com fine-tuning**. Uma rede própria não está descartada.
- O cenário do início (flechas, fardo de palha, cavalete) era só estético. **As flechas foram removidas** porque atrapalhariam o treino.

---

## Sumário
1. [Conteúdo da pasta](#1-conteúdo-da-pasta)
2. [Requisitos](#2-requisitos)
3. [Passo a passo](#3-passo-a-passo)
4. [A arte do alvo (e o PDF para imprimir)](#4-a-arte-do-alvo-e-o-pdf-para-imprimir)
5. [Como o gerador monta cada imagem](#5-como-o-gerador-monta-cada-imagem)
6. [Labels e metadados](#6-labels-e-metadados)
7. [Centro da caixa × centro real do alvo](#7-centro-da-caixa--centro-real-do-alvo)
8. [Conferência visual](#8-conferência-visual)
9. [Desempenho e tamanho do dataset](#9-desempenho-e-tamanho-do-dataset)
10. [Lotes gerados](#10-lotes-gerados)
11. [Treino com YOLO](#11-treino-com-yolo)
12. [Hardware de destino: câmera DV20 e Arduino UNO Q](#12-hardware-de-destino-câmera-dv20-e-arduino-uno-q)
13. [Vídeo de teste (robô no campo de tiro)](#13-vídeo-de-teste-robô-no-campo-de-tiro)
14. [Limitações conhecidas](#14-limitações-conhecidas)
15. [Próximos passos](#15-próximos-passos)
16. [Histórico de decisões](#16-histórico-de-decisões)

---

## 1. Conteúdo da pasta

```
scripts\alvos
├── README.md                      este arquivo
├── gerador\
│   ├── arte_alvo.py               gera a arte do alvo (PNG) e o PDF A4 para imprimir
│   ├── gerar_dataset.py           gerador de cenas e labels (roda dentro do Blender)
│   ├── conferir.py                desenha os labels sobre as imagens e monta mosaicos
│   ├── gerar_labels_seg.py        labels de segmentação (polígonos YOLO-seg) sem renderizar de novo, pela semente dos metadados
│   ├── ligar_imagens_seg.py       cria datasets\alvos_seg\images com hard links das imagens de datasets\alvos
│   ├── conferir_seg.py            mosaico de conferência das máscaras (datasets\alvos_seg\conferencia)
│   ├── cena_cosmetica.py          cena do campo de tiro; não entra no dataset, mas é a base do vídeo de teste
│   └── arte\
│       ├── alvo_principal.png     arte principal (10 anéis), 2480x3508 px = A4 a 300 dpi
│       ├── alvo_sem_linhas.png    variantes usadas para a rede generalizar
│       ├── alvo_8_aneis.png
│       ├── alvo_6_aneis.png
│       ├── alvo_5_aneis.png
│       ├── variantes.json         tamanho da página, raio do alvo e peso de cada variante
│       └── alvo_principal_A4.pdf  arquivo para imprimir
├── treino\
│   ├── treinar.py                 script de treino (YOLO na GPU)
│   ├── degradacao_dv20.py         degradação "tipo câmera DV20" aplicada durante o treino
│   ├── comparar_degradacao.py     gera a comparação real × render limpo × render degradado
│   ├── analisar_treino.py         gráficos de análise do treino e da rede (convergência, recall por categoria, mira, vídeo)
│   ├── pesos\                     pesos pré-treinados, baixados na primeira execução (fora do git)
│   └── runs\<nome>\              saída de cada treino novo (fora do git)
├── camera\
│   ├── testar_camera.py           mede resoluções e FPS reais da câmera USB e salva um quadro de teste
│   ├── modos_camera.json          resultado desse teste
│   ├── medir_camera.py            mede o perfil da câmera (ruído, nitidez, cor) com a cena parada
│   ├── metricas_imagem.py         métricas usadas na medição e na comparação
│   ├── perfil_dv20.json           perfil medido da DV20
│   ├── quadros_dv20\              8 quadros reais gravados pelo medir_camera.py (fora do git)
│   └── detectar_camera.py         detecção ao vivo com a câmera (caixa, confiança, FPS, mira, gravação)
└── video\
    ├── gerar_video.py             cena do vídeo de teste + gabarito por quadro (roda no Blender)
    ├── montar_videos.py           junta os quadros em MP4 (limpo, tipo DV20 e com gabarito)
    ├── gabarito\                  gt_mot.txt e gabarito.json do vídeo de teste
    └── quadros\                   os 720 quadros em JPEG, depois de rodar o gerar_video.py (fora do git)

datasets\alvos                     dataset de detecção (v2)
├── data.yaml                      configuração do dataset para o YOLO (classe 0 = "alvo")
├── images\train\*.jpg             2000 imagens de treino
├── images\val\*.jpg               400 imagens de validação
├── labels\train\*.txt             labels YOLO (um .txt por imagem; vazio = sem alvo)
├── labels\val\*.txt
├── meta\train\*.json              todos os parâmetros sorteados + dados exatos de cada alvo
├── meta\val\*.json
├── conferencia\mosaico_*.jpg      mosaicos com os labels desenhados
└── dataset_geracao.log            progresso da geração do lote (28/09/2026)

datasets\alvos_seg                 labels de segmentação do mesmo dataset
├── data.yaml
├── labels\train\*.txt             um polígono por alvo rotulado
├── labels\val\*.txt
├── labels_seg_resumo.json         conferência dos polígonos contra as caixas
├── conferencia\mosaico_seg_val.jpg
└── images\                        criada por ligar_imagens_seg.py (hard links; fora do git)
```

---

## 2. Requisitos

| Item | Onde está | Observação |
|---|---|---|
| Blender 5.2.2 LTS | `C:\Program Files\Blender Foundation\Blender 5.2` | no PATH **do usuário** |
| GPU | NVIDIA RTX 4070 Ti SUPER | o gerador usa Cycles com **OptiX** automaticamente; sem GPU, cai para a CPU (bem mais lento) |
| Python 3 | qualquer um com **Pillow**, **numpy** e **img2pdf** | usado por `arte_alvo.py` e `conferir.py` |
| Ambiente do YOLO | `scripts\alvos\.venv` (Python 3.13, fora do git) | usado só no treino; veja a [seção 11](#11-treino-com-yolo) |

Se o PowerShell não encontrar `blender`, recarregue o PATH:

```powershell
$env:Path = [Environment]::GetEnvironmentVariable("Path","Machine") + ";" + [Environment]::GetEnvironmentVariable("Path","User")
```

---

## 3. Passo a passo

```powershell
# 1) Arte do alvo (só é preciso rodar de novo se o desenho mudar)
python scripts\alvos\gerador\arte_alvo.py

# 2) Gerar imagens de treino e de validação (sementes DIFERENTES para cada lote)
blender --background --factory-startup --python scripts\alvos\gerador\gerar_dataset.py -- --n 1000 --seed 1 --split train
blender --background --factory-startup --python scripts\alvos\gerador\gerar_dataset.py -- --n 200  --seed 2 --split val

# 3) Conferir os labels (gera datasets\alvos\conferencia\mosaico_*.jpg)
python scripts\alvos\gerador\conferir.py datasets\alvos train 16
```

**Opções do `gerar_dataset.py`** (tudo depois do `--`):

| Opção | Padrão | Para que serve |
|---|---|---|
| `--n` | 16 | quantidade de imagens |
| `--seed` | 0 | semente do lote. **Use uma semente nova para cada lote novo**, senão as imagens se repetem |
| `--split` | train | subpasta de saída (`train`, `val`, `test`...) |
| `--out` | `datasets\alvos` | pasta do dataset |
| `--res` | 1280x720 | resolução das imagens |
| `--samples` | 64 | amostras do Cycles (32 é mais rápido e ainda fica bom com o denoiser) |
| `--start` | 0 | índice inicial, para **retomar** um lote interrompido (mesma `--seed` e `--split`) ou refazer imagens específicas (`--start 459 --n 1`) |
| `--verificar` | desligado | só remonta as cenas, sem renderizar, e lista as que têm a câmera dentro de um objeto (`verificacao_<split>_s<semente>.json`) |

**Reprodutibilidade:** cada imagem usa a semente `seed × 1000003 + índice`. A mesma semente com o mesmo índice gera sempre a mesma cena. Imagens de lotes diferentes não se sobrescrevem porque o nome do arquivo inclui a semente (`train_s1_000042.jpg`).

**Para gerar em segundo plano com log** (foi assim que o lote 1 foi feito):

```powershell
blender --background --factory-startup --python scripts\alvos\gerador\gerar_dataset.py -- --n 3000 --seed 13 --split train 2>&1 |
  Select-String -Pattern '^\[|Traceback|Error:' | ForEach-Object { Add-Content datasets\alvos\dataset_geracao.log $_.Line }
```

---

## 4. A arte do alvo (e o PDF para imprimir)

Tudo é gerado por `arte_alvo.py`. Os parâmetros ficam no topo do arquivo.

| Parâmetro | Valor |
|---|---|
| Página | A4 retrato (210 × 297 mm), 300 dpi |
| Alvo | **19 cm de diâmetro** (raio 95 mm), centrado na folha |
| Anéis | 10, alternando vermelho e branco. **O centro (mosca) é vermelho** e o anel externo é branco |
| Linhas | pretas, 0,7 mm, entre os anéis, mais o anel interno do "X" (metade do raio da mosca) |
| Vermelho | RGB (205, 22, 28) |

**Variantes** (entram no dataset para a rede aprender "alvo vermelho e branco" e não um único desenho):

| Variante | Anéis | Linhas pretas | Anel do X | Peso no sorteio |
|---|---|---|---|---|
| `principal` | 10 | sim | sim | 50% |
| `sem_linhas` | 10 | só o contorno | não | 14% |
| `8_aneis` | 8 | sim | não | 12% |
| `6_aneis` | 6 | só o contorno | não | 12% |
| `5_aneis` | 5 (anel externo vermelho) | sim | sim | 12% |

**Para imprimir:** use `gerador\arte\alvo_principal_A4.pdf` em **tamanho real (100%)**, sem "ajustar à página". Depois meça com uma régua: o alvo tem que ter 19 cm. Se mudar o desenho (cores, número de anéis), rode `arte_alvo.py` de novo e **gere o dataset outra vez**.

---

## 5. Como o gerador monta cada imagem

Cada imagem é uma cena **nova e aleatória** (randomização de domínio). Os intervalos abaixo são os do código.

### Câmera (simulando o robô)
- Altura de **0,15 a 1,3 m**, campo de visão horizontal de **60° a 100°**.
- Inclinação vertical de **−12° a +15°** e rolagem pequena (desvio de 2°).
- Resolução 1280×720 e foco sempre nítido (sem profundidade de campo).

### Alvos (impressos: folha inteira ou recortados)
- **Quantidade por imagem:** 0 (12%), 1 (50%), 2 (22%), 3 (11%) ou 4 (5%). As imagens sem alvo são negativos, importantes contra falsos positivos.
- **Tamanho do alvo:** de A5 a A2 (0,6× a 2× o A4, sorteio logarítmico). No **fardo**, a face vai de 19 cm a **122 cm** (tamanho de competição).
- **Tamanho na imagem:** raio de **7 px até 42% da altura** da imagem (sorteio logarítmico), com distância limitada entre 0,35 e 25 m.
- **Posição:** 85% dos alvos ficam inteiros no quadro e **15% ficam cortados na borda**.
- **Montagem:**

  | Tipo | Peso | Descrição |
  |---|---|---|
  | parede | 26% | pedaço de parede atrás do alvo (0,5 a 2 m de largura) |
  | fardo | 24% | **fardo de tiro com arco** (70% palha, 30% espuma), redondo ou quadrado, 1,08 a 1,5× o alvo, inclinado de 0° a 15°, num cavalete de madeira (como na cena estética inicial) |
  | painel | 16% | placa atrás do alvo, inclinada de 0° a 25°, com pernas até o chão |
  | caixa | 14% | alvo na frente de uma caixa apoiada no chão |
  | solto | 12% | alvo solto no ar, orientação livre, pode estar bem curvado |
  | chão | 8% | alvo deitado no chão, visto muito de lado |

- **Recorte do papel.** Serve para a rede **não aprender que a folha branca faz parte do alvo**:

  | Recorte | Peso (fardo) | Peso (demais) | Como é |
  |---|---|---|---|
  | folha inteira | 15% | 40% | A4 com a margem branca, como antes |
  | círculo | 60% | 40% | recortado em volta do anel externo; em 35% dos casos **rente à linha preta**, nos demais com margem de −1,5 a +10 mm |
  | quadrado | 25% | 20% | quadrado com margem de 2 a 10 mm (proporcional ao tamanho do alvo) |

  Em 60% dos recortes a borda é **irregular**, como corte de tesoura (até ±2 mm). No total, ~34% dos alvos ficam com a folha inteira.
- **Cor do papel:** 80% branco (com tom variando até 8%) e 20% marfim ou reciclado. Os anéis "brancos" herdam essa cor.

- **Orientação:** o alvo gira até **±72°** em relação à câmera (desvio de 32°). A rotação da folha é pequena em 80% dos casos e livre em 20%.
- **Papel:**
  - curvatura de até ±30° nas folhas soltas e ±8° nas demais (em 40% delas);
  - rugas em 35% das folhas;
  - 15% de papel brilhante (reflexo).
- **Impressão:** matiz variando levemente, saturação de 0,7 a 1,15, brilho de 0,82 a 1,05 e tom do papel variando até 8%, como impressoras diferentes.
- **Folhas negativas (10%):** folha inteira com um único círculo vermelho (50%), **folha em branco** (25%) ou um padrão qualquer (25%). Nenhuma delas é rotulada.
- **Sem sobreposição:** um alvo novo (com o suporte) não pode cobrir outro. São até 15 tentativas; se não couber, ele é descartado.

### Ambiente
- **Externo (30%):** chão e céu físico (sky texture), com sol.
- **Interno (70%):**
  - parede de fundo sempre, cada parede lateral com 70% de chance e teto com 80%;
  - de 0 a 6 cartazes na parede: 35% **papel em branco**, 20% vermelhos, o resto com padrões aleatórios.
- **Materiais:** todas as superfícies recebem materiais procedurais aleatórios (liso, ruído, voronoi, faixas, xadrez, tijolo), com cores aleatórias, 8% metálicos e 40% com relevo.
- **Distratores:** de 3 a 18 objetos (cubo, caixa, cilindro, esfera, cone, toro). 12% são **listrados de vermelho e branco**, como cone de trânsito, e 18% são vermelhos.
- **Folhas em branco soltas:** de 0 a 3 por cena, de A5 a A2, deitadas no chão ou em pé. Assim a rede aprende que **papel branco não é alvo**.
- **Oclusores:** 28% dos alvos recebem um objeto entre a câmera e eles.
- **Distância mínima:** um distrator precisa ficar a pelo menos 0,35 m da câmera (medindo da superfície) e não pode engolir um alvo; um oclusor, a pelo menos 0,25 m. Se não couber, é descartado.

### Iluminação e "câmera"
- **Céu:** físico ou de cor uniforme, com intensidade aleatória.
- **Sol:** sempre no ambiente externo e em 35% dos internos, com cor e altura aleatórias.
- **Lâmpadas:** de 1 a 4 nos ambientes internos (pontual, área ou spot), com cores levemente variadas, sempre **abaixo do teto**.
- **Farol:** se a medição de exposição encontrar uma cena quase preta (brilho < 0,02), acende um spot junto da câmera, como um farol do robô, e mede de novo.
- **Última proteção:** se a imagem final ainda sair com brilho < 0,01, o gerador sorteia **outra cena para a mesma imagem** (até 3 tentativas; campo `tentativa` no JSON).
- **Exposição automática:** um pré-render de 12% da resolução com 8 amostras mede o brilho, e a exposição é ajustada para um brilho-alvo entre 0,30 e 0,55, como o auto-exposure de uma câmera real.
- **Tone mapping:** Standard em 70% das imagens e AgX em 30%.
- **JPEG:** qualidade de 72 a 95.
- **Render:** Cycles na GPU, 64 amostras adaptativas (limiar 0,03), denoiser ligado e 6 rebatidas de luz.

---

## 6. Labels e metadados

### Label YOLO (`labels\<split>\<nome>.txt`)
Uma linha por alvo rotulado: `0 cx cy w h`, normalizados de 0 a 1 (classe 0 = `alvo`). Imagem sem alvo = arquivo vazio.

- **Como a caixa é calculada:** 96 pontos da **borda externa do alvo** são projetados na câmera. Eles acompanham a curvatura e as rugas do papel. A caixa é feita **só com o círculo**, sem a margem branca da folha.
- **A caixa é "amodal":** se um objeto tapa parte do alvo, a caixa continua cobrindo o alvo inteiro, para o centro continuar certo para a mira. Na borda da imagem, a caixa é **cortada** no limite do quadro.
- **Quando um alvo entra como label:** não pode ser folha negativa, precisa ter **pelo menos 30% visível** e a caixa precisa ter pelo menos 5 px de largura e de altura.
- **Como a visibilidade é medida:** 160 pontos sorteados dentro do disco do alvo recebem cada um um raio a partir da câmera. Visível é a fração que chega ao alvo sem bater em nada e está dentro do quadro.

### Metadados (`meta\<split>\<nome>.json`)
Guardam tudo o que foi sorteado e os valores exatos. Servem para depurar erros da rede e para criar outros labels sem renderizar de novo.

| Campo | Significado |
|---|---|
| `seed` | semente da imagem (recria a cena) |
| `camera` | `altura_m`, `hfov_graus`, `pitch_graus`, `roll_graus` |
| `ambiente` | `interno` ou `externo` |
| `view_transform`, `exposicao`, `brilho_medido`, `jpeg_qualidade` | parâmetros da "câmera" |
| `t_cena_s`, `t_medicao_s`, `t_render_s` | tempo de cada etapa |
| `teto_m` | altura do teto (só em cenas internas com teto) |
| `farol` | `true` se a cena estava escura e o farol foi aceso |
| `alvos[]` | um registro por alvo presente na cena (rotulado ou não) |

Campos de cada alvo em `alvos[]`:

| Campo | Significado |
|---|---|
| `variante`, `montagem`, `negativo` | arte usada, tipo de suporte e se é folha negativa |
| `escala`, `raio_m` | tamanho do papel (1 = A4) e raio do alvo em metros |
| `curva_graus`, `rugas`, `brilhante` | deformação e acabamento do papel |
| `corte`, `margem_corte_mm` | recorte do papel (`folha`, `circulo`, `quadrado`) e margem além do anel externo, em mm reais |
| `bbox_px` | caixa em pixels `[x0, y0, x1, y1]`, cortada na borda (é a que vai para o label) |
| `bbox_amodal_px` | caixa sem cortar na borda (pode sair da imagem) |
| **`centro_real_px`** | **projeção do centro 3D do alvo: o ponto exato de mira** |
| `centro_bbox_px` | centro da `bbox_px` (o que a rede vai aprender) |
| `visivel`, `no_quadro` | fração do alvo visível e fração dentro do quadro |
| `bloqueado_por` | objetos que mais taparam o alvo (nome: nº de raios) |
| `distancia_m`, `inclinacao_graus` | distância até a câmera e ângulo entre o alvo e a linha de visão |
| `rotulado`, `motivo` | se virou label; se não virou, o motivo (`fora_do_quadro`, `atras_da_camera`) |

---

## 7. Centro da caixa × centro real do alvo

Em perspectiva, o círculo vira uma elipse. **O centro da caixa é exatamente o centro da elipse, mas o centro da elipse não é o centro real do alvo.** A lente está mais perto de um lado do alvo do que do outro.

Erro calculado para uma imagem de 1280 px de largura (distância focal de ~1000 px):

| Distância | Alvo de 19 cm (A4), inclinado 30° a 70° | Alvo de 30 cm, inclinado 30° a 70° |
|---|---|---|
| 0,7 m | 6 a 9 px | 15 a 23 px |
| 1 m | 3 a 4 px | 7 a 11 px |
| 2 m | ~1 px | 2 a 3 px |
| 4 m | < 0,3 px | < 0,7 px |

**Conclusões:**
- **Usar o centro da caixa como mira é aceitável.** O erro só é grande perto do alvo e com ele muito inclinado. E ele **vai a zero quando o robô fica de frente para o alvo**, que é o que acontece ao mirar.
- **Cuidado com alvos cortados na borda:** a caixa encolhe e o centro dela anda. Para mirar, é melhor antes girar o robô até o alvo ficar inteiro no quadro.
- O `centro_real_px` de cada alvo está salvo nos metadados. Se um dia a precisão importar, dá para treinar um **YOLO-pose com um keypoint de centro** sem renderizar nada de novo.

---

## 8. Conferência visual

`conferir.py` desenha sobre as imagens:
- **verde:** caixa rotulada (vai para o treino);
- **cinza:** alvo presente mas **não** rotulado (muito tapado, pequeno demais ou folha negativa);
- **X vermelho:** centro real do alvo;
- **ponto ciano:** centro da caixa;
- **texto:** porcentagem visível e tipo de montagem.

Os mosaicos (4×4) vão para `datasets\alvos\conferencia\`. Confira alguns sempre que mudar o gerador.

---

## 9. Desempenho e tamanho do dataset

Medido na RTX 4070 Ti SUPER, em 1280×720 com 64 amostras: **~1,7 a 2,3 s por imagem**.
- Montar a cena leva ~0,1 s.
- Medir a exposição, de 0,1 a 0,3 s.
- O render, de 1,2 a 3 s.

| Imagens | Tempo aproximado |
|---|---|
| 1.000 | 30 a 40 min |
| 5.000 | 2,5 a 3 h |
| 10.000 | 5 a 6 h |

Para acelerar: `--samples 32` e/ou `--res 960x540`. Como os quadros de um vídeo lento são quase iguais, **para treinar o detector vale mais ter imagens independentes** (este gerador) do que quadros de vídeo.

**Sugestão de quantidade:** comece com uns 3.000 de treino e 500 de validação. Treine e olhe onde a rede erra (por tipo de montagem, distância e inclinação, usando o `meta`). Depois ajuste as probabilidades do gerador antes de gerar mais.

---

## 10. Lotes gerados

### Dataset v2 (atual, em `datasets\alvos\`)
Gerado com recortes, fardos, folhas em branco e a correção da luz.

| Split | Semente | Imagens | Situação |
|---|---|---|---|
| train | 11 | 2.000 | concluído (16h32 às 17h58, sem erros), ~2,2 s/img (a GPU foi dividida com o vídeo de teste) |
| val | 12 | 400 | concluído, ~2,0 s/img |

**Correção feita depois (sem gerar tudo de novo):** 13 imagens (10 de treino e 3 de validação) tinham a **câmera dentro de um distrator** (cubo, caixa ou toro grande sorteado colado nela) ou **encostada nele**:
- **Efeito:** a imagem saía preta ou mostrava o interior de um objeto; em 2 delas o alvo também estava dentro do objeto e recebeu label numa imagem preta.
- **Como foram encontradas:** remontando as 2400 cenas pela semente, sem renderizar (`gerar_dataset.py --verificar`), mais a checagem de brilho dos metadados.
- **O que foi feito:** as 13 foram tiradas do dataset (a quarentena não veio para o repositório) e **só elas** foram refeitas com o gerador corrigido, com os mesmos nomes.

Números finais do v2 (tirados dos `meta\*.json`, já com a correção):

| | train | val |
|---|---|---|
| Imagens / labels / metas | 2000 / 2000 / 2000 | 400 / 400 / 400 |
| **Boxes (alvos rotulados)** | **2112** | **385** |
| Imagens sem nenhuma box | 538 (27%) | 119 (30%) |
| Rotulados por recorte: folha / círculo / quadrado | 717 / 937 / 458 | 117 / 173 / 95 |
| Rotulados por montagem: parede / fardo / solto / painel / caixa / chão | 497 / 508 / 413 / 339 / 305 / 50 | 91 / 99 / 55 / 71 / 54 / 15 |
| Folhas negativas | 281 | 68 |
| Não rotulados: escondidos / 1% a 29% visíveis / outros | 321 / 173 / 18 | 75 / 35 / 5 |
| Boxes cortadas na borda | 590 | 94 |
| Largura da box (px): mín / p10 / mediana / p90 / máx | 6 / 22 / 93 / 339 / 707 | 10 / 21 / 85 / 303 / 656 |
| Imagens escuras (brilho < 0,02) | **0** | **0** |
| Cenas em que o farol foi aceso | 56 | 12 |

Tamanho em disco: ~231 MB. **Este é o dataset para treinar.**

### Lote 1 (antigo, fora do repositório): **não usar no treino**
Gerado em 28/09/2026 com as sementes 1 (train, 1000 imagens) e 2 (val, 200 imagens). Tem dois defeitos que motivaram a v2:
1. **Todos os alvos estão numa folha branca inteira.** A rede poderia aprender que a folha faz parte do alvo e falhar com alvos recortados (num fardo de competição, por exemplo).
2. **75 imagens de treino (7,5%) e 12 de validação saíram quase pretas**, 46 e 11 delas com label. Em cenas internas, algumas lâmpadas ficavam acima do teto.

Ficou guardado só para comparação. As sementes 1, 2, 11 e 12 já foram usadas; para os próximos lotes, use 13, 14, 15...

Números do lote 1 (tirados dos `meta\*.json`):

| | train | val |
|---|---|---|
| Imagens / labels / metas | 1000 / 1000 / 1000 | 200 / 200 / 200 |
| **Boxes (alvos rotulados)** | **1071** | **224** |
| Imagens sem nenhuma box (negativas) | 275 (27,5%) | 44 (22%) |
| Alvos presentes na cena | 1454 | 305 |
| Folhas negativas (círculo vermelho simples) | 97 | 27 |
| Não rotulados: totalmente escondidos | 178 | 34 |
| Não rotulados: 1% a 29% visíveis | 100 (61 quase fora do quadro) | 17 (11 quase fora do quadro) |
| Não rotulados: pequenos demais / fora do quadro | 3 / 5 | 2 / 1 |
| Boxes cortadas na borda | 284 | 59 |
| Largura da box (px): mín / p10 / mediana / p90 / máx | 6 / 21 / 96 / 338 / 714 | 7 / 22 / 79 / 353 / 534 |

Tamanho em disco: ~111 MB. As imagens sem box passam de 12% (a fração de cenas sem alvo) porque também contam cenas cujos alvos ficaram escondidos ou eram folhas negativas.



---

## 11. Treino com YOLO

### Ambiente instalado (28/09/2026)
O YOLO fica num ambiente virtual próprio, **`scripts\alvos\.venv`** (ignorado pelo git), separado do Python global. Os treinos do projeto usaram:

| Pacote | Versão |
|---|---|
| Python | 3.13.5 |
| PyTorch | 2.14.0 + **CUDA 13.0** (`cu130`) |
| torchvision | 0.29.0 + cu130 |
| Ultralytics | 8.4.164 |
| OpenCV | 5.0.0 |
| Albumentations | 2.0.8 (licença MIT), usado pela degradação tipo DV20 |

- **GPU:** foi reconhecida pelo PyTorch (`torch.cuda.is_available() == True`, RTX 4070 Ti SUPER, driver 616.92).
- **Teste:** uma inferência de teste na GPU funcionou (~13 ms por imagem com o `yolo26s`, ~5 ms com o `yolo11s`, em 960 px).
- **Pesos pré-treinados** (COCO), baixados em `treino\pesos\` na primeira execução: **`yolov8s.pt` (padrão do 1º treino) e `yolov8n.pt` (2º treino, o que roda no UNO Q; seção 12)**, `yolo11s.pt` e `yolo26s.pt`.

Como a instalação foi feita (para refazer em outra máquina):

```powershell
uv venv scripts\alvos\.venv --python 3.13 --seed
uv pip install --python scripts\alvos\.venv\Scripts\python.exe torch torchvision --index-url https://download.pytorch.org/whl/cu130
uv pip install --python scripts\alvos\.venv\Scripts\python.exe ultralytics
uv pip install --python scripts\alvos\.venv\Scripts\python.exe albumentations
```

Se usar `pip` em vez de `uv`: **instale primeiro o torch pelo índice `cu130`** e só depois o ultralytics. Na ordem inversa, o pip instala o PyTorch **sem** GPU.

Para usar o ambiente num terminal: `scripts\alvos\.venv\Scripts\Activate.ps1`. Depois disso, `python` e `yolo` passam a ser os do ambiente, e é assim que os comandos deste documento estão escritos. Sem ativar, chame `scripts\alvos\.venv\Scripts\python.exe` no lugar de `python`.

### Treinar (`treino\treinar.py`)
**Só inicie o treino com o dataset completo.** Enquanto o Blender estiver gerando imagens, os dois disputam a GPU.

```powershell
# padrão: yolov8s, imgsz 640, 100 épocas, batch automático, GPU 0
python scripts\alvos\treino\treinar.py

# outras opções
python scripts\alvos\treino\treinar.py --modelo yolo11s.pt --imgsz 960 --epocas 150
python scripts\alvos\treino\treinar.py --retomar     # continua um treino interrompido
python scripts\alvos\treino\treinar.py --sem-degradacao   # renders limpos (para comparar)
```

| Opção | Padrão | Observação |
|---|---|---|
| `--modelo` | `yolov8s.pt` | `yolov8n.pt` é o que roda no UNO Q (3× mais barato, seção 12); alternativas `yolo11s.pt` e `yolo26s.pt`. `m`/`l` são maiores (baixados na primeira vez) |
| `--imgsz` | 640 | **treine no tamanho em que vai inferir** (o 2º treino usou 416, o viável no UNO Q). Com 640, os menores alvos caem de ~14 px para ~7 px; com 416, ainda menos: compense com alvo impresso maior |
| `--epocas` | 100 | com `patience=30`, para sozinho se a validação parar de melhorar |
| `--batch` | -1 | automático (~60% da memória da GPU); ou um número fixo, como 16 |
| `--workers` | 8 | processos de leitura de imagens |
| `--nome` | `alvo_<modelo>_<imgsz>` | pasta do resultado em `treino\runs\` (com `_limpo` no fim se usar `--sem-degradacao`) |
| `--sem-degradacao` | desligado | treina sem a degradação tipo DV20 |

Augmentations: as padrões do YOLO (HSV, mosaic, escala, translação), mais espelhamento horizontal e rotação de ±5°, que são seguros porque o alvo é simétrico. Por padrão entra também a **degradação tipo DV20**, descrita a seguir.

### Degradação tipo câmera DV20 (`treino\degradacao_dv20.py`)
Os renders saem **limpos e nítidos**. A câmera real é **macia**. Em vez de "sujar" as imagens no disco, a degradação é **sorteada durante o treino**:
- **Mais variedade:** a cada época, a mesma imagem sai diferente.
- **Dataset reaproveitável:** se trocar de câmera, basta recalibrar a degradação, sem renderizar nada de novo.

**Onde ela atua.** O Ultralytics aplica essas transformações **depois** de reduzir a imagem para o tamanho da rede (640 px). No UNO Q, o quadro 640×480 da câmera entra inteiro em 640 ou é reduzido para 416/320 antes da rede. Por isso toda a calibração foi feita **nessa escala**, comparando exatamente o que a rede vê.

**Medição da câmera** (`camera\medir_camera.py`, 40 quadros de uma cena parada, 28/09/2026):

| Medida (escala de 640 px) | DV20 real | Render limpo | Render degradado |
|---|---|---|---|
| Largura das bordas mais nítidas, p10 / p20 (px) | **1,75 / 2,25** | 1,00 / 1,25 | **2,00 / 2,25** |
| Ruído (desvio-padrão, 0 a 255) | 0,15 | 0,16 | 0,10 a 0,13 |
| Ruído entre quadros seguidos | ~1 nível (limite da quantização) | n/a | n/a |
| Cor média R/G, B/G | 0,98 / 1,01 (leve azul) | n/a | n/a |

- **Por que as bordas mais nítidas (p10/p20):** elas mostram o desfoque da lente e do processamento da câmera. As bordas largas podem ser sombras suaves da própria cena.
- **Conclusões:** os renders eram **~2,3× mais nítidos** que a câmera, mas **o ruído já era igual**, porque a DV20 limpa o ruído internamente e a "sujeira" visível no quadro é compressão. A degradação, portanto, é sobretudo **desfoque**.
- **Qualidade do MJPEG:** não deu para medir, porque o driver no Windows não entrega o quadro ainda comprimido.

**O que a degradação faz** (as probabilidades valem por imagem; **20% passam limpas**):

| Etapa | Transformação | Probabilidade | Faixa |
|---|---|---|---|
| imagem macia | desfoque gaussiano **ou** reduzir e ampliar | 85% | σ 0,45 a 1,1 **ou** escala 0,5 a 0,8 (o medido equivale a σ ≈ 0,75 ou escala ≈ 0,65) |
| robô andando | borrão de movimento | 10% | 3 a 5 px |
| ruído | gaussiano | 30% | desvio de 0,2% a 1,5% |
| câmera barata | brilho e contraste | 40% | brilho ±10%, contraste −25% a +5% |
| balanço de branco | temperatura de cor (PlanckianJitter) | 40% | 4500 a 10000 K (puxando para o azul) |
| MJPEG | compressão JPEG | 50% | qualidade 50 a 90 |

**Validação feita (sem treinar):**
- a configuração do Ultralytics aceita o parâmetro;
- o empacotador dele monta as transformações sem mexer nas caixas;
- a serialização que vai para o checkpoint funciona sem avisos;
- em 200 aplicações, **78%** das imagens foram alteradas (o esperado era 80%).

Atenção: o Ultralytics **ignora em silêncio** uma augmentation com erro (só registra no log). Se mudar `degradacao_dv20.py`, confira no início do treino se aparece a linha `albumentations: Sequential([...])` com as transformações.

**Comparação visual:** `comparacao_dv20.png` (não versionada, como os quadros reais da câmera, porque são fotos do cômodo em que a câmera foi medida; os números estão em `docs/evidencias/tp2/treino_alvo_yolov8s_640/comparacao_dv20.json`) mostra o quadro real, o render limpo e o render degradado, inteiros e em recortes ampliados 4× (pixels visíveis), mais os números acima. Para refazer, por exemplo com outra câmera:

```powershell
python scripts\alvos\camera\medir_camera.py          # câmera parada, apontada para algo com bordas
python scripts\alvos\treino\comparar_degradacao.py
```

**Resultado:** `treino\runs\<nome>\weights\best.pt` (melhor modelo) e `last.pt`, além de gráficos (`results.png`, curvas PR, exemplos de validação).

**Usar o modelo treinado:**

```python
from ultralytics import YOLO
modelo = YOLO(r"scripts\alvos\treino\runs\alvo_yolov8s_640\weights\best.pt")
r = modelo(frame, conf=0.5)[0]
for (cx, cy, w, h), conf in zip(r.boxes.xywh.tolist(), r.boxes.conf.tolist()):
    ...  # (cx, cy) = ponto de mira em pixels
```

### Primeiro treino (28/09/2026): `treino\runs\alvo_yolov8s_640`
- **Configuração:** YOLOv8s, 640 px, dataset v2 (2000 treino / 400 validação), degradação DV20 ligada, batch 16 (automático).
- **Duração:** 100 épocas em **17,6 min** (~11 s por época). Melhor época: **90**.

**Validação** (400 imagens sintéticas limpas, 385 alvos rotulados):

| Métrica | Valor |
|---|---|
| mAP50 / mAP50-95 | **0,951 / 0,834** |
| Precisão / recall (padrão do Ultralytics) | 0,963 / 0,883 |
| Limiar de confiança de maior F1 | **0,57** → precisão **0,986**, recall **0,891**, F1 0,936 |
| Com limiar 0,5 | precisão 0,972, recall 0,896 |
| Falsos positivos no limiar 0,57 | 5 (2 em folhas negativas, 1 caixa imprecisa, 2 no fundo) |
| Erro de mira (centro previsto × centro real) | mediana **1,4 px** (2,2% da largura do alvo), 90% abaixo de 8,9 px |
| Limite teórico da perspectiva (centro da caixa ideal) | mediana 0,8 px |
| Tempo de inferência na RTX 4070 Ti SUPER | ~1,2 ms por imagem |

**Vídeo de teste** (seção 13; cenário diferente do treino): **100% dos alvos detectados em todos os quadros e zero falsos positivos**, tanto na versão limpa quanto na DV20, com erro de mira mediano de ~1 px. Os alvos desse vídeo são relativamente grandes e bem iluminados; é um teste fácil.

**O que a análise mostrou:**
- **Convergência saudável:** as perdas de treino e de validação caem juntas, sem overfitting. A queda da perda de treino na época 91 é o Ultralytics desligando o "mosaic" nas últimas 10 épocas. Depois da 90, a validação estabiliza.
- **O limite é o tamanho do alvo.** Recall de 96 a 97% com alvos de ≥ 64 px de largura (na imagem 1280×720), 81 a 86% entre 16 e 64 px e **29% abaixo de 16 px**. Com a entrada de 640 px, um alvo de 16 px vira 8 px para a rede.
- **Casos difíceis:** alvo no chão, visto muito de lado (47%), inclinação acima de 65° (56%) e apenas 30 a 50% visível (62%).
- **Folha branca × recorte (o "atalho"):** no geral, o recorte circular teve 84% e a folha inteira 93%. Mas **em condições normais** (alvo ≥ 32 px, inclinação < 65°, ≥ 80% visível, fora do chão) **o recorte teve 98,6% e a folha 98,2%**: a rede reconhece o alvo pelos anéis, não pela folha. A diferença aparece só nos casos difíceis (recorte ~81%, folha ~92% fora dos fardos): quando o alvo em si está quase ilegível, a margem branca vira uma pista a mais.
- **Variantes da arte:** todas entre 82% e 100%.

**Gráficos** (em `treino\runs\alvo_yolov8s_640\`):

| Arquivo | O que mostra |
|---|---|
| `analise\01_convergencia_treino_validacao.png` | perdas de treino × validação por época (box, cls, dfl e total) |
| `analise\02_metricas_por_epoca.png` | precisão, recall, mAP50, mAP50-95, taxa de aprendizado e tempo por época |
| `analise\03_lacuna_generalizacao.png` | perda de validação − perda de treino (subindo = overfitting) |
| `analise\04_recall_por_categoria.png` | recall por tamanho, recorte, montagem, inclinação, visibilidade e variante |
| `analise\05_erro_de_mira.png` | erro entre o centro previsto e o centro real (distribuição, × tamanho, × distância) |
| `analise\06_limiar_de_confianca.png` | precisão/recall/F1 × limiar e confiança dos acertos × falsos positivos |
| `analise\07_video_teste_linha_do_tempo.png` | detecção de cada alvo ao longo do vídeo DV20 |
| `analise\08_exemplos_de_erros.jpg` | recortes dos alvos perdidos e dos falsos positivos |
| `analise\video_dv20_com_deteccoes.mp4` | vídeo de teste com as detecções da rede (verde) e o gabarito (branco) |
| `analise\resumo.json` | todos os números acima |
| `results.png`, `BoxPR_curve.png`, `BoxF1_curve.png`, `confusion_matrix*.png` | gráficos padrão do Ultralytics |
| `train_batch*.jpg` | lotes de treino como a rede os viu (com mosaic e degradação DV20) |
| `val_batch*_labels.jpg` / `val_batch*_pred.jpg` | gabarito × previsões em lotes de validação |

Para refazer a análise (de qualquer treino): `python scripts\alvos\treino\analisar_treino.py [pasta_do_treino]`. Sem argumento, usa o treino mais recente.

**O que pode melhorar o resultado:**
- **Alvos pequenos:** `--imgsz 960` melhoraria, mas no UNO Q a direção é a oposta (416/320). Compensar com alvo impresso maior.
- **Mais dados de casos difíceis:** mais imagens com recortes, inclinação forte e oclusão.
- **Modelo maior:** fora de questão no UNO Q; o caminho foi o menor (YOLOv8n, abaixo).
- **O teste que vale:** fotos reais do alvo impresso com a DV20. Todos os números acima são em dados sintéticos.

### Segundo treino (23/10/2026): `treino\runs\alvo_yolov8n_416`
- **Motivo:** o hardware passou a ser o Arduino UNO Q (seção 12), sem acelerador. O YOLOv8s custava a placa inteira; o YOLOv8n tem 3,3× menos FLOPs (8,7 contra 28,6).
- **Configuração:** `treinar.py --modelo yolov8n.pt --imgsz 416 --epocas 100`, dataset v2, degradação DV20 ligada, batch automático. **5,4 min** na RTX 4070 Ti SUPER, melhor época **80**, `best.pt` de 6,2 MB.
- **Validação** (mesmas 400 imagens, pelo `analisar_treino.py`):

| | YOLOv8s 640 (1º treino) | **YOLOv8n 416** |
|---|---|---|
| mAP50 / mAP50-95 | 0,951 / 0,834 | 0,893 / 0,731 |
| Limiar de maior F1 | 0,57 | **0,30** |
| Precisão / recall / F1 nesse limiar | 0,986 / 0,891 / 0,936 | 0,934 / 0,925 / 0,930 |
| Falsos positivos na validação (no limiar) | 5 | 25 |
| Recall por largura do alvo (px): <16 / 16–32 / 32–64 / ≥64 | 29% / 81% / 86% / 96% | 57% / 90% / 89% / 95–98% |
| Erro de mira (mediana / p90, px) | 1,38 / 8,9 | 1,41 / 9,0 |
| Vídeo de teste DV20: recall / FP por quadro | 100% / 0 | 100% / 0,001 |

- **Leitura:** mesma mira e mesmo vídeo; F1 igual, mas num limiar mais baixo e com 5× mais falsos positivos (cada detecção é menos "segura"). Ganha nos alvos pequenos porque treinou na escala em que infere. Tudo sintético.
- **Na placa:** 3× mais barato por inferência que o v8s; a 2 Hz com a câmera publicando sobra ~46% da CPU (torch, 320 px). Números completos na seção 12.
- `weights\alvo_yolov8n_416.onnx`: exportação `dynamic=True` feita na placa (13 s); não veio para o repositório.

### Terceiro treino (27/10/2026): segmentação por instância, `treino\runs\alvo_yolov8n_seg_416`
- **Motivo:** o TP3 do projeto de bloco pede segmentação por instância com YOLO no ambiente do projeto; os modelos `-seg` do COCO não têm a classe `alvo`.
- **Labels sem renderizar de novo:** o dataset só tinha caixas. `gerador\gerar_labels_seg.py` reconstrói cada cena no Blender a partir da `seed` do `meta\*.json` (só câmera e alvos: suportes, ambiente, distratores e luzes não influem no contorno), projeta os 96 pontos da borda externa do alvo (os mesmos da caixa, acompanhando curvatura e rugas), corta na borda do quadro (Sutherland-Hodgman) e grava `0 x1 y1 x2 y2 ...` normalizado em `datasets\alvos_seg\labels\<split>`. A máscara é **amodal**, como a caixa. Conferência: a caixa de cada polígono é comparada com a `bbox_amodal_px` do meta (tolerância 2 px); se não bater entra uma elipse inscrita na caixa (fallback). Resultado: **2400 imagens em 37 s, 2497 polígonos = 2497 caixas, 0 fallbacks** (`datasets\alvos_seg\labels_seg_resumo.json`). Mosaico de conferência: `gerador\conferir_seg.py` → `datasets\alvos_seg\conferencia\mosaico_seg_val.jpg`.
  - `datasets\alvos_seg\images\` são **hard links** dos JPGs de `datasets\alvos\images\` (sem cópia), criados por `python scripts\alvos\gerador\ligar_imagens_seg.py`; a pasta não é versionada. Não use junção/symlink de pasta: o Ultralytics resolve o caminho (`Path.resolve()`), cai em `datasets\alvos\labels` e aborta com `Segment dataset requires equal numbers of boxes and segments`.
  - `gerar_dataset.py` ganhou um `if __name__ == "__main__":` no fim para poder ser importado pelo `gerar_labels_seg.py`; rodado pelo Blender, continua igual.
- **Configuração:** `treinar.py --modelo yolov8n-seg.pt --data datasets\alvos_seg\data.yaml --imgsz 416 --epocas 100 --nome alvo_yolov8n_seg_416`, degradação DV20 ligada (só transformações de pixel, então valem para máscaras). **11,3 min** na RTX 4070 Ti SUPER, melhor época 89, `best.pt` de 6,8 MB.
- **Validação** (400 imagens, 385 alvos, época 100):

| | Caixa | Máscara |
|---|---|---|
| Precisão / recall | 0,927 / 0,822 | 0,902 / 0,789 |
| mAP50 / mAP50-95 | 0,890 / 0,739 | 0,857 / 0,619 |

- **Leitura:** a caixa fica no nível do YOLOv8n 416 de detecção (mAP50 0,893). A máscara perde em mAP50-95 porque as bordas finas dos alvos pequenos (< 16 px) não cabem na resolução do protótipo de máscara (160 px em 416); para alvos médios e grandes o contorno acompanha a elipse. Tudo sintético.
- **No ROS 2** (pacote `projeto_bloco`, nó `segmentador_yolo`): máscaras por classe com transparência 0,5, contorno por instância e centroide da máscara como ponto de mira em `/vision/segmented`; ~27 ms por quadro na CPU do PC (416 px). O `best.pt` está copiado como `ros2_ws/src/projeto_bloco/modelos/alvo_yolov8n_seg_416.pt`.

### Detecção ao vivo com a câmera (`camera\detectar_camera.py`)
Abre a câmera USB (DV20, 1280×720 MJPG), roda a rede na GPU e mostra numa janela:
- **por alvo:** caixa colorida pela confiança (verde ≥ 85%, amarelo ≥ 70%, laranja abaixo), **% de confiança**, cruz vermelha no centro (o ponto de mira) e **distância estimada**;
- **alvo principal** (o de maior confiança): linha até o centro da imagem e **desvio em pixels e em graus** (x = girar, y = inclinar). É a informação que o robô precisa para se alinhar;
- **painel:** FPS do laço, FPS da câmera, tempo de inferência, limiar, número de alvos e estado do rastreador.

**Como rodar:**

```powershell
python scripts\alvos\camera\detectar_camera.py
python scripts\alvos\camera\detectar_camera.py --fonte ros2_ws\midia\alvos_dv20.mp4   # sem câmera: usa um vídeo
```

| Tecla | Ação |
|---|---|
| `ESC` (ou fechar a janela) | sai |
| `S` | salva foto crua (PNG) + anotada (JPG) + detecções (JSON) em `camera\capturas\` |
| `G` | liga/desliga a gravação de **vídeo cru** (sem desenhos) em `camera\capturas\`, bom para montar o conjunto de teste real |
| `T` | liga/desliga o **rastreador** (ByteTrack), que mostra um ID por alvo |
| `+` / `-` | sobe/desce o limiar de confiança em 5 pontos |

| Opção | Padrão | Para que serve |
|---|---|---|
| `--camera` | 0 | índice da câmera |
| `--fonte` | — | arquivo de vídeo no lugar da câmera |
| `--modelo` | `best.pt` do treino mais recente | outro modelo |
| `--conf` | 0,57 | limiar inicial (o de maior F1 na validação) |
| `--diametro-cm` | 19 | diâmetro real do alvo, usado na distância estimada |
| `--hfov` | 70 | campo de visão horizontal da câmera, usado na distância e nos graus |
| `--rastrear` | desligado | começa com o rastreador ligado |
| `--teste N` | — | diagnóstico: processa N quadros sem janela e salva o último em `camera\capturas\teste_deteccao.jpg` |

**Distância estimada:** `distância ≈ f_px × diâmetro / (eixo maior da caixa)`, com `f_px` calculado pelo campo de visão. É aproximada:
- **O FOV da DV20 ainda não foi medido** (70° é um chute), e isso afeta a distância e os graus;
- **o diâmetro precisa ser o do alvo real** (no vídeo de teste os fardos têm 122 cm, então a distância mostrada para eles sai errada com o padrão de 19 cm).

**Testado em 28/09/2026:**
- **câmera real:** ~31 FPS (o limite da câmera é 30), inferência de 6 a 9 ms na RTX 4070 Ti SUPER, nenhum falso positivo no quarto, sem alvo na frente;
- **vídeo de teste com o rastreador:** ~55 FPS, os 4 alvos visíveis detectados com IDs.

**Dica para testar antes de imprimir:** abra `gerador\arte\alvo_principal.png` na tela do celular e aponte para a câmera. Tela tem brilho e reflexo diferentes de papel, mas já dá uma ideia.

### Observações
- **Configuração global do Ultralytics** (`%APPDATA%\Ultralytics\settings.json`): **já existia, de outro projeto** (`datasets_dir` aponta para `C:\INFNET_WORKSPACE\...`), e **não foi alterada**. Não há conflito: o `data.yaml` deste projeto usa caminho absoluto, e o `treinar.py` define as pastas de pesos e resultados explicitamente.
- **Telemetria:** o Ultralytics envia estatísticas anônimas de uso por padrão (`sync: True`). Para desligar: `scripts\alvos\.venv\Scripts\yolo.exe settings sync=False`. Isso vale para todos os projetos que usam essa configuração.
- **Licença:** o Ultralytics YOLO é AGPL-3.0. Se o robô virar produto comercial, avalie a licença deles ou alternativas Apache-2.0 (RF-DETR, RT-DETR).
- **OpenCV com janela × "headless":** o `albumentations` instala como dependência o `opencv-python-headless` (sem janelas), que sobrescreve o `opencv-python`. Aí o `cv2.imshow` falha com *"The function is not implemented"*. Foi corrigido deixando só o `opencv-python`. Se voltar a acontecer (por exemplo, depois de instalar ou atualizar pacotes):
  ```powershell
  uv pip uninstall --python python opencv-python-headless opencv-python
  uv pip install --python scripts\alvos\.venv\Scripts\python.exe "opencv-python==5.0.0.93"
  ```
- **Por que Python 3.13 e não o 3.14 global:** a 3.13 é a versão com suporte mais amplo nos pacotes de ML. O PyTorch 2.14 também tem wheels para a 3.14, mas não houve motivo para arriscar.

---

## 12. Hardware de destino: câmera DV20 e Arduino UNO Q

**Mudança de rumo (22/10/2026):** o robô passou a ser o de esteiras com **Arduino UNO Q** (Qualcomm QRB2210: 4 núcleos ARMv8 Cortex-A53, 4 GB de RAM, Debian 13, **sem acelerador de IA**). O plano anterior, Raspberry Pi 5 com Hailo-8 e exportação HEF, foi descartado e retirado deste documento; o registro está na seção 16. A câmera é a mesma. No projeto, a montagem física foi descartada no TP5 e o robô ficou todo simulado; o perfil para a placa continua em `ros2_ws/src/projeto_bloco/config/params_uno_q.yaml`.

### Câmera (DV20)
- **Modelo:** "DV20 USB CAMERA", USB VID `4C4A` / PID `4A55`, UVC 1.00; driver `uvcvideo` no Linux, sem driver extra.
- **Modos medidos** (`camera\testar_camera.py` no PC, 28/09/2026, e `v4l2-ctl` no UNO Q, 22/10/2026):

  | Resolução | Formato | FPS |
  |---|---|---|
  | 1280 × 720 | MJPG | 30 |
  | 720 × 480 e 480 × 320 | MJPG | 30 |
  | **640 × 480** | **MJPG** | **30** (modo usado no robô) |
  | 640 × 480 | YUYV | não entrega frames (no UNO Q) / 1 fps (no PC) |
  | 320 × 240 | YUYV | 30 |

  Use sempre **MJPG**. A câmera ignora o intervalo pedido e manda 30 fps fixos.
- **Qualidade:** imagem **macia** (nitidez bem abaixo de 720p) e tom levemente azulado; ruído baixo (a câmera limpa internamente; a "sujeira" visível é compressão). Sem o controle `exposure_auto_priority`. Campo de visão normal (não é olho de peixe). Números medidos na seção 11, "Degradação tipo câmera DV20".
- **Campo de visão horizontal:** ainda não medido (70° é o valor assumido). Para medir: câmera a uma distância `D` de uma parede, largura `L` visível, `hfov = 2·atan(L / 2D)`. Esse número converte desvio em pixels para graus de giro do robô.
- **No UNO Q:** a webcam é `/dev/video2` (captura) + `/dev/video3` (metadata); `/dev/video0` e `/dev/video1` são o codec de vídeo Venus do Qualcomm, que abre sem erro e falha na negociação de formato. O nó `camera_pub` (ROS 2) escolhe o nó de captura sozinho (`device: auto`) e publica 640×480 `bgr8` a 30 fps em `/camera/image_raw`, com latência captura→publicação de 55–65 ms, e um tópico decimado `/camera/image_raw/slow` (2 fps) para o detector.

### Como o modelo roda no UNO Q
- ROS 2 Humble num container Docker (`humble`, Ubuntu 22.04). Venv `/root/pb_ws/.venv` com torch 2.14.1+cpu, ultralytics 8.4.184, onnxruntime 1.23.2 e **numpy fixado em 1.26.4** (o `cv_bridge` do Humble quebra com numpy 2; `pip install onnxruntime` tentou subir).
- **Modelos na placa:** `/root/pb_ws/modelos/` (`.pt` e `.onnx` dos dois treinos). Os `.onnx` exportados na placa não vieram para o repositório.
- **Exportar:** `yolo export model=best.pt format=onnx imgsz=416 dynamic=True simplify=True` (13–24 s na própria placa). O Ultralytics carrega o `.onnx` com a mesma API (`YOLO("x.onnx", task="detect")`).
- **Custo medido** (22–23/10/2026, frames 640×480, câmera publicando a 30 fps ao mesmo tempo; o `camera_pub` custa ~50% de um núcleo):

| Modelo | Runtime, `imgsz` | ms por inferência | Observação |
|---|---|---|---|
| YOLOv8s 640 | torch, 640 / 416 / 320 | 3.400 / 1.465 / 950 | contínuo: ocupa a placa inteira |
| YOLOv8s 640 | ONNX Runtime, 640 / 416 / 320 | 2.280 / 1.100 / 680 | CPU a 97% |
| **YOLOv8n 416** | torch, 416 / 320, a 2 Hz | 530 / 385 | **46% da placa ociosa em 320** |
| YOLOv8n 416 | ONNX Runtime, 416 / 320, a 2 Hz | 420 / 270 | mais rápido por inferência, mas gasta mais CPU em ciclo curto (spin-wait das threads) |

- **Consequências:** o detector roda a 1–2 Hz com o robô parado ou devagar; a mira contínua precisa de um rastreador barato entre detecções (KCF/CSRT ou a mosca vermelha dentro da caixa). A resolução de entrada limita o alcance: alvo de 19 cm com 32 px de largura (faixa de bom recall) a ~1,8 m em 416 e ~1,4 m em 320, com 70° de campo; alvo impresso maior (A3) dobra isso.
- **Não medidos ainda:** NCNN (`yolo export format=ncnn`), ONNX Runtime com 2 threads e sem spin, TFLite INT8 (pouco ganho esperado: o A53 não tem instruções de ponto INT8).

---

## 13. Vídeo de teste (robô no campo de tiro)

Um vídeo sintético para **testar a detecção e o rastreador**, com **gabarito exato** em todos os quadros. Ele é propositalmente **diferente do dataset de treino**: cenário realista ao ar livre, e não os ambientes "psicodélicos". Assim ele serve também para ver se a rede generaliza.

**Cena:**
- o campo de tiro da cena estética inicial (`gerador\cena_cosmetica.py`): três fardos de palha com faces de 122 cm em cavaletes, grama e árvores, **sem as flechas**;
- mais dois **alvos impressos com a arte real** (`alvo_principal.png`): uma **folha A4 inteira** na frente de uma caixa de papelão e um **recorte circular** numa placa de madeira num poste.

**Câmera (robô):**
- 1280×720 (modo da DV20), campo de visão de 70°, altura de 0,60 m;
- 30 fps, **24 s (720 quadros)**, borrão de movimento de 1/60 s e vibração leve (menor quando parado);
- a DV20 ainda não teve o campo de visão medido, então 70° é um valor típico.

**Trajeto:**

| Tempo | O que o robô faz |
|---|---|
| 0 a 1,5 s | parado, vendo os três fardos, a caixa e a placa ao longe |
| 1,5 a 8,5 s | anda ~4 m devagar (média de ~0,6 m/s) |
| 8,5 a 10 s | para |
| 10 a 13,5 s | gira no lugar para a direita (placa com o recorte e fardos 2 e 3) |
| 13,5 a 15 s | para |
| 15 a 19 s | gira para a esquerda (caixa com a folha) |
| 19 a 20 s | para |
| 20 a 24 s | anda ~2 m em direção à caixa |

**IDs no gabarito:** 1 a 3 = fardos da esquerda para a direita, 4 = folha A4 na caixa, 5 = recorte circular na placa.

**Gabarito (`video\gabarito\`):**
- `labels_yolo\quadro_NNNN.txt`: formato YOLO, com a mesma regra do dataset (≥30% visível e ≥5 px); gerados pelo `gerar_video.py`, não versionados;
- `gt_mot.txt`: formato **MOTChallenge** (`quadro,id,x,y,largura,altura,1,1,visibilidade`) com todos os alvos pelo menos parcialmente visíveis. É a entrada do TrackEval para medir o rastreador (HOTA, IDF1);
- `gabarito.json`: trajeto, e para cada quadro o centro real, a visibilidade e a distância de cada alvo.

**Vídeos** (saída do `montar_videos.py`; no repositório só o `alvos_dv20.mp4` está versionado, em `ros2_ws/midia/`):
- `alvos_limpo.mp4`: render direto;
- `alvos_dv20.mp4`: degradação **fixa** tipo DV20, como uma câmera de verdade (desfoque σ 1,5 em 1280 px ≈ 0,75 em 640, contraste 90%, leve azul, ruído de ~1 nível, JPEG 70);
- `alvos_gabarito.mp4`: o render limpo com as caixas e IDs do gabarito, para conferir.

**Como refazer:**

```powershell
blender --background --factory-startup --python scripts\alvos\video\gerar_video.py -- --previa    # 8 quadros para conferir o trajeto
blender --background --factory-startup --python scripts\alvos\video\gerar_video.py -- --samples 32
python scripts\alvos\video\montar_videos.py
```

Para mudar o trajeto, edite a lista `TRAJETO` (tempo, x, y, rumo) em `gerar_video.py`. Pontos repetidos significam robô parado. O primeiro render levou **20,5 min** para os 720 quadros (32 amostras, ~1,7 s por quadro) com a GPU dividida com o gerador de dataset; com a GPU livre é mais rápido. O gabarito tem **2595 caixas** (alvo × quadro) nos 720 quadros. Na conferência, a versão DV20 ficou com bordas de 2,00/2,25 px em 640 px, contra 1,75/2,25 px da câmera real.

**Como usar no teste:**

```python
from ultralytics import YOLO
modelo = YOLO(r"scripts\alvos\treino\runs\alvo_yolov8s_640\weights\best.pt")
for r in modelo.track(r"scripts\alvos\video\alvos_dv20.mp4", stream=True, conf=0.5):   # detecção + rastreador (BoT-SORT)
    ...   # r.boxes.xywh, r.boxes.id -> comparar com video\gabarito\gt_mot.txt
```

---

## 14. Limitações conhecidas

- **Os cenários não são fotorrealistas** (materiais procedurais "psicodélicos"). É randomização de domínio, que costuma transferir bem para o mundo real, mas **ainda não foi validada com fotos reais**.
- **Alvos "soltos" flutuam no ar** (12% dos alvos), de propósito, para variar a pose.
- **O recorte é feito por transparência** no material. Na verificação de visibilidade, a parte transparente perto da borda ainda pode bloquear raios de um alvo que esteja atrás. O efeito é mínimo, porque os alvos não se sobrepõem.
- **Sem motion blur** nas imagens paradas. Isso fica para o gerador de vídeo.
- **A degradação tipo DV20 foi calibrada com uma única cena** (uma estante, luz de casa) e só pelo desfoque e pelo ruído. Com pouca luz, a câmera pode ficar mais ruidosa ou com outra cor. O ideal é recalibrar com fotos do alvo impresso no ambiente real do robô.
- **Alvos entre 1% e 30% visíveis aparecem sem label** (no lote 1, ~7% dos alvos; a maioria quase fora do quadro). Isso ensina a rede a ignorar alvos muito escondidos. Se o robô precisar achar alvos quase totalmente tapados, baixe o limite de 0,30 em `rotular()`.
- **A validação sai da mesma distribuição sintética do treino:** ela mede se a rede aprendeu o gerador, não o mundo real.
- Paredes laterais do ambiente podem, raramente, atravessar um suporte largo.

---

## 15. Próximos passos

1. ~~Treinar o primeiro YOLO~~: feito em 28/09/2026. ~~YOLOv8n em 416 para o UNO Q~~: feito em 23/10/2026 (seção 11). ~~YOLOv8n-seg (segmentação por instância)~~: feito em 27/10/2026 (seção 11), com labels derivados sem re-render. Próximo no modelo: medir NCNN e ONNX sem spin na placa; se faltar precisão com fotos reais, mais dados de casos difíceis.
2. **Câmera DV20:** a degradação no treino já foi feita (seção 11). Falta medir o campo de visão horizontal para estreitar o sorteio num lote futuro, e recalibrar com fotos reais do alvo impresso.
3. **Nó ROS definitivo no UNO Q:** YOLOv8n 416 inferindo em 320/416 a 1–2 Hz sobre `/camera/image_raw/slow`, limiar ~0,3 com confirmação temporal, e rastreador clássico entre detecções para a mira (seção 12).
4. **Misturar cenas realistas:** texturas PBR e HDRIs do Poly Haven (licença CC0) como fundo e iluminação, junto com os materiais aleatórios atuais.
5. **Vídeos para os rastreadores:** o primeiro vídeo de teste já existe (seção 13), com robô andando, parando, girando e vibrando, borrão de movimento e gabarito MOT com IDs. Falta:
   - gerar **mais vídeos, variados** (cenas internas no estilo do gerador, trajetos sorteados, **objetos passando na frente** dos alvos), para medir os rastreadores de forma estatística;
   - avaliar com o TrackEval (HOTA, IDF1). Como rastreador inicial, ByteTrack ou BoT-SORT (já vêm no Ultralytics), mais um filtro de Kalman no centro.
6. **Imprimir o alvo** (`alvo_principal_A4.pdf`) e gravar de 200 a 500 quadros com a câmera real do robô. Isso forma o **conjunto de teste real**, a única medida confiável.
7. (Opcional) Treinar um **YOLO-pose** com o keypoint `centro_real_px` para uma mira mais precisa de perto.

---

## 16. Histórico de decisões

| Data | Decisão | Motivo |
|---|---|---|
| 28/09/2026 | Cena inicial com alvos de palha, cavaletes, flechas, grama e árvores (`alvo_arco_e_flecha.png/.blend`) | primeira versão, só visual |
| 28/09/2026 | Tone mapping **Standard** em vez de AgX na cena inicial | o AgX deixava o vermelho rosado |
| 28/09/2026 | O objetivo virou dataset para detecção + vídeo para rastreadores; **flechas e cavaletes removidos** | eram só estéticos e atrapalhariam |
| 28/09/2026 | A arte do alvo é gerada por código e **o mesmo PNG vai para o render e para o PDF de impressão** | garantir que a rede treine no que será impresso |
| 28/09/2026 | Variantes de desenho (5 a 10 anéis, com e sem linhas) | robustez caso o desenho final mude um pouco |
| 28/09/2026 | Label = **caixa amodal do círculo**, cortada na borda; centro real salvo à parte | a mira usa o centro da caixa; o centro real fica disponível para um keypoint |
| 28/09/2026 | Visibilidade por ray casting, limite de 30% | não rotular alvos que nem uma pessoa veria |
| 28/09/2026 | Checagem de sobreposição entre alvos e suportes | no primeiro teste, a parede de um alvo escondia outro inteiro |
| 28/09/2026 | Alvos "cortados na borda" posicionados em função do próprio raio | no primeiro teste, muitos saíam inteiros do quadro |
| 28/09/2026 | Exposição automática por pré-render | as cenas aleatórias variavam de escuras demais a estouradas |
| 28/09/2026 | YOLO num `.venv` próprio (Python 3.13, PyTorch 2.14 cu130, Ultralytics 8.4.164) | isolar do Python global; CUDA 13.0 é suportado pelo driver 616.92 |
| 28/09/2026 | ~~Modelo padrão `yolo26s` com `imgsz` 960~~ (substituído logo depois) | era a família mais nova do Ultralytics instalado |
| 28/09/2026 | **Recortes (círculo/quadrado, borda de tesoura), fardos de competição até 122 cm e folhas em branco como distratores** | todo alvo vinha numa folha branca: a rede poderia depender dela e falhar com alvos recortados |
| 28/09/2026 | Lâmpadas abaixo do teto + farol de segurança | 7,5% das imagens do lote 1 saíram pretas (lâmpadas sorteadas acima do teto) |
| 28/09/2026 | Lote 1 renomeado para `dataset_v1_so_folhas`; dataset v2 com 2000 + 400 imagens | os dois defeitos acima |
| 28/09/2026 | **Detecção ao vivo** (`detectar_camera.py`): caixa, confiança, FPS, mira em graus, distância estimada, foto/vídeo cru, rastreador | testar a rede com a câmera real e já coletar dados reais |
| 28/09/2026 | `opencv-python-headless` removido do `.venv` | vinha com o albumentations e tirava o suporte a janelas do OpenCV |
| 28/09/2026 | **1º treino: YOLOv8s 640, 100 épocas (17,6 min)** → mAP50 0,951, mAP50-95 0,834; vídeo de teste 100% | análise mostrou que a rede não depende da folha branca em condições normais; o limite são alvos < 32 px e casos muito inclinados/tapados |
| 28/09/2026 | Distância mínima de distratores/oclusores + nova cena se a imagem sair escura; **13 imagens do v2 em quarentena e só elas refeitas** | câmera nascia dentro ou colada num distrator (imagens pretas, 2 com label); refazer só as defeituosas evitou gerar tudo de novo |
| 28/09/2026 | **Vídeo de teste** no campo de tiro (sem flechas) + folha A4 e recorte com a arte real, gabarito YOLO e MOT, versões limpa e DV20 | testar detecção e rastreador num cenário diferente do treino, com robô andando, parando e girando |
| 28/09/2026 | **Degradação tipo DV20 no treino** (Albumentations), calibrada na escala de 640 px | renders ~2,3× mais nítidos que a câmera; aplicar no treino mantém o dataset limpo e reaproveitável para outra câmera |
| 28/09/2026 | `PlanckianJitter` no lugar de `RGBShift` | o `RGBShift` gerava aviso ao ser serializado para o checkpoint; a temperatura de cor também é mais fiel a um balanço de branco errado |
| 28/09/2026 | Câmera DV20 testada: UVC, máximo de 1280×720 MJPG a 30 fps, imagem macia | é a câmera do robô (na época, prevista para um Raspberry Pi 5) |
| 28/09/2026 | ~~**Modelo padrão `yolov8s` com `imgsz` 640**~~ (hardware mudou em 22/10/2026) | o destino era o Hailo-8 num Raspberry Pi 5: v8s rodava a 491 fps lá e exportava pose; HEF de entrada fixa |
| 22/10/2026 | **Hardware de destino passa a ser o Arduino UNO Q** (robô de esteiras); Raspberry Pi 5 + Hailo-8 descartados e retirados da seção 12 | o robô mudou; a placa roda ROS 2 Humble em Docker e não tem acelerador: o modelo roda na CPU |
| 22/10/2026 | Benchmark do YOLOv8s na placa (torch e ONNX Runtime), com a câmera publicando | 0,3–1,5 fps e placa saturada: motivou um modelo menor |
| 23/10/2026 | **2º treino: YOLOv8n em 416** (5,4 min) → mAP50 0,893, mira 1,4 px, vídeo de teste 100%; 3× mais barato na placa, ~46% de CPU livre a 2 Hz | folga para os outros nós do robô (UART com a Vespa, mira, logs) |
| 27/10/2026 | **Labels de segmentação sem re-render** (`gerar_labels_seg.py`: cena remontada pela semente, 96 pontos da borda → polígono amodal; 2497/2497 caixas conferidas) e **3º treino: YOLOv8n-seg em 416** (11 min) → máscara mAP50 0,857 | o TP3 do projeto de bloco pede segmentação por instância com YOLO; o COCO não tem a classe `alvo` |
| 27/10/2026 | `datasets\alvos_seg\images` com hard links (não junção) e `if __name__ == "__main__"` no `gerar_dataset.py` | o Ultralytics resolve junções e lia os labels de caixa; o gerador precisava ser importável |

### Cena estética inicial
Para recriar `alvo_arco_e_flecha.png` e `.blend` em `scripts\alvos\saida\` (fora do git):

```powershell
blender --background --factory-startup --python scripts\alvos\gerador\cena_cosmetica.py
```
