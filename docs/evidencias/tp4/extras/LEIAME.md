# Evidências do TP4 — itens 3 e 4, pacote `tp4_extras` (geradas em 23/11/2026, WSL2 Ubuntu 22.04, Python 3.10)

Tudo aqui saiu de `./scripts/reproduzir_tp4_extras.sh` rodado numa pasta nova, só com o script, o `requirements_tp4_extras.txt` e o pacote `ros2_ws/src/tp4_extras`. Foram duas rodadas: a primeira com a placa de vídeo escondida (venv só de CPU, as quatro etapas, 680 s com a criação do venv) e a segunda só da etapa `cnn` com a RTX 4070 Ti SUPER visível (o script instalou o extra `and-cuda` do TensorFlow, 95 s). Versões: MetaDrive 0.4.3, TensorFlow 2.21.0 (Keras 3.12.4), OpenCV 5.1.0, numpy 2.2.6. A máquina também rodava as simulações do Gazebo nessa hora, então os tempos são um teto.

Os arquivos `faixas_grau2_*` são de 04/12/2026 (entrega final) e estão descritos na seção "Faixas com ajuste de grau 2 na vista de cima", mais abaixo; os demais são os de 23/11.

| Arquivo | O que mostra |
|---|---|
| `reproduzir_tp4_extras_saida.txt` | Saída das duas rodadas do script (sem as linhas de progresso do Keras) |
| `faixas_etapas.jpg` | **Item 3, faixas.** Três frames da câmera sintética do MetaDrive (640×360), cada um em quatro painéis: câmera, (a) HSV + máscara de cor (branco e amarelo, dentro do trapézio da pista), (b) Canny, (c) Hough com as faixas sobrepostas (vermelho: segmentos do `HoughLinesP`; ciano: linhas ajustadas; verde: as duas linhas e a área da faixa do veículo) |
| `faixas_reta.jpg`, `faixas_curva.jpg` | Resultado sobreposto numa reta e numa curva fechada (na curva a reta do Hough não acompanha a pista: é a limitação medida abaixo) |
| `faixas_resumo.json` | 300 frames no mapa `SCSCS`: as duas linhas da faixa do veículo em 86,7% (reta 94/101, curva 131/164, trecho inicial 35/35); erro contra a borda real da faixa no simulador, projetada na imagem a 8, 12 e 18 m: mediana 1,7 px à esquerda e 1,3 px à direita (p90 75 px e 15 px, por causa das curvas); 2,6 ms por frame |
| `formas_etapas.jpg` | **Item 3, formas.** Câmera, Hough Circle no frame inteiro (dispara também no asfalto e nas rodas), Harris no frame inteiro (cantos no carro e nas letras) e o resultado: região pela cor da placa, Hough Circle e Harris na silhueta, forma classificada |
| `formas_circular.jpg`, `formas_losango.jpg` | Resultado numa placa circular (círculo do Hough) e num losango (4 cantos do Harris) |
| `formas_resumo.json` | 250 frames no mapa `SCSS`, 14 placas na cena: 297 aparições com raio aparente ≥ 10 px, forma certa em 275 (92,6%): circular 76/87, losango 62/65, octogonal 61/65, triangular 76/80. Por tamanho: 10–15 px 97/119, acima de 15 px 178/178. 1 falso positivo em 250 frames |
| `dataset_amostras.jpg` | **Item 4, dataset.** Oito amostras de treino por classe (`via_livre`, `obstaculo`, `cruzamento`) |
| `dataset_resumo.json` | 500 frames 320×180, 167 / 167 / 166 por classe; treino 350 (sementes 1000–1025), validação 75 (3000–3008), teste 75 (5000–5006), mapas diferentes em cada partição; 159 obstáculos postos na faixa só para a foto (46 cones, 45 triângulos, 36 barreiras, 32 carros parados) e 8 do próprio trânsito; limiares dos rótulos; 389 s de coleta |
| `dataset_manifesto.csv` | Uma linha por frame: arquivo, partição, classe, semente, passo, origem e tipo do obstáculo, distância ao obstáculo e ao cruzamento, bloco e velocidade. As imagens (7,1 MB) não são versionadas: o script as gera de novo, e o manifesto sai idêntico (mesmo md5 em duas coletas) |
| `cnn_curvas.png` | **Item 4, CNN.** Accuracy e loss de treino e de validação sem e com augmentation, e as duas validações lado a lado (treino na GPU, 60 épocas) |
| `cnn_resumo.txt`, `cnn_resumo.json` | Treino na GPU (27 s + 30 s): métricas com os pesos da melhor época, diferenças entre as variantes e matrizes de confusão no teste |
| `cnn_resumo_cpu.txt` | O mesmo treino na CPU (114 s + 83 s), no venv sem as bibliotecas CUDA: o TensorFlow não acha GPU e o script segue na CPU |
| `cnn_historico.csv` | As quatro curvas, época a época, das duas variantes |
| `cnn_teste_perturbado.jpg` | Doze frames do teste perturbado (rotação de ±15°, zoom de 0,2 e flip sorteados uma vez) |

## Faixas com ajuste de grau 2 na vista de cima (04/12/2026, entrega final)

O retorno do TP4 pediu uma transformação de perspectiva (vista de cima) antes do Hough, ou um ajuste polinomial no lugar da reta, com o percentil 90 medido de novo nas curvas. O `detectar_faixas` ganhou a etapa (d): os segmentos do Hough são levados ao plano do chão por uma homografia (`cv2.getPerspectiveTransform` com quatro pontos do chão, calibrada uma vez), cada linha é ajustada com X = c2·Y² + c1·Y + c0, em metros, e as duas linhas da faixa do veículo são escolhidas no chão. O grau 2 só fica quando baixa o resíduo da reta em pelo menos 3 cm. Os arquivos de 23/11 acima não foram alterados, e `--ajuste reta` roda o pipeline daquela data.

| Arquivo | O que mostra |
|---|---|
| `faixas_grau2_saida.txt` | Saída do `./scripts/reproduzir_tp4_extras.sh faixas` numa cópia limpa (só o script, o `requirements_tp4_extras.txt` e o pacote) e, em seguida, do pipeline do TP4 (`--ajuste reta`) no mesmo mapa e dos dois modos em outros três mapas |
| `faixas_grau2_resumo.json` | Resumo da rodada do script: taxa de quadros com a faixa completa por tipo de bloco, erro em px com a curva e com a reta (no total e por tipo de bloco), quantas linhas ficaram com grau 2 e com grau 1, a homografia e os parâmetros |
| `faixas_grau2_etapas.jpg` | Três quadros em cinco painéis: os quatro de antes e (d) a câmera reprojetada no chão (`cv2.warpPerspective`), com os segmentos do Hough e as curvas ajustadas |
| `faixas_grau2_reta_x_curva.jpg` | O quadro de curva em que os dois modelos mais diferem: as mesmas duas linhas com a reta (à esquerda) e com a curva de grau 2 (no centro), e a vista de cima (à direita). As cruzes amarelas são as bordas reais da faixa a 8, 12 e 18 m |

**Mapa `SCSCS`, semente 0, 300 quadros (o mesmo do TP4):**

| | Reta na imagem (pipeline do TP4) | Grau 2 na vista de cima |
|---|---|---|
| Quadros com as duas linhas da faixa | 260 de 300 (curvas 131 de 164, retas 94 de 101) | 300 de 300 |
| Erro mediano, esquerda / direita | 1,8 / 1,3 px | 1,4 / 0,9 px |
| Percentil 90, esquerda / direita | 75,3 / 15,2 px | 3,3 / 3,5 px |
| Percentil 90 só nas curvas (bloco C) | 100,3 / 47,9 px | 5,1 / 4,4 px |
| Percentil 90 só nas retas (bloco S) | 2,6 / 3,5 px | 2,6 / 2,8 px |
| Medidas, esquerda / direita | 606 / 549 | 627 / 627 |
| Tempo por quadro | 2,1 ms (2,6 ms em 23/11) | 4,0 ms |

A coluna da reta é a rodada de 04/12 com `--ajuste reta` (parte 2 do `faixas_grau2_saida.txt`), que repetiu os números de 23/11 do `faixas_resumo.json`. A simulação não se repete quadro a quadro: o código como estava no commit `d679031`, rodado três vezes em 04/12, deu 75,3, 69,3 e 69,3 px à esquerda, e o código novo com `--ajuste reta` deu esses mesmos dois valores (muda um quadro de curva com a faixa completa). O ajuste novo deu 3,3 px à esquerda e 3,4 ou 3,5 px à direita nas cinco rodadas feitas.

**De onde vinha o erro.** Foram duas causas, e nenhuma das duas mudanças resolve sozinha.

1. **A escolha das linhas.** Nas curvas, a reta levada até a base da imagem apontava para a faixa vizinha, e a faixa do veículo era montada com a linha errada; o erro fica do tamanho de uma faixa na imagem (cerca de 110 px a 18 m e 270 px a 8 m). A primeira versão, que só trocava a reta pelo grau 2, manteve o percentil 90 da esquerda em 77 px. Por isso a escolha também passou para a vista de cima: fica a linha mais próxima de cada lado do carro, 8 m à frente.
2. **O modelo.** Com as mesmas duas linhas escolhidas no chão, mas traçadas com a reta da imagem, o percentil 90 fica em 16,1 px à esquerda e 83,1 px à direita (nas curvas, 48,2 e 145,8 px); de uma rodada para outra, a direita variou de 79 a 92 px. Com a curva de grau 2, fica em 3,3 e 3,5 px.

**Outros três mapas (300 quadros cada), para o resultado não ficar preso a uma pista:**

| Mapa | Faixa completa, TP4 → novo | Percentil 90 esq / dir, TP4 | Novo | Só nas curvas, TP4 | Novo |
|---|---|---|---|---|---|
| `CSCSC`, semente 3 | 251 → 300 de 300 | 87,2 / 39,3 px | 4,0 / 11,3 px | 103,2 / 53,9 px | 6,2 / 15,2 px |
| `SCCSC`, semente 11, tráfego 0,2 | 250 → 273 de 300 | 78,1 / 52,5 px | 5,7 / 34,4 px | 104,7 / 24,6 px | 12,1 / 8,6 px |
| `SXCTS`, semente 7 (41 quadros dentro de cruzamento) | 222 → 225 de 259 | 4,5 / 4,5 px | 3,9 / 4,2 px | 17,5 / 24,6 px | 16,8 / 8,7 px |

**O que continua errado, ou piorou:**

- **Carro na faixa ao lado.** No mapa com tráfego 0,2, o percentil 90 à direita ficou em 34,4 px (52,5 px no pipeline do TP4), e o erro está nos trechos retos: um carro na faixa da direita encobre a linha, e o detector fica com as bordas do carro (a 3,7 m do centro do veículo, em vez de 1,8 m). Nas retas desse mapa o ajuste novo ficou **pior** que o do TP4 no bloco S (114,0 px contra 23,0 px à direita) e igual no trecho inicial (130,9 contra 130,1 px). O pipeline do TP4 não fechava a faixa em 8 dos 51 quadros do bloco S, que ficavam sem medida; o novo fecha nos 51. É provável que parte da diferença venha daí, mas não isolei isso.
- **Curvas com tráfego.** No mesmo mapa, a faixa completa aparece em 145 de 172 quadros de curva (131 no TP4), e não em todos.
- **Troca de faixa.** Enquanto o carro cruza a linha, a faixa em que está o centro dele não é a que o simulador dá como a do veículo, e o erro medido é de uma faixa inteira nos dois modos.
- **Cruzamentos.** No mapa `SXCTS`, nas entradas dos blocos T e X, a faixa completa caiu de 9 para 7 de 17 quadros em cada um. São poucos quadros, e não investiguei.
- **Chão plano e câmera fixa.** A homografia é calibrada uma vez, com quatro pontos do chão projetados pela câmera do simulador; num carro de verdade seriam quatro marcas medidas no chão.
- **Não testado:** reprojetar a imagem inteira antes do Hough (procurar os segmentos já na vista de cima) e ajustar o polinômio direto na imagem.

## O que a comparação com e sem augmentation mostrou

Mesma rede (4 blocos Conv + BatchNormalization, Dense 128, Dropout 0,5; 1,06 milhão de parâmetros), mesmos pesos iniciais, mesmo dataset.

| Rodada | Variante | Treino | Validação | Teste | Teste perturbado | Treino − teste | Loss no teste |
|---|---|---|---|---|---|---|---|
| GPU | sem augmentation | 1,000 | 0,973 | 0,827 | 0,640 | +0,173 | 0,564 |
| GPU | com augmentation | 0,897 | 0,973 | 0,880 | 0,827 | +0,017 | 1,018 |
| CPU | sem augmentation | 0,986 | 0,987 | 0,813 | 0,667 | +0,172 | 0,600 |
| CPU | com augmentation | 0,886 | 0,987 | 0,867 | 0,787 | +0,019 | 0,728 |

- **Menos memorização:** sem augmentation a rede chega a 99–100% no treino e fica 17 pontos acima do teste; com augmentation o treino fica em 89–90% e a diferença para o teste cai para 2 pontos.
- **Teste em pistas novas:** +5,3 pontos nas duas rodadas (62 → 66 e 61 → 65 acertos em 75). É pouco para 75 frames (cada frame vale 1,3 ponto): em outras três rodadas com os mesmos dados e hiperparâmetros a diferença foi +4,0, +2,7 e −2,7.
- **Teste perturbado:** é onde a augmentation rende de verdade, +18,7 e +12,0 pontos. A rede treinada sem augmentation cai para 64–67% quando a imagem vem girada ou com outro zoom.
- **O que piorou:** a loss no teste sobe com augmentation, mesmo com mais acertos, e a curva de validação oscila, caindo a ~0,5 em algumas épocas. Causa provável da oscilação (não isolada num experimento próprio): as médias móveis do BatchNormalization são estimadas nos lotes aumentados e a validação usa imagens limpas.
- A validação satura em 97–99% nas duas variantes; não separa uma da outra.
