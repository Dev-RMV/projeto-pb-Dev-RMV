# Navegação com odometria de encoder (04/12/2026, entrega final)

Retorno do TP4: *"o /odom do plugin das esteiras é a pose real do robô [...]. Para a entrega final, navegue com uma odometria com ruído ou com escorregamento [...] e mostre o que o AMCL faz com isso."*

Desde 04/12 o `navegacao.launch.py` sobe o robô com `odometria:=encoder`: o plugin das esteiras publica em `/odom` e no TF `odom → base_footprint` a integração da rotação das rodas (`odometry_source` 0), e não mais a pose do robô no mundo. A pose real sai à parte, em `/pose_real` (plugin `libgazebo_ros_p3d.so`), e só serve para medir. `odometria:=real` volta ao comportamento dos TPs 4 e 5.

Ambiente: WSL2 Ubuntu 22.04, ROS 2 Humble, Gazebo Classic 11, sem janelas. As duas execuções desta pasta são a parte do robô do roteiro, numa cópia do repositório sem `build`, `install` nem `log`:

```
SEM_EXTRAS=1 ./scripts/reproduzir.sh gui:=false rviz:=false                  # esta pasta
SEM_EXTRAS=1 ./scripts/reproduzir.sh gui:=false rviz:=false odometria:=real  # odometria_real/
```

## O que o AMCL faz com o erro da odometria

| Medida (uma patrulha de cada) | Odometria real | Odometria de encoder |
|---|---|---|
| Postos alcançados / disparos | 5 de 5 / 3 de 3 | 5 de 5 / 3 de 3 |
| Percurso (pose real) e duração da patrulha | 9,28 m em 85 s | 9,98 m em 96 s |
| Erro do `/odom` contra a pose real: médio / máximo / no fim | 0 / 0 / 0 m | **0,92 / 1,43 / 1,41 m** |
| Erro de orientação do `/odom`: médio / máximo | 0° / 0° | 13,1° / 30,8° |
| Giro somado: o que as rodas indicam / o que o robô fez | 1011° / 1009° | 1416° / 1191° (19% a mais) |
| Percurso: o que as rodas indicam / o que o robô fez | 9,28 / 9,28 m | 8,88 / 9,98 m |
| **Erro do AMCL contra a pose real: médio / máximo** | 6,4 / 9,7 cm | **7,2 / 13,4 cm** |
| **Erro de orientação do AMCL: médio / máximo** | 0,4° / 1,2° | **2,9° / 7,0°** |
| Chegada aos postos: erro de posição / de orientação | 0,14 a 0,28 m / até 8,6° | 0,10 a 0,26 m / até 8,4° |
| Pausa diante da caixa: parou em / ficou parado | 0,35 s / 2,14 s | 0,21 s / 2,21 s |
| Tempo até o disparo nos três postos de tiro | 1,0; 0,5; 0,7 s | 0,9; 0,7; 0,6 s |
| Validação offline (`analise_bag`) | APROVADO | APROVADO |

A esteira escorrega ao girar, e as rodas indicam cerca de 19% mais giro do que o robô faz. Sem correção, o `/odom` termina a patrulha a 1,4 m da pose real (linha pontilhada verde do `trajetoria.png`). O AMCL absorve esse erro no TF `map → odom`: em posição a estimativa quase não muda (de 6,4 para 7,2 cm em média); em orientação ela piora de 0,4° para 2,9° em média e chega a 7° durante os giros, porque a correção só é refeita quando o filtro atualiza, e entre uma atualização e outra a pose anda com a odometria. O erro de chegada aos postos e o tempo até o disparo ficaram na mesma faixa.

| Arquivo | O que mostra |
|---|---|
| `odometria_x_amcl.png` | **Erro de posição e de orientação no tempo**, da odometria e do AMCL, contra a pose real (gerado pelo `analise_bag` a partir do bag) |
| `trajetoria.png` | Trajetória do bag: pose real, odometria sem correção e estimativa do AMCL sobre o mapa |
| `validacao.txt` / `.json` | Resultado do `analise_bag` (os números da tabela) |
| `patrulha.csv` | Uma linha por posto |
| `pausa_obstaculo.png` | Distância frontal, velocidade e estado da behavior tree no tempo |
| `saida_reproduzir.txt`, `reproduzir.log`, `bag_info.txt` | Saída do roteiro, log de todos os nós e `ros2 bag info` da sessão (o bag, de 11 MB, não está no repositório: o roteiro gera outro a cada execução) |
| `odometria_real/` | A mesma execução com `odometria:=real` |
| `costmap_local_travado.png` | O costmap local (frame `odom`) em oito instantes de uma rodada com os parâmetros antigos, com o robô parado ao lado da caixa (ver abaixo) |

## O que a odometria de encoder quebrou no Nav2, e os três ajustes

Com o `nav2.yaml` do TP5 a patrulha passava na validação, mas o trecho do `vigia_oeste`, o da caixa surpresa, que levava 17 s no TP4 e 18 s no TP5, levou 41,6 s numa rodada e 83,2 s na outra. Gravei um segundo bag com os costmaps e com o plano como o DWB o recorta, e achei três causas:

1. **A correção do AMCL chegava com 1 s de atraso.** O AMCL carimba o `map → odom` no futuro (`transform_tolerance`, 1,0 s), e quem consulta o TF "agora" recebe a correção calculada esse tanto antes. Com a odometria real isso não aparecia, porque a correção quase não muda. Com a de encoder, logo depois da pausa a direção do robô lida no TF errava 8,1° em média e até 12,1°, contra 4,6° e 6,1° com a correção mais nova já publicada.
2. **O DWB recebia o robô ainda apontado para a caixa.** Depois da pausa, o plano novo sai para o lado e contorna a caixa. O Rotation Shim girava o robô até 45° da direção do plano e passava o controle ao DWB, que não tinha arco livre para a frente: girava o robô de volta para a caixa e parava. Numa rodada (já com a tolerância do item 1 em 0,3 s) o comando foi de +0,9 para −1,0 rad/s durante 3 s e depois ficou em zero por 6 s; na de 83 s o robô ficou 65 s ao lado da caixa, com três `Failed to make progress` e quatro pausas (`costmap_local_travado.png`). No costmap local, que vive no frame `odom`, a caixa fica mais larga do que é, porque as marcas feitas durante o giro ficam onde o `odom` estava.
3. **O DWB recortava o plano errado perto do posto.** Ele guarda o plano já percorrido até 1,5 m do robô (metade da janela do costmap local). A 0,4 m do `vigia_oeste`, o início do plano estava a 1,46 m e o desvio da caixa passava de 1,5 m: o recorte caía de 91 poses para 2, que ficavam 1,5 m atrás, e o robô dava meia-volta a 1 rad/s. Isto não depende da odometria; não verifiquei se acontecia antes (nas rodadas dos TPs 4 e 5 o trecho levou de 17 a 18 s).

O item 1 e o item 3 saíram dos bags. No item 2, o comando e a posição do robô são medidos; a explicação (não haver arco livre com a caixa alargada) é a minha leitura do costmap, não foi isolada.

Os ajustes, no `config/nav2.yaml`: `amcl.transform_tolerance` de 1,0 para **0,3 s**; `FollowPath.angular_dist_threshold` de 0,785 para **0,35 rad** (20°); `FollowPath.prune_distance` do padrão (2,0 m) para **1,0 m**. Testei um de cada vez e em pares antes de juntar os três. Todas as 15 patrulhas com odometria de encoder alcançaram os 5 postos, fizeram os 3 disparos e passaram na validação; o que mudou foi o trecho da caixa:

| `nav2.yaml` | Trecho do `vigia_oeste` (s) | Patrulha (s) | Erro do AMCL, médio / máximo (cm) | O que houve |
|---|---|---|---|---|
| do TP5 | 41,6 · 83,2 | 112 · 153 | 6,4 / 11,3 · 8,3 / 14,5 | na primeira, 5 s parado ao lado da caixa e meia-volta perto do posto; na segunda, 65 s ao lado da caixa, 4 pausas e 3 `Failed to make progress` |
| tolerância 0,3 s | 28,2 | 98 | 6,3 / 12,2 | saiu da caixa sem parar; meia-volta perto do posto |
| tolerância 0,3 s + limiar 0,5 rad | 29,7 | 102 | 6,3 / 13,1 | idem |
| limiar 0,5 rad | 16,7 · 39,0 · 45,6 | 86 · 108 · 116 | 6,5 / 12,0 · 7,8 / 13,8 · 6,3 / 13,2 | duas das três com o robô parado ao lado da caixa e uma segunda pausa |
| limiar 0,5 rad + poda 1,0 m | 51,8 · 53,8 | 121 · 123 | 8,4 / 14,8 · 7,8 / 13,9 | sem meia-volta; parado ao lado da caixa, com recuperações do Nav2 |
| tolerância 0,3 s + poda 1,0 m | 17,5 · 30,7 | 87 · 101 | 6,8 / 11,1 · 7,3 / 13,3 | sem meia-volta; na segunda, 11 s parado ao lado da caixa e outra pausa |
| **os três (o que ficou)** | **17,4 · 17,4 · 17,3 · 26,1** | 87 · 88 · 88 · 96 | 6,5 / 11,8 · 6,9 / 13,0 · 7,5 / 14,0 · 7,2 / 13,4 | sem meia-volta, sem recuperações; a de 26,1 s é a desta pasta |
| os três, `odometria:=real` | 16,1 | 85 | 6,4 / 9,7 | `odometria_real/` |

Na execução desta pasta (26,1 s) o Rotation Shim girou o robô para o outro lado ao sair do `posto_alvo_3`, a caixa apareceu 0,3 m mais ao sul e o desvio ficou mais longo; depois da pausa o robô só começou a andar 4,6 s depois de receber o plano novo (nas outras três, 1,3 a 1,4 s).

## O que isto não mostra

- **Uma fonte de erro só.** O erro é o escorregamento das esteiras no modelo de atrito do Gazebo. Não há ruído de encoder, folga nem diferença de diâmetro entre as rodas.
- **Poucas rodadas.** São quatro rodadas com os três ajustes e uma ou duas de cada variante; a simulação não se repete, e uma rodada só não separa duas variantes.
- **A hesitação ao lado da caixa diminuiu, não sumiu**: numa das quatro rodadas o robô ainda demorou 4,6 s para sair, contra 1,3 a 1,4 s nas outras.
- **O mapa não foi refeito.** O SLAM do TP3 (`bringup.launch.py`) continua com a odometria real; não medi o mapeamento com a odometria de encoder.
- **Um traceback no fim do `reproduzir.log`.** Depois de a patrulha terminar e o launch mandar encerrar os nós, o `servidor_engajar` às vezes solta um traceback do `rclpy` (`failed to initialize wait set: the given context is not valid`) e termina limpo em seguida. Apareceu em 4 das 16 rodadas desta noite, incluída a desta pasta; não muda o resultado e não foi corrigido.
- Os gráficos e os números da primeira tabela saem do `analise_bag`, que está no repositório. As medidas do diagnóstico (atraso do TF, recorte do plano, mosaico do costmap) saíram de scripts de teste que leem os bags e não estão no repositório.
