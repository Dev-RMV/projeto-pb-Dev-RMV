---
# ═══════════════════════════════════════════════════════════════════════
# METADADOS DO PROJETO — preencha os campos entre aspas. NÃO renomeie chaves.
# Este bloco é lido automaticamente na correção/acompanhamento (YAML válido!).
# ═══════════════════════════════════════════════════════════════════════
aluno: "Rodrigo das Mercês Vianna"
github: "Dev-RMV"
disciplina: "PB Sistemas Robóticos 2026.2"
turma: "GRPEDCR3C1-M1-P1"
projeto: "Robô Sniper"
entregas:
  tp1:   { entregue: true,  branch: "entrega-tp1",   tag: "tp1",   video: "https://www.youtube.com/watch?v=WrpPA5194_8", data: "2026-08-28" }
  tp2:   { entregue: true,  branch: "entrega-tp2",   tag: "tp2",   video: "https://youtu.be/VQyR84piW8Q", data: "2026-09-28" }
  tp3:   { entregue: true,  branch: "entrega-tp3",   tag: "tp3",   video: "", data: "2026-10-27" }
  tp4:   { entregue: true,  branch: "entrega-tp4",   tag: "tp4",   video: "", data: "2026-11-23" }
  tp5:   { entregue: true,  branch: "entrega-tp5",   tag: "tp5",   video: "", data: "2026-11-30" }
  final: { entregue: true,  branch: "entrega-final", tag: "final", video: "", data: "2026-12-04" }
---
# Projeto de Bloco: Sistemas Robóticos — <!-- PB:ALUNO -->Rodrigo das Mercês Vianna<!-- /PB:ALUNO -->

> ⚠️ **Entrega oficial = MOODLE** (ZIP de códigos + PDF + links). **A entrega no GitHub é COMPLEMENTAR e obrigatória** — não é opcional nem mero apoio: o professor corrige o código no estado da sua **branch/tag de entrega**, e a qualidade do repositório é critério de avaliação. Moodle **e** GitHub, sempre os dois. Este é o repositório pessoal do aluno ([github.com/Dev-RMV/projeto-pb-Dev-RMV](https://github.com/Dev-RMV/projeto-pb-Dev-RMV)): o histórico do projeto, as branches e as tags de entrega estão aqui, e não no repositório criado pelo GitHub Classroom na organização da disciplina.

## Identificação
- **Nome:** <!-- PB:ALUNO --> _Rodrigo das Mercês Vianna_
- **Usuário GitHub:** Dev-RMV · **Disciplina:** PB Sistemas Robóticos (GRPEDCR3C1-M1-P1)

## Sobre o projeto
_Robô Sniper: O projeto pretende criar um robô que simula um tanque que atira em alvos (estilo os de competições), num cenário de competição de tiro esportivo/robótico. Para isso, o controle será feito em um grafo ROS2, usando sensores como lidar e câmera, e atuadores como motores e um emissor de luz, que irá acertar a mosca do alvo. Proposta e planejamento completos: [PROJETO.md](PROJETO.md)._

## Como compilar e executar (reprodutibilidade!)
O professor corrige **executando** num clone limpo — mantenha isto funcionando a cada TP:
```bash
./scripts/setup.sh        # dependências além do setup padrão da disciplina
./scripts/reproduzir.sh   # compila, obtém/gera artefatos e roda a demo do TP corrente
```
Demo atual (TP5), em duas partes. **Tudo é simulado**: a montagem física do robô foi descartada (bateria, espaço para os componentes e parte elétrica; ver [docs/decisoes.md](docs/decisoes.md)).

1. **Sistema integrado do Robô Sniper** (`navegacao.launch.py`, um comando): Gazebo Classic 11 com a sala dos alvos, o URDF e o Nav2 sobre o mapa feito com SLAM (AMCL, costmaps, planejador e controlador). O robô patrulha os postos de tiro, desvia de um caixote que não está no mapa, pausa diante de um obstáculo por decisão de uma behavior tree e, em cada posto, detecta o alvo com a câmera e o engaja com a torre. A sessão é gravada com `ros2 bag record`, reproduzida offline e validada, com o gráfico da trajetória em `ros2_ws/log/tp5/`.
2. **Itens do TP5 fora do robô** (`./scripts/reproduzir_tp5_extras.sh`, chamado no fim; `SEM_EXTRAS=1` pula), no pacote `tp5_extras`:
   - `manipulador`: MoveIt 2 no braço Panda com `ros2_control` (`manipulador.launch.py`): Collision Objects, cinemática inversa conferida, três poses destino desviando de um anteparo e pick-and-place de três peças;
   - `drone`: PX4 SITL + Gazebo Classic + MAVROS (`drone.launch.py`): missão de waypoints com desvio de obstáculo pela câmera de profundidade, gravada em `ros2 bag` e analisada;
   - `conducao`: no MetaDrive, 1000 quadros com piloto automático, Behavioral Cloning (CNN em Keras) e PID (`simple-pid`), comparados em 10 episódios;
   - `ppo`: agente PPO (Stable Baselines3) no highway-env por 300 mil passos, avaliado contra duas linhas de base;
   - `comparar`: tabela e gráfico de barras PID × BC × PPO.

Cada etapa roda sozinha (`./scripts/reproduzir_tp5_extras.sh manipulador`); as saídas ficam em `ros2_ws/log/tp5_extras/` e as da rodada do relatório em [`docs/evidencias/tp5/`](docs/evidencias/tp5/LEIAME.md). As demos anteriores continuam em `./scripts/reproduzir_tp4.sh` (navegação + itens do `tp4_extras`), `./scripts/reproduzir_tp3.sh` (bringup com SLAM e segmentação) e `./scripts/reproduzir_tp2.sh`. Comandos manuais e detalhes: [`ros2_ws/src/projeto_bloco/README.md`](ros2_ws/src/projeto_bloco/README.md) (robô) e [`ros2_ws/src/tp5_extras/README.md`](ros2_ws/src/tp5_extras/README.md) (itens do TP5). O relatório da entrega final do Projeto de Bloco está em [`docs/relatorios/`](docs/relatorios/) (`Rodrigo_Vianna_PB.pdf`, gerado de `relatorio_final.html`), ao lado dos relatórios de cada TP, e os slides da apresentação em [`docs/apresentacao/`](docs/apresentacao/).

### Menu de demonstrações (uma opção por pergunta da rubrica)
```bash
python3 scripts/menu.py            # menu interativo; `--listar` mostra as opções e `3.1 e7` roda só essas
```
[`scripts/menu.py`](scripts/menu.py) (só a biblioteca padrão do Python) reúne as demonstrações num menu de terminal:

- **Opções 1.1 a 5.4**, uma para cada uma das 20 perguntas das cinco competências. Cada opção sobe o launch que responde à pergunta com as janelas abertas (Gazebo, RViz2, janelas do OpenCV, `rqt_graph`), roda no terminal os comandos que mostram o que a pergunta pede (`ros2 topic`, `service`, `action`, `param`, `tf2`) e deixa o sistema no ar até o Enter. As perguntas da navegação (4.2 e 5.1) chamam o `reproduzir_tp4.sh` e a parte do robô do `reproduzir.sh` e abrem os gráficos no fim.
- **Opções e1 a e11**, os itens fora do robô: as etapas do `reproduzir_tp4_extras.sh` (faixas, placas, dataset, CNN) e do `reproduzir_tp5_extras.sh` (manipulador, drone, condução, PPO, comparativo), com as figuras geradas abertas no fim.

Ctrl+C interrompe a opção e volta ao menu, que encerra o que subiu. O log completo de cada launch fica em `ros2_ws/log/menu/<opção>/launch.log`. Sem `DISPLAY` as opções sobem sem janelas.

## Fluxo de branches (leia o [consulta/git-cheatsheet.md](consulta/git-cheatsheet.md))
- **`main`** — estado atual e estável do projeto (evolui TP a TP; sempre compilável).
- **`dev`** — onde você trabalha no dia a dia (crie feature branches à vontade a partir dela).
- **`entrega-tpN`** — a **fotografia** de cada entrega: no momento da entrega ela fica **idêntica à `main`** e **não deve ser mais alterada** (vale a data da última alteração). Uma tag `tpN` marca o mesmo commit.
> Rode `./scripts/init-branches.sh` no 1º dia para criar as branches. **Nunca commite direto nas `entrega-*`** — elas só recebem a `main` no momento da entrega.

## Status por TP
| TP | Branch | Tag | Entregue no Moodle | Vídeo (ver ARTEFATOS.md) |
|---|---|---|---|---|
| TP1 | `entrega-tp1` | `tp1` | ✅ 28/08/2026 | ✅ |
| TP2 | `entrega-tp2` | `tp2` | ✅ 28/09/2026 | ✅ |
| TP3 | `entrega-tp3` | `tp3` | ✅ 27/10/2026 | ⬜ (sem vídeo) |
| TP4 | `entrega-tp4` | `tp4` | ✅ 23/11/2026 | ⬜ (sem vídeo) |
| TP5 | `entrega-tp5` | `tp5` | ✅ 30/11/2026 | ⬜ (sem vídeo) |
| Final | `entrega-final` | `final` | ✅ 04/12/2026 | ⬜ (sem vídeo: demonstração ao vivo, pelo `scripts/menu.py`) |

## Estrutura (não desmonte — é avaliada)
`scripts/` (setup, reproduzir, init-branches; em [`scripts/alvos/`](scripts/alvos/README.md), o gerador do dataset e o treino das redes de alvo) · [`ARTEFATOS.md`](ARTEFATOS.md) (links de vídeos/artefatos) · `ros2_ws/src/` (pacotes) · `datasets/` (dataset sintético dos alvos) · `docs/` (relatórios, evidências, apresentação, diário, decisões) · `media/` · `consulta/` (cheatsheets) · `exemplos/` (código-base para adaptar).

## Referências da disciplina
- Material, tutoriais, exemplos e cheatsheets vivos: [PBRoboticos_prof_dacio](https://github.com/Prof-Dacio-INFNET/PBRoboticos_prof_dacio)
- Regras e prazos oficiais: **Moodle** (resumo em [consulta/regras-entrega.md](consulta/regras-entrega.md))
