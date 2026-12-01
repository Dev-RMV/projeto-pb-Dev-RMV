# Regua da conducao: pid

Controlador: `pid kp=0.6 ki=0 kd=0.25 olhar=0 v=40`. Cenario: MetaDrive, mapa SCSCS, 3 faixas, trafego 0, horizonte de 1000 passos. Sementes 100 a 109.

| medida | valor |
|---|---|
| episodios | 10 |
| concluiu (intervalo de 95% de Wilson) | 10/10 (72% a 100%) |
| colidiu | 0/10 (0% a 28%) |
| saiu_da_pista | 0/10 (0% a 28%) |
| vel_media (media ± desvio-padrao) | 38.1 ± 0.3 km/h |
| passos (media ± desvio-padrao) | 441 ± 80 |
| recompensa (media ± desvio-padrao) | 495.6 ± 92.7 |
| fracao_rota (media ± desvio-padrao) | 0.990 ± 0.002 |
| erro_lat_medio_m (media ± desvio-padrao) | 0.038 ± 0.003 m |
| erro_lat_max_m (media ± desvio-padrao) | 0.269 ± 0.113 m |
| var_direcao (media ± desvio-padrao) | 0.0051 ± 0.0026 |

Fim de cada episodio: 100 arrive_dest, 101 arrive_dest, 102 arrive_dest, 103 arrive_dest, 104 arrive_dest, 105 arrive_dest, 106 arrive_dest, 107 arrive_dest, 108 arrive_dest, 109 arrive_dest.

# Varredura dos ganhos do PID de direcao

Cada linha: 10 episodios (sementes 100 a 109) no cenario da regua, mapa SCSCS, sem trafego. A ultima coluna repete os episodios com um empurrao de +0.06 no volante do passo 40 ao 49. Ganhos escolhidos: Kp 0.6, Ki 0, Kd 0.25, olhar 0 m, 40 km/h.

| grupo | Kp | Ki | Kd | olhar (m) | alvo (km/h) | concluiu | saiu | vel. media (km/h) | erro lateral medio (m) | erro lateral max. (m) | var. direcao | erro max. com empurrao (m) |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| so proporcional | 0.2 | 0 | 0 | 0 | 40 | 0/10 | 10/10 | 35.5 | 0.524 | 3.46 | 0.0201 | 3.65 (0/10 concluiram) |
| so proporcional | 0.6 | 0 | 0 | 0 | 40 | 0/10 | 10/10 | 33.8 | 0.403 | 3.37 | 0.0374 | 3.59 (0/10 concluiram) |
| so proporcional | 1 | 0 | 0 | 0 | 40 | 0/10 | 10/10 | 32.9 | 0.432 | 3.18 | 0.0423 | 3.09 (0/10 concluiram) |
| proporcional + derivativo | 0.2 | 0 | 0.1 | 0 | 40 | 10/10 | 0/10 | 38.1 | 0.108 | 0.66 | 0.0019 | 1.34 (10/10 concluiram) |
| proporcional + derivativo | 0.4 | 0 | 0.2 | 0 | 40 | 10/10 | 0/10 | 38.1 | 0.054 | 0.33 | 0.0030 | 1.36 (10/10 concluiram) |
| proporcional + derivativo **(escolhido)** | 0.6 | 0 | 0.25 | 0 | 40 | 10/10 | 0/10 | 38.1 | 0.038 | 0.27 | 0.0051 | 1.39 (10/10 concluiram) |
| proporcional + derivativo | 0.8 | 0 | 0.3 | 0 | 40 | 10/10 | 0/10 | 38.0 | 0.030 | 0.24 | 0.0090 | 1.39 (10/10 concluiram) |
| proporcional + derivativo | 1 | 0 | 0.4 | 0 | 40 | 10/10 | 0/10 | 37.5 | 0.035 | 0.25 | 0.0797 | 1.39 (10/10 concluiram) |
| derivativo demais | 0.6 | 0 | 0.6 | 0 | 40 | 10/10 | 0/10 | 36.7 | 0.070 | 0.40 | 0.1399 | 1.39 (10/10 concluiram) |
| com integral | 0.6 | 0.02 | 0.25 | 0 | 40 | 10/10 | 0/10 | 38.1 | 0.043 | 0.28 | 0.0051 | 1.39 (10/10 concluiram) |
| com integral | 0.6 | 0.1 | 0.25 | 0 | 40 | 10/10 | 0/10 | 38.1 | 0.044 | 0.28 | 0.0053 | 1.39 (10/10 concluiram) |
| termo de rumo no lugar do derivativo | 0.5 | 0 | 0 | 5 | 40 | 10/10 | 0/10 | 38.0 | 0.021 | 0.24 | 0.0100 | 1.38 (10/10 concluiram) |
| outras velocidades | 0.6 | 0 | 0.25 | 0 | 30 | 10/10 | 0/10 | 29.2 | 0.036 | 0.21 | 0.0017 | 0.77 (10/10 concluiram) |
| outras velocidades | 0.6 | 0 | 0.25 | 0 | 50 | 10/10 | 0/10 | 45.7 | 0.095 | 1.13 | 0.0260 | 2.09 (10/10 concluiram) |
| outras velocidades | 0.6 | 0 | 0.25 | 0 | 60 | 3/10 | 7/10 | 49.7 | 0.201 | 3.14 | 0.0630 | 3.22 (4/10 concluiram) |
