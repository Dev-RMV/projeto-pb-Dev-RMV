# Regua da conducao: bc

Controlador: `bc bc.keras v=40`. Cenario: MetaDrive, mapa SCSCS, 3 faixas, trafego 0, horizonte de 1000 passos. Sementes 100 a 109.

| medida | valor |
|---|---|
| episodios | 10 |
| concluiu (intervalo de 95% de Wilson) | 10/10 (72% a 100%) |
| colidiu | 0/10 (0% a 28%) |
| saiu_da_pista | 0/10 (0% a 28%) |
| vel_media (media ± desvio-padrao) | 38.0 ± 0.3 km/h |
| passos (media ± desvio-padrao) | 441 ± 80 |
| recompensa (media ± desvio-padrao) | 495.7 ± 92.7 |
| fracao_rota (media ± desvio-padrao) | 0.990 ± 0.002 |
| erro_lat_medio_m (media ± desvio-padrao) | 0.084 ± 0.031 m |
| erro_lat_max_m (media ± desvio-padrao) | 0.641 ± 0.317 m |
| var_direcao (media ± desvio-padrao) | 0.0215 ± 0.0024 |

Fim de cada episodio: 100 arrive_dest, 101 arrive_dest, 102 arrive_dest, 103 arrive_dest, 104 arrive_dest, 105 arrive_dest, 106 arrive_dest, 107 arrive_dest, 108 arrive_dest, 109 arrive_dest.

Inferencia da rede: 1.4 ms por quadro (mediana de 4409 quadros, CPU).
