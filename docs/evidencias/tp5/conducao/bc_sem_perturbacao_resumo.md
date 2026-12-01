# Regua da conducao: bc_sem_perturbacao

Controlador: `bc bc.keras v=40`. Cenario: MetaDrive, mapa SCSCS, 3 faixas, trafego 0, horizonte de 1000 passos. Sementes 100 a 109.

| medida | valor |
|---|---|
| episodios | 10 |
| concluiu (intervalo de 95% de Wilson) | 6/10 (31% a 83%) |
| colidiu | 0/10 (0% a 28%) |
| saiu_da_pista | 4/10 (17% a 69%) |
| vel_media (media ± desvio-padrao) | 36.9 ± 1.7 km/h |
| passos (media ± desvio-padrao) | 321 ± 138 |
| recompensa (media ± desvio-padrao) | 350.8 ± 167.6 |
| fracao_rota (media ± desvio-padrao) | 0.729 ± 0.337 |
| erro_lat_medio_m (media ± desvio-padrao) | 0.155 ± 0.084 m |
| erro_lat_max_m (media ± desvio-padrao) | 1.941 ± 1.613 m |
| var_direcao (media ± desvio-padrao) | 0.0064 ± 0.0006 |

Fim de cada episodio: 100 arrive_dest, 101 arrive_dest, 102 arrive_dest, 103 out_of_road, 104 arrive_dest, 105 arrive_dest, 106 out_of_road, 107 out_of_road, 108 arrive_dest, 109 out_of_road.

Inferencia da rede: 1.5 ms por quadro (mediana de 3213 quadros, CPU).
