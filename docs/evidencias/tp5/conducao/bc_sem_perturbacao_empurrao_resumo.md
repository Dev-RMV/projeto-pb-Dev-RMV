# Regua da conducao: bc_sem_perturbacao_empurrao

Controlador: `bc bc.keras v=40`. Cenario: MetaDrive, mapa SCSCS, 3 faixas, trafego 0, horizonte de 1000 passos, empurrao de +0.06 no volante do passo 40 ao 49. Sementes 100 a 109.

| medida | valor |
|---|---|
| episodios | 10 |
| concluiu (intervalo de 95% de Wilson) | 0/10 (0% a 28%) |
| colidiu | 0/10 (0% a 28%) |
| saiu_da_pista | 10/10 (72% a 100%) |
| vel_media (media ± desvio-padrao) | 34.0 ± 0.5 km/h |
| passos (media ± desvio-padrao) | 134 ± 13 |
| recompensa (media ± desvio-padrao) | 125.2 ± 14.3 |
| fracao_rota (media ± desvio-padrao) | 0.279 ± 0.045 |
| erro_lat_medio_m (media ± desvio-padrao) | 2.010 ± 0.167 m |
| erro_lat_max_m (media ± desvio-padrao) | 3.963 ± 0.152 m |
| var_direcao (media ± desvio-padrao) | 0.0093 ± 0.0018 |

Fim de cada episodio: 100 out_of_road, 101 out_of_road, 102 out_of_road, 103 out_of_road, 104 out_of_road, 105 out_of_road, 106 out_of_road, 107 out_of_road, 108 out_of_road, 109 out_of_road.

Inferencia da rede: 1.5 ms por quadro (mediana de 1345 quadros, CPU).
