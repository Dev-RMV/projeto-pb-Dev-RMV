# Regua da conducao: constante

Controlador: `constante direcao=0 v=40`. Cenario: MetaDrive, mapa SCSCS, 3 faixas, trafego 0, horizonte de 1000 passos. Sementes 100 a 109.

| medida | valor |
|---|---|
| episodios | 10 |
| concluiu (intervalo de 95% de Wilson) | 0/10 (0% a 28%) |
| colidiu | 0/10 (0% a 28%) |
| saiu_da_pista | 10/10 (72% a 100%) |
| vel_media (media ± desvio-padrao) | 33.9 ± 0.4 km/h |
| passos (media ± desvio-padrao) | 132 ± 12 |
| recompensa (media ± desvio-padrao) | 122.3 ± 13.6 |
| fracao_rota (media ± desvio-padrao) | 0.273 ± 0.038 |
| erro_lat_medio_m (media ± desvio-padrao) | 0.162 ± 0.028 m |
| erro_lat_max_m (media ± desvio-padrao) | 3.559 ± 0.172 m |
| var_direcao (media ± desvio-padrao) | 0.0000 ± 0.0000 |

Fim de cada episodio: 100 out_of_road, 101 out_of_road, 102 out_of_road, 103 out_of_road, 104 out_of_road, 105 out_of_road, 106 out_of_road, 107 out_of_road, 108 out_of_road, 109 out_of_road.
