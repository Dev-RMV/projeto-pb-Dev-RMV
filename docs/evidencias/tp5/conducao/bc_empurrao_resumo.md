# Regua da conducao: bc_empurrao

Controlador: `bc bc.keras v=40`. Cenario: MetaDrive, mapa SCSCS, 3 faixas, trafego 0, horizonte de 1000 passos, empurrao de +0.06 no volante do passo 40 ao 49. Sementes 100 a 109.

| medida | valor |
|---|---|
| episodios | 10 |
| concluiu (intervalo de 95% de Wilson) | 10/10 (72% a 100%) |
| colidiu | 0/10 (0% a 28%) |
| saiu_da_pista | 0/10 (0% a 28%) |
| vel_media (media ± desvio-padrao) | 38.0 ± 0.4 km/h |
| passos (media ± desvio-padrao) | 442 ± 80 |
| recompensa (media ± desvio-padrao) | 495.7 ± 92.9 |
| fracao_rota (media ± desvio-padrao) | 0.990 ± 0.003 |
| erro_lat_medio_m (media ± desvio-padrao) | 0.120 ± 0.026 m |
| erro_lat_max_m (media ± desvio-padrao) | 1.354 ± 0.094 m |
| var_direcao (media ± desvio-padrao) | 0.0258 ± 0.0042 |

Fim de cada episodio: 100 arrive_dest, 101 arrive_dest, 102 arrive_dest, 103 arrive_dest, 104 arrive_dest, 105 arrive_dest, 106 arrive_dest, 107 arrive_dest, 108 arrive_dest, 109 arrive_dest.

Inferencia da rede: 1.4 ms por quadro (mediana de 4420 quadros, CPU).
