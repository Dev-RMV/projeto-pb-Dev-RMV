# Regua da conducao: pid_empurrao

Controlador: `pid kp=0.6 ki=0 kd=0.25 olhar=0 v=40`. Cenario: MetaDrive, mapa SCSCS, 3 faixas, trafego 0, horizonte de 1000 passos, empurrao de +0.06 no volante do passo 40 ao 49. Sementes 100 a 109.

| medida | valor |
|---|---|
| episodios | 10 |
| concluiu (intervalo de 95% de Wilson) | 10/10 (72% a 100%) |
| colidiu | 0/10 (0% a 28%) |
| saiu_da_pista | 0/10 (0% a 28%) |
| vel_media (media ± desvio-padrao) | 37.8 ± 0.4 km/h |
| passos (media ± desvio-padrao) | 444 ± 80 |
| recompensa (media ± desvio-padrao) | 495.6 ± 92.6 |
| fracao_rota (media ± desvio-padrao) | 0.990 ± 0.002 |
| erro_lat_medio_m (media ± desvio-padrao) | 0.073 ± 0.006 m |
| erro_lat_max_m (media ± desvio-padrao) | 1.386 ± 0.022 m |
| var_direcao (media ± desvio-padrao) | 0.0127 ± 0.0038 |

Fim de cada episodio: 100 arrive_dest, 101 arrive_dest, 102 arrive_dest, 103 arrive_dest, 104 arrive_dest, 105 arrive_dest, 106 arrive_dest, 107 arrive_dest, 108 arrive_dest, 109 arrive_dest.
