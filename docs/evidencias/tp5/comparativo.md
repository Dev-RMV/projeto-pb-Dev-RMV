# PID x Behavioral Cloning x PPO

Taxas com o intervalo de 95% de Wilson; velocidade: media ± desvio-padrao entre episodios. Cada controlador so se compara com os do mesmo simulador.

| simulador | controlador | episodios (sementes) | concluiu a rota | colidiu | saiu da pista | velocidade media (km/h) |
|---|---|---|---|---|---|---|
| MetaDrive (mapa SCSCS com curvas, 3 faixas, sem tráfego) | PID | 10 (100 a 109) | 10/10 (72% a 100%) | 0/10 (0% a 28%) | 0/10 (0% a 28%) | 38.1 ± 0.3 |
| MetaDrive (mapa SCSCS com curvas, 3 faixas, sem tráfego) | BC | 10 (100 a 109) | 10/10 (72% a 100%) | 0/10 (0% a 28%) | 0/10 (0% a 28%) | 38.0 ± 0.3 |
| MetaDrive (mapa SCSCS com curvas, 3 faixas, sem tráfego) | BC (piloto sem perturbação) | 10 (100 a 109) | 6/10 (31% a 83%) | 0/10 (0% a 28%) | 4/10 (17% a 69%) | 36.9 ± 1.7 |
| MetaDrive (mapa SCSCS com curvas, 3 faixas, sem tráfego) | volante parado | 10 (100 a 109) | 0/10 (0% a 28%) | 0/10 (0% a 28%) | 10/10 (72% a 100%) | 33.9 ± 0.4 |
| highway-env (highway-fast-v0: rodovia reta, 3 faixas, 20 carros) | PPO | 10 (1000 a 1009) | 9/10 (60% a 98%) | 1/10 (2% a 40%) | - | 84.4 ± 6.9 |
| highway-env (highway-fast-v0: rodovia reta, 3 faixas, 20 carros) | IDLE | 10 (1000 a 1009) | 1/10 (2% a 40%) | 9/10 (60% a 98%) | - | 87.4 ± 1.8 |
| highway-env (highway-fast-v0: rodovia reta, 3 faixas, 20 carros) | aleatória | 10 (1000 a 1009) | 0/10 (0% a 28%) | 10/10 (72% a 100%) | - | 89.6 ± 10.3 |

## Pares que estes episodios nao separam

- MetaDrive, "concluiu a rota": PID 10/10 e BC (piloto sem perturbação) 6/10 tem intervalos que se sobrepoem.
- MetaDrive, "saiu da pista": PID 0/10 e BC (piloto sem perturbação) 4/10 tem intervalos que se sobrepoem.
- MetaDrive, "concluiu a rota": BC 10/10 e BC (piloto sem perturbação) 6/10 tem intervalos que se sobrepoem.
- MetaDrive, "saiu da pista": BC 0/10 e BC (piloto sem perturbação) 4/10 tem intervalos que se sobrepoem.
- highway-env, "concluiu a rota": IDLE 1/10 e aleatória 0/10 tem intervalos que se sobrepoem.
- highway-env, "colidiu": IDLE 9/10 e aleatória 10/10 tem intervalos que se sobrepoem.

Contagens iguais (por exemplo 10/10 e 10/10) tambem nao provam que dois controladores sao iguais: dizem que estes episodios nao mostraram diferenca.
