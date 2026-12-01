# Dataset do Behavioral Cloning

Relato do que ha em `dataset/acoes.csv`.

| item | valor |
|---|---|
| quadros | 1000 |
| episodios (sementes) | 5 (0 a 4) |
| quadros por episodio | 233, 211, 221, 229, 106 |
| piloto | pid (1000 quadros) |
| abs(direcao) < 0.02 | 685 quadros (68%) |
| esquerda (>= 0.02) / direita (<= -0.02) | 61 / 254 |
| direcao: media, minimo, maximo | -0.0092, -0.294, +0.405 |
| angulo das rodas: minimo, maximo | -11.8, +16.2 graus |
| velocidade: media, minimo, maximo | 37.8, 0.0, 40.0 km/h |
| quadros com o volante empurrado pelo coletor | 0 (0%) |
| quadros em que o rotulo difere do volante aplicado | 0 |
| desvio do centro: media de abs, maximo | 0.038 m, 0.44 m |
| quadros a mais de 0,25 m / 0,5 m / 1,0 m do centro | 17 / 0 / 0 |

Distribuicao da direcao (faixas de 0.02):

```
[-0.30, -0.28)     1 
[-0.24, -0.22)     2 
[-0.22, -0.20)     1 
[-0.20, -0.18)     1 
[-0.16, -0.14)     1 
[-0.14, -0.12)     1 
[-0.12, -0.10)     3 
[-0.10, -0.08)     2 
[-0.08, -0.06)   230 #######################
[-0.06, -0.04)     6 #
[-0.04, -0.02)     6 #
[-0.02, +0.00)   502 ##################################################
[+0.00, +0.02)   183 ##################
[+0.02, +0.04)     6 #
[+0.04, +0.06)     2 
[+0.06, +0.08)     2 
[+0.08, +0.10)     6 #
[+0.10, +0.12)    20 ##
[+0.12, +0.14)     7 #
[+0.14, +0.16)     5 
[+0.16, +0.18)     2 
[+0.18, +0.20)     1 
[+0.22, +0.24)     2 
[+0.24, +0.26)     1 
[+0.26, +0.28)     1 
[+0.28, +0.30)     3 
[+0.34, +0.36)     1 
[+0.36, +0.38)     1 
[+0.40, +0.42)     1 
```
