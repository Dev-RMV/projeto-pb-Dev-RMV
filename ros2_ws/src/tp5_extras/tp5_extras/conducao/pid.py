"""
Controladores de direcao que nao aprendem: o PID (simple-pid) e o volante parado.

O PID nao olha a imagem: ele le do simulador onde o carro esta em relacao a faixa. E o que um
controle classico faz com percepcao perfeita, e por isso serve de referencia para a rede do
Behavioral Cloning, que so tem a camera.

    desvio  (m)    positivo = carro a esquerda do centro da faixa
    rumo    (rad)  positivo = carro apontando para a esquerda da faixa
    medida  = desvio + olhar * sin(rumo)      desvio previsto `olhar` metros a frente
    direcao = PID(medida, dt=0,1 s)           setpoint 0, saida limitada a [-1, 1]

O padrao e o PID classico sobre o desvio (`olhar` = 0): o proporcional puxa o carro para o
centro e o derivativo (o simple-pid deriva a MEDIDA, a 0,1 s por passo) amortece. Sem o
derivativo nenhum Kp serve: o volante muda o rumo, o rumo muda o desvio, e o P so descobre que
passou do centro depois de passar; a oscilacao cresce ate o carro sair da pista. O integral
ficou em zero: na varredura ele so acrescentou sobressinal na entrada e na saida das curvas.
Com `olhar` > 0 o termo de rumo faz o papel do derivativo, calculado do estado: como
d(desvio)/dt = v * sin(rumo), somar olhar * sin(rumo) equivale a um Kd de Kp * olhar / v.

O `dt` passado ao simple-pid e o do simulador (0,1 s por passo). Sem ele a biblioteca usa o
relogio do computador, e o mesmo ganho dirige diferente conforme a maquina desenha mais rapido
ou mais devagar.

O ACELERADOR e um proporcional sobre a velocidade, o mesmo para todos os controladores: a
comparacao mede a direcao. Os ganhos sairam da varredura do `avaliar_conducao --varrer`
(tabela em docs/evidencias/tp5/conducao/pid_varredura.md).
"""

import math

from tp5_extras.conducao.estrada import DT_S, erros_da_faixa

KP = 0.6
KI = 0.0
KD = 0.25
OLHAR_M = 0.0                    # 0 = PID so sobre o desvio lateral
VEL_ALVO_KMH = 40.0
K_VEL = 0.1                      # 10 km/h abaixo do alvo = acelerador todo


def acelerador(vel_kmh, alvo_kmh=VEL_ALVO_KMH, ganho=K_VEL):
    """Devolve o acelerador proporcional, saturado em [-1, 1] (negativo e freio)."""
    return max(-1.0, min(1.0, ganho * (alvo_kmh - vel_kmh)))


class PilotoPID:
    """PID de direcao sobre o estado do simulador; `agir` devolve (direcao, acelerador)."""

    def __init__(self, kp=KP, ki=KI, kd=KD, olhar=OLHAR_M, vel_alvo=VEL_ALVO_KMH):
        from simple_pid import PID

        self.olhar = float(olhar)
        self.vel_alvo = float(vel_alvo)
        self.nome = 'pid kp=%g ki=%g kd=%g olhar=%g v=%g' % (kp, ki, kd, olhar, vel_alvo)
        # sample_time=None: recalcula a cada chamada (o tempo e o dt do simulador)
        self.pid = PID(kp, ki, kd, setpoint=0.0, output_limits=(-1.0, 1.0), sample_time=None)

    def reiniciar(self):
        """Zera o integral e o derivativo no comeco de cada episodio."""
        self.pid.reset()

    def agir(self, env, obs):
        """Calcula a acao a partir do estado do carro (a observacao nao e usada)."""
        carro = env.agent
        desvio, rumo = erros_da_faixa(carro)
        medida = desvio + self.olhar * math.sin(rumo)
        return float(self.pid(medida, dt=DT_S)), acelerador(carro.speed_km_h, self.vel_alvo)


class PilotoConstante:
    """Volante parado num valor so: a linha de base de quem nao decide nada."""

    def __init__(self, direcao=0.0, vel_alvo=VEL_ALVO_KMH):
        self.direcao = float(direcao)
        self.vel_alvo = float(vel_alvo)
        self.nome = 'constante direcao=%g v=%g' % (direcao, vel_alvo)

    def reiniciar(self):
        """Nao ha estado para zerar."""

    def agir(self, env, obs):
        """Devolve sempre a mesma direcao, com o acelerador comum."""
        return self.direcao, acelerador(env.agent.speed_km_h, self.vel_alvo)
