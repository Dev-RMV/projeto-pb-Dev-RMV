"""
Missao de waypoints de um drone PX4 simulado, com desvio de obstaculo pela camera de profundidade.

O no fala com o PX4 pelo MAVROS: le /mavros/state e /mavros/local_position/pose (posicao local
ENU estimada pelo EKF) e comanda o drone no modo OFFBOARD, publicando setpoints de posicao em
/mavros/setpoint_position/local a 20 Hz (o PX4 so entra e so fica no OFFBOARD com esse fluxo no
ar). O setpoint nao pula para o waypoint: anda ate ele na velocidade de cruzeiro e o drone vai
atras, com o nariz (e a camera) apontado para onde voa.

Maquina de estados:

  AGUARDANDO_FCU       espera o MAVROS conectar ao PX4, a posicao local e a camera
  PREPARANDO           pede o modo OFFBOARD e arma os motores (repete a cada 2 s)
  DECOLANDO            sobe na vertical ate altitude_decolagem_m
  GIRANDO              aponta a camera para o proximo waypoint
  VOANDO               leva o setpoint ate o waypoint
  DESVIANDO_SUBIDA     caminho bloqueado: para e sobe ate a camera deixar de ver o obstaculo
  DESVIANDO_TRAVESSIA  passa por cima do obstaculo e volta para VOANDO (desce para o waypoint)
  PAIRANDO             no waypoint: vale como alcancado apos espera_wp_s dentro da tolerancia
  POUSANDO             depois do ultimo waypoint: modo AUTO.LAND ate o PX4 desarmar
  ABORTANDO            algo falhou em voo: pousa onde esta
  CONCLUIDO / FALHOU   fim (codigo de saida 0 / 1)

Desvio em 3D: a cada imagem de profundidade (32FC1, metros) o no pega a menor leitura valida
de uma janela no centro da imagem. Em VOANDO, leitura abaixo de limiar_obstaculo_m = caminho
bloqueado: o setpoint para na horizontal e sobe ate a janela ficar livre, sobe mais folga_m e so
entao avanca, por cima, a distancia lida no bloqueio mais margem_travessia_m; dali o setpoint
volta a descer para a altitude do waypoint. O no nao conhece o obstaculo: so o que a camera ve.

Publica /drone/estado (String, a cada troca e a 2 Hz), /drone/distancia_frontal (Float32, m),
/drone/waypoints (nav_msgs/Path, fixo) e /drone/profundidade_previa (Image mono8 reduzida, 2 Hz:
255 = encostado na camera, 0 = nada ate alcance_m), todos pequenos o bastante para o ros2 bag.

  ros2 launch tp5_extras drone.launch.py                       # simulacao inteira + este no
  ros2 run tp5_extras missao_drone --ros-args --params-file config/drone.yaml -p desviar:=false
"""

import math
import sys
import time

from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import State
from mavros_msgs.srv import CommandBool, SetMode
from nav_msgs.msg import Path
import numpy as np
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile
from sensor_msgs.msg import Image
from std_msgs.msg import Float32, String

PERIODO_S = 0.05             # ciclo de controle e de setpoints: 20 Hz
PERIODO_PEDIDO_S = 2.0       # intervalo entre pedidos repetidos de modo ou de arme
AVANCO_MAX_M = 3.0           # o setpoint nunca fica mais longe do drone do que isto
SEM_IMAGEM_MAX_S = 2.0       # em voo, tempo maximo sem imagem de profundidade
EM_VOO = ('DECOLANDO', 'GIRANDO', 'VOANDO', 'DESVIANDO_SUBIDA', 'DESVIANDO_TRAVESSIA', 'PAIRANDO')
COM_WAYPOINT = EM_VOO[1:]    # estados em que o texto do estado leva "wp=<i>/<n>"


def yaw_de(q):
    """Devolve o angulo de guinada (rad) de um quaternion."""
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def diferenca_angular(a, b):
    """Devolve a - b no intervalo (-pi, pi]."""
    return math.atan2(math.sin(a - b), math.cos(a - b))


def limitar(valor, limite):
    """Corta o valor em +-limite."""
    return max(-limite, min(limite, valor))


class MissaoDrone(Node):
    """Maquina de estados da missao, rodando a 20 Hz sobre os topicos e servicos do MAVROS."""

    PARAMETROS = {
        'waypoints': [12.0, 0.0, 2.5, 12.0, 6.0, 2.5, 0.0, 6.0, 2.5, 0.0, 0.0, 2.5],
        'altitude_decolagem_m': 2.5,
        'velocidade_m_s': 2.0,
        'velocidade_vertical_m_s': 1.0,
        'giro_graus_s': 45.0,
        'tolerancia_m': 0.3,
        'tolerancia_yaw_graus': 10.0,
        'espera_wp_s': 1.0,
        'desviar': True,
        'topico_profundidade': '/camera/depth/image_raw',
        'janela_fracao': 0.2,
        'alcance_m': 10.0,
        'limiar_obstaculo_m': 4.0,
        'histerese_m': 0.5,
        'folga_m': 1.0,
        'margem_travessia_m': 2.0,
        'altitude_max_m': 10.0,
        'previa_largura': 160,
        'previa_hz': 2.0,
        'tempo_max_preparo_s': 90.0,
        'tempo_max_trecho_s': 60.0,
        'tempo_max_pouso_s': 60.0,
    }

    def __init__(self):
        super().__init__('missao_drone')
        for nome, padrao in self.PARAMETROS.items():
            self.declare_parameter(nome, padrao)
        self.p = {nome: self.get_parameter(nome).value for nome in self.PARAMETROS}
        pontos = list(self.p['waypoints'])
        if len(pontos) < 3 or len(pontos) % 3:
            raise ValueError('waypoints: esperado x, y, z de cada ponto (multiplo de 3 valores)')
        self.rota = [tuple(pontos[i:i + 3]) for i in range(0, len(pontos), 3)]

        self.fcu = State()               # ultimo /mavros/state (connected, armed, mode)
        self.pose = None                 # (x, y, z, yaw) do /mavros/local_position/pose
        self.alvo = None                 # [x, y, z, yaw] do setpoint publicado
        self.dist_frontal = self.p['alcance_m']
        self.t_prof = None               # instante da ultima imagem de profundidade
        self.t_previa = 0.0
        self.estado = 'AGUARDANDO_FCU'
        self.codigo = None               # codigo de saida; None enquanto a missao roda
        self.i_wp = 0
        self.destino = self.rota[0]
        self.rumo = 0.0                  # guinada que aponta para o waypoint atual
        self.desvio = None               # (x, y, distancia lida) no inicio do desvio
        self.z_livre = None              # altitude em que a janela ficou livre
        self.n_desvios = 0
        self.t_chegada = 0.0
        self.t_pedido = time.monotonic()
        self.t_fase = time.monotonic()   # inicio da fase em curso, para os tempos maximos
        self.t_ciclo = time.monotonic()
        self.t_telemetria = 0.0
        self.passos = {
            'AGUARDANDO_FCU': self.aguardar_fcu, 'PREPARANDO': self.preparar,
            'DECOLANDO': self.decolar, 'GIRANDO': self.girar, 'VOANDO': self.voar,
            'DESVIANDO_SUBIDA': self.desviar_subindo,
            'DESVIANDO_TRAVESSIA': self.desviar_atravessando, 'PAIRANDO': self.pairar,
            'POUSANDO': self.pousar, 'ABORTANDO': self.pousar,
        }

        fixo = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_setpoint = self.create_publisher(PoseStamped, '/mavros/setpoint_position/local',
                                                  10)
        self.pub_estado = self.create_publisher(String, '/drone/estado', 10)
        self.pub_dist = self.create_publisher(Float32, '/drone/distancia_frontal', 10)
        self.pub_previa = self.create_publisher(Image, '/drone/profundidade_previa', 10)
        self.pub_rota = self.create_publisher(Path, '/drone/waypoints', fixo)
        self.create_subscription(State, '/mavros/state', self.ao_estado_fcu, 10)
        self.create_subscription(PoseStamped, '/mavros/local_position/pose', self.ao_pose,
                                 qos_profile_sensor_data)
        self.create_subscription(Image, self.p['topico_profundidade'], self.ao_profundidade,
                                 qos_profile_sensor_data)
        self.cli_modo = self.create_client(SetMode, '/mavros/set_mode')
        self.cli_arme = self.create_client(CommandBool, '/mavros/cmd/arming')
        self.publicar_rota()
        # timers no relogio monotonico, como os tempos maximos: ajustes do relogio de parede
        # (sincronizacao de hora) nao atrasam nem adiantam o ciclo de controle
        monotonico = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(PERIODO_S, self.ciclo, clock=monotonico)
        self.create_timer(0.5, self.publicar_estado, clock=monotonico)
        rota = ' -> '.join(f'({x:.1f}, {y:.1f}, {z:.1f})' for x, y, z in self.rota)
        self.get_logger().info(
            f"rota de {len(self.rota)} waypoints: {rota}; desvio pela profundidade "
            f"{'LIGADO' if self.p['desviar'] else 'DESLIGADO'} "
            f"(limiar {self.p['limiar_obstaculo_m']} m)")

    # ---------- entradas ----------
    def ao_estado_fcu(self, msg):
        """Guarda o estado do PX4 e registra as trocas de modo e de arme."""
        if (msg.connected, msg.armed, msg.mode) != (self.fcu.connected, self.fcu.armed,
                                                    self.fcu.mode):
            self.get_logger().info(f"PX4: conectado={msg.connected} armado={msg.armed} "
                                   f"modo={msg.mode or '-'}")
        self.fcu = msg

    def ao_pose(self, msg):
        """Guarda a posicao local (ENU, metros) e a guinada do drone."""
        pos = msg.pose.position
        self.pose = (pos.x, pos.y, pos.z, yaw_de(msg.pose.orientation))

    def ao_profundidade(self, msg):
        """Calcula a menor profundidade da janela central e, a previa_hz, publica a previa."""
        if msg.encoding != '32FC1':
            self.get_logger().error(f'profundidade em {msg.encoding}: esperado 32FC1 (metros)',
                                    throttle_duration_sec=5.0)
            return
        img = np.frombuffer(msg.data, dtype=np.float32).reshape(msg.height, msg.step // 4)
        img = img[:, :msg.width]
        alcance = self.p['alcance_m']
        borda_v = int(msg.height * (1.0 - self.p['janela_fracao']) / 2.0)
        borda_h = int(msg.width * (1.0 - self.p['janela_fracao']) / 2.0)
        janela = img[borda_v:msg.height - borda_v, borda_h:msg.width - borda_h]
        validas = janela[np.isfinite(janela) & (janela > 0.0)]
        self.dist_frontal = min(float(validas.min()), alcance) if validas.size else alcance
        self.t_prof = time.monotonic()
        self.pub_dist.publish(Float32(data=self.dist_frontal))
        if self.t_prof - self.t_previa >= 1.0 / self.p['previa_hz']:
            self.t_previa = self.t_prof
            self.publicar_previa(msg, img)

    # ---------- saidas ----------
    def publicar_previa(self, msg, img):
        """Publica a profundidade reduzida em mono8: 255 = perto, 0 = nada ate alcance_m."""
        passo = max(1, msg.width // self.p['previa_largura'])
        pequena = img[::passo, ::passo]
        perto = np.isfinite(pequena) & (pequena > 0.0) & (pequena < self.p['alcance_m'])
        cinza = np.zeros(pequena.shape, dtype=np.uint8)
        cinza[perto] = (255.0 * (1.0 - pequena[perto] / self.p['alcance_m'])).astype(np.uint8)
        previa = Image()
        previa.header = msg.header
        previa.height, previa.width = cinza.shape
        previa.encoding = 'mono8'
        previa.step = previa.width
        previa.data = cinza.tobytes()
        self.pub_previa.publish(previa)

    def publicar_rota(self):
        """Publica os waypoints em /drone/waypoints (fixo: quem assinar depois tambem recebe)."""
        rota = Path()
        rota.header.frame_id = 'map'
        rota.header.stamp = self.get_clock().now().to_msg()
        for x, y, z in self.rota:
            pose = PoseStamped()
            pose.header = rota.header
            pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = x, y, z
            pose.pose.orientation.w = 1.0
            rota.poses.append(pose)
        self.pub_rota.publish(rota)

    def texto_estado(self):
        """Devolve o estado como vai em /drone/estado: "ESTADO" ou "ESTADO wp=<i>/<n>"."""
        if self.estado in COM_WAYPOINT:
            return f'{self.estado} wp={self.i_wp + 1}/{len(self.rota)}'
        return self.estado

    def publicar_estado(self):
        """Publica o estado (timer de 2 Hz e a cada troca) e, a cada 5 s, uma linha de log."""
        self.pub_estado.publish(String(data=self.texto_estado()))
        agora = time.monotonic()
        if self.pose is not None and self.estado in EM_VOO and agora - self.t_telemetria >= 5.0:
            self.t_telemetria = agora
            x, y, z, yaw = self.pose
            self.get_logger().info(
                f'  {self.texto_estado()}: posicao ({x:.2f}, {y:.2f}, {z:.2f}) m, rumo '
                f'{math.degrees(yaw):.0f} graus, profundidade a frente {self.dist_frontal:.2f} m')

    def publicar_setpoint(self):
        """Publica o setpoint de posicao e guinada (o OFFBOARD exige fluxo continuo)."""
        if self.alvo is None:
            return
        msg = PoseStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = self.alvo[:3]
        msg.pose.orientation.z = math.sin(self.alvo[3] / 2.0)
        msg.pose.orientation.w = math.cos(self.alvo[3] / 2.0)
        self.pub_setpoint.publish(msg)

    def pedir_modo(self, modo):
        """Pede um modo de voo ao PX4 pelo servico /mavros/set_mode."""
        if not self.cli_modo.service_is_ready():
            return
        self.get_logger().info(f'pedindo o modo {modo}')
        futuro = self.cli_modo.call_async(SetMode.Request(custom_mode=modo))
        futuro.add_done_callback(lambda f: self.ao_responder(f, f'modo {modo}', 'mode_sent'))

    def pedir_arme(self):
        """Pede para armar os motores pelo servico /mavros/cmd/arming."""
        if not self.cli_arme.service_is_ready():
            return
        self.get_logger().info('pedindo para armar os motores')
        futuro = self.cli_arme.call_async(CommandBool.Request(value=True))
        futuro.add_done_callback(lambda f: self.ao_responder(f, 'arme', 'success'))

    def ao_responder(self, futuro, pedido, campo):
        """Avisa quando o PX4 recusa um pedido (o proximo ciclo de pedidos tenta de novo)."""
        resposta = futuro.result()
        if resposta is None or not getattr(resposta, campo):
            self.get_logger().warn(f'PX4 recusou o pedido de {pedido} (ainda nao esta pronto?)')

    # ---------- utilitarios da maquina de estados ----------
    def mudar(self, estado, detalhe=''):
        """Troca de estado, com uma linha no log e uma mensagem em /drone/estado."""
        self.estado = estado
        self.get_logger().info(f'estado: {self.texto_estado()}'
                               + (f' ({detalhe})' if detalhe else ''))
        self.pub_estado.publish(String(data=self.texto_estado()))

    def terminar(self, estado, codigo):
        """Encerra a missao: o main sai do laco quando o codigo deixa de ser None."""
        self.mudar(estado)
        self.codigo = codigo

    def falhar(self, motivo):
        """Aborta a missao: pousa onde esta, se estiver armado, e termina com codigo 1."""
        self.get_logger().error(f'missao abortada: {motivo}')
        if self.fcu.armed:
            self.t_fase = time.monotonic()
            self.mudar('ABORTANDO')
        else:
            self.terminar('FALHOU', 1)

    def expirou(self, parametro):
        """Diz se a fase em curso passou do tempo maximo dado pelo parametro."""
        return time.monotonic() - self.t_fase > self.p[parametro]

    def distancia_ate(self, ponto):
        """Devolve a distancia 3D (m) do drone ate o ponto (x, y, z)."""
        return math.dist(self.pose[:3], ponto[:3])

    def bloqueado(self):
        """Diz se a camera ve algo a menos de limiar_obstaculo_m na janela central."""
        return self.p['desviar'] and self.dist_frontal < self.p['limiar_obstaculo_m']

    def livre(self):
        """Diz se a janela esta livre, ja com a histerese."""
        return self.dist_frontal >= self.p['limiar_obstaculo_m'] + self.p['histerese_m']

    def mover_alvo(self, x, y, z, dt):
        """Anda com o setpoint em direcao a (x, y, z), sem deixar o drone para tras."""
        if self.distancia_ate(self.alvo) > AVANCO_MAX_M:
            return
        dx, dy = x - self.alvo[0], y - self.alvo[1]
        falta = math.hypot(dx, dy)
        passo = self.p['velocidade_m_s'] * dt
        if falta <= passo:
            self.alvo[0], self.alvo[1] = x, y
        else:
            self.alvo[0] += dx / falta * passo
            self.alvo[1] += dy / falta * passo
        self.alvo[2] += limitar(z - self.alvo[2], self.p['velocidade_vertical_m_s'] * dt)

    def parar_alvo(self):
        """Segura o setpoint horizontal onde o drone esta."""
        self.alvo[0], self.alvo[1] = self.pose[0], self.pose[1]

    def iniciar_wp(self, indice):
        """Comeca o trecho ate o waypoint: primeiro gira para apontar a camera para ele."""
        self.i_wp = indice
        self.destino = self.rota[indice]
        dx, dy = self.destino[0] - self.pose[0], self.destino[1] - self.pose[1]
        if math.hypot(dx, dy) > 0.5:
            self.rumo = math.atan2(dy, dx)
        self.t_fase = time.monotonic()
        x, y, z = self.destino
        self.mudar('GIRANDO', f'waypoint {indice + 1} em ({x:.1f}, {y:.1f}, {z:.1f}), rumo '
                              f'{math.degrees(self.rumo):.0f} graus')

    # ---------- maquina de estados ----------
    def ciclo(self):
        """Roda a 20 Hz: confere as condicoes de voo, avanca o estado e publica o setpoint."""
        agora = time.monotonic()
        dt = min(agora - self.t_ciclo, 4.0 * PERIODO_S)
        self.t_ciclo = agora
        if self.codigo is not None:      # missao encerrada: o main esta saindo
            return
        if self.estado in EM_VOO:
            if not self.fcu.armed or self.fcu.mode != 'OFFBOARD':
                self.falhar(f'o PX4 saiu do voo OFFBOARD (modo {self.fcu.mode}, armado='
                            f'{self.fcu.armed})')
            elif self.p['desviar'] and agora - self.t_prof > SEM_IMAGEM_MAX_S:
                self.falhar(f'sem imagem de profundidade ha {SEM_IMAGEM_MAX_S:.0f} s')
            elif self.expirou('tempo_max_trecho_s'):
                self.falhar(f"{self.texto_estado()} passou de "
                            f"{self.p['tempo_max_trecho_s']:.0f} s")
        if self.codigo is None:
            self.passos[self.estado](agora, dt)
        if self.fcu.mode != 'AUTO.LAND':     # no pouso automatico quem comanda e o PX4
            self.publicar_setpoint()

    def aguardar_fcu(self, agora, dt):
        """Espera o MAVROS conectar ao PX4, a posicao local e a camera de profundidade."""
        if self.pose is not None:
            self.alvo = list(self.pose)
        esperados = {'conexao com o PX4': self.fcu.connected,
                     'posicao local': self.pose is not None,
                     'imagem de profundidade': self.t_prof is not None or not self.p['desviar']}
        if all(esperados.values()):
            self.t_pedido = agora
            self.mudar('PREPARANDO', 'PX4 conectado, posicao local e camera no ar')
        elif self.expirou('tempo_max_preparo_s'):
            self.falhar('sem ' + ', '.join(n for n, ok in esperados.items() if not ok))

    def preparar(self, agora, dt):
        """Pede o OFFBOARD e o arme, com o setpoint parado onde o drone esta."""
        self.alvo = list(self.pose)
        if self.fcu.mode == 'OFFBOARD' and self.fcu.armed:
            self.t_fase = agora
            x, y, z, _ = self.pose
            self.mudar('DECOLANDO', f'de ({x:.2f}, {y:.2f}, {z:.2f}) ate '
                                    f"{self.p['altitude_decolagem_m']} m")
        elif self.expirou('tempo_max_preparo_s'):
            self.falhar(f'o PX4 nao entrou no OFFBOARD armado (modo {self.fcu.mode}, armado='
                        f'{self.fcu.armed})')
        elif agora - self.t_pedido >= PERIODO_PEDIDO_S:
            self.t_pedido = agora
            if self.fcu.mode != 'OFFBOARD':
                self.pedir_modo('OFFBOARD')
            else:
                self.pedir_arme()

    def decolar(self, agora, dt):
        """Sobe na vertical ate a altitude de decolagem."""
        altitude = self.p['altitude_decolagem_m']
        self.mover_alvo(self.alvo[0], self.alvo[1], altitude, dt)
        if abs(self.pose[2] - altitude) < self.p['tolerancia_m']:
            self.iniciar_wp(0)

    def girar(self, agora, dt):
        """Leva a guinada do setpoint ate o rumo do waypoint, a giro_graus_s."""
        falta = diferenca_angular(self.rumo, self.alvo[3])
        passo = math.radians(self.p['giro_graus_s']) * dt
        self.alvo[3] += limitar(falta, passo)
        erro = abs(diferenca_angular(self.rumo, self.pose[3]))
        if abs(falta) <= passo and erro < math.radians(self.p['tolerancia_yaw_graus']):
            self.mudar('VOANDO')

    def voar(self, agora, dt):
        """Leva o setpoint ate o waypoint; com o caminho bloqueado, comeca o desvio."""
        if self.bloqueado():
            self.desvio = (self.pose[0], self.pose[1], self.dist_frontal)
            self.z_livre = None
            self.n_desvios += 1
            self.parar_alvo()
            self.mudar('DESVIANDO_SUBIDA',
                       f'obstaculo a {self.dist_frontal:.2f} m na camera, em '
                       f'({self.pose[0]:.2f}, {self.pose[1]:.2f}, {self.pose[2]:.2f}): subindo')
            return
        self.mover_alvo(*self.destino, dt)
        no_fim = math.dist(self.alvo[:3], self.destino) < 1e-3
        if no_fim and self.distancia_ate(self.destino) < self.p['tolerancia_m']:
            self.t_chegada = agora
            self.mudar('PAIRANDO', f'a {self.distancia_ate(self.destino):.2f} m do waypoint')

    def desviar_subindo(self, agora, dt):
        """Sobe parado ate a janela da camera ficar livre e, depois, mais folga_m."""
        subida = self.p['velocidade_vertical_m_s'] * dt
        if not self.livre():
            self.z_livre = None
            self.alvo[2] = min(self.alvo[2] + subida, self.pose[2] + 1.0)
            if self.alvo[2] > self.p['altitude_max_m']:
                self.falhar(f"obstaculo mais alto que altitude_max_m "
                            f"({self.p['altitude_max_m']} m)")
            return
        if self.z_livre is None:
            self.z_livre = self.pose[2]
            self.get_logger().info(f"  janela livre a {self.z_livre:.2f} m de altitude: subindo "
                                   f"mais {self.p['folga_m']} m de folga")
        z_travessia = self.z_livre + self.p['folga_m']
        self.alvo[2] += limitar(z_travessia - self.alvo[2], subida)
        if self.pose[2] >= z_travessia - 0.1:
            self.mudar('DESVIANDO_TRAVESSIA', f'passando por cima a {self.pose[2]:.2f} m')

    def desviar_atravessando(self, agora, dt):
        """Avanca por cima do obstaculo: distancia lida no bloqueio + margem_travessia_m."""
        if self.bloqueado():
            self.z_livre = None
            self.parar_alvo()
            self.mudar('DESVIANDO_SUBIDA', f'obstaculo de novo a {self.dist_frontal:.2f} m: '
                                           f'subindo mais')
            return
        self.mover_alvo(self.destino[0], self.destino[1], self.alvo[2], dt)
        x0, y0, lida = self.desvio
        andou = math.hypot(self.pose[0] - x0, self.pose[1] - y0)
        falta = math.hypot(self.destino[0] - self.pose[0], self.destino[1] - self.pose[1])
        if andou >= lida + self.p['margem_travessia_m'] or falta < self.p['tolerancia_m']:
            self.mudar('VOANDO', f'obstaculo ultrapassado ({andou:.1f} m desde o bloqueio): '
                                 f'descendo para {self.destino[2]:.1f} m')

    def pairar(self, agora, dt):
        """Conta o waypoint como alcancado apos espera_wp_s seguidos dentro da tolerancia."""
        erro = self.distancia_ate(self.destino)
        if erro >= self.p['tolerancia_m']:
            self.t_chegada = agora       # passou do ponto: a contagem recomeca quando voltar
            return
        if agora - self.t_chegada < self.p['espera_wp_s']:
            return
        self.get_logger().info(f'  waypoint {self.i_wp + 1} alcancado: erro {erro:.2f} m')
        if self.i_wp + 1 < len(self.rota):
            self.iniciar_wp(self.i_wp + 1)
        else:
            self.t_fase = agora
            self.t_pedido = 0.0
            self.mudar('POUSANDO', f'{len(self.rota)} waypoints alcancados, '
                                   f'{self.n_desvios} desvio(s)')

    def pousar(self, agora, dt):
        """Pede o AUTO.LAND e espera o PX4 desarmar no chao (estados POUSANDO e ABORTANDO)."""
        if not self.fcu.armed:
            if self.estado == 'POUSANDO':
                self.get_logger().info('pousado e desarmado: missao concluida')
                self.terminar('CONCLUIDO', 0)
            else:
                self.terminar('FALHOU', 1)
        elif self.expirou('tempo_max_pouso_s'):
            self.get_logger().error(f"o PX4 nao desarmou em {self.p['tempo_max_pouso_s']:.0f} s")
            self.terminar('FALHOU', 1)
        elif self.fcu.mode != 'AUTO.LAND' and agora - self.t_pedido >= PERIODO_PEDIDO_S:
            self.t_pedido = agora
            self.pedir_modo('AUTO.LAND')


def main(args=None):
    """Roda a missao e sai com 0 se ela foi concluida (pousado e desarmado)."""
    rclpy.init(args=args)
    node = MissaoDrone()
    try:
        while rclpy.ok() and node.codigo is None:
            rclpy.spin_once(node, timeout_sec=0.1)
        fim = time.monotonic() + 1.0     # da tempo de o ultimo /drone/estado sair
        while rclpy.ok() and time.monotonic() < fim:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        codigo = node.codigo if node.codigo is not None else 1
        node.destroy_node()
        rclpy.try_shutdown()
    sys.exit(codigo)


if __name__ == '__main__':
    main()
