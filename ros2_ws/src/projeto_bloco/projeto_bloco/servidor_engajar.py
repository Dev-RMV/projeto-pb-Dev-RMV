"""
Action server /engajar_alvo: mira a torre pan/tilt num alvo e "dispara" o emissor de luz.

Tarefa central do Robo Sniper (projeto_bloco_interfaces/action/EngajarAlvo). A cada ciclo de
controle (taxa_controle_hz):
  1. escolhe o alvo em /vision/deteccoes: classe pedida e confianca >= confianca_min; o mesmo id
     do ciclo anterior se ainda visivel, senao o mais proximo da mira. Usa o centro filtrado pelo
     Kalman projetado para o instante atual com a velocidade estimada (compensa a latencia) e,
     se o alvo sumir por menos de tempo_perda_s, segue so com essa predicao (sem disparar);
  2. converte o ponto em angulos pan/tilt da torre (camera pinhole com campo de visao hfov_graus)
     e move a torre na direcao deles: velocidade = kp * erro angular + feedforward da velocidade
     angular do alvo (vinda da velocidade do Kalman; sem ele um controle so proporcional fica
     sempre atrasado de v/kp num alvo em movimento), limitada a vel_max_graus_s e aos limites das
     juntas do URDF;
  3. erro de mira = distancia (px) entre o ponto em que a linha do cano cruza o plano do alvo e o
     alvo. Com erro <= tolerancia_px por tempo_travar_s seguidos: DISPARO (alvo publicado em
     /arma/disparo).
Feedback a cada ciclo; cancelamento, timeout e desarme encerram o goal com as metricas ate ali.
Um goal por vez: chegando outro com um engajamento em curso, ele e rejeitado.

Paralaxe entre a camera e a torre (parametro compensar_paralaxe): no URDF o eixo de tilt fica
atras e acima da camera (torre_atras_m, torre_acima_m), entao o cano paralelo a linha camera-alvo
passa acima do alvo. Com a distancia do alvo a conta sai do eixo de tilt, e o cano aponta para o
centro. A distancia vem do lidar: os feixes do /scan sao projetados na imagem (o lidar fica
lidar_atras_m atras da camera) e vale a mediana dos que caem na metade central da caixa da
deteccao; o log de cada goal traz a distancia usada. Sem /scan (tp2.launch.py, sobre video), camera
e torre sao tratadas como no mesmo ponto (alvo distante); com /scan mas sem feixe no alvo tambem,
e o log do goal avisa.

Servico /arma/controle (ControleArma): trava de seguranca. Desarmada, a action rejeita goals;
desarmar durante um engajamento aborta o goal.

Para onde vao os angulos da torre (parametro comandar_controlador):
  false (padrao; tp2.launch.py, sem Gazebo): o no publica /torre/joint_states e o URDF se move no
        RViz pelo joint_state_publisher + robot_state_publisher;
  true  (bringup.launch.py e navegacao.launch.py, com Gazebo): o no manda [pan, tilt] em rad ao
        controlador de posicao do ros2_control (/controlador_torre/commands) e a torre gira no
        Gazebo. /torre/joint_states nao e publicado: as juntas chegam ao /joint_states medidas
        pelo joint_state_broadcaster. O no le essa medida e, ao fim de cada goal, registra no log
        o quanto a junta se afastou do comando.
Publica tambem /torre/visao (imagem da camera com a mira, o alvo e o estado). Parametros em
config/params.yaml; os do goal e do controle sao lidos a cada goal, entao `ros2 param set` vale a
partir do goal seguinte (comandar_controlador so e lido na partida do no).
"""

import math
import signal
import statistics
import threading
import time

import cv2
import rclpy
from cv_bridge import CvBridge
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image, JointState, LaserScan
from std_msgs.msg import Float64MultiArray

from projeto_bloco_interfaces.action import EngajarAlvo
from projeto_bloco_interfaces.msg import DeteccaoArray, DeteccaoObj
from projeto_bloco_interfaces.srv import ControleArma

JUNTAS = ['torre_pan_joint', 'torre_tilt_joint']      # nomes das juntas no URDF
# torre no Gazebo (ros2_control); os nomes vem de
# projeto_bloco_description/config/torre_controladores.yaml
TOPICO_COMANDO = '/controlador_torre/commands'                # [pan, tilt] em rad, ordem de JUNTAS
TOPICO_JUNTAS_MEDIDAS = '/joint_state_broadcaster/joint_states'   # posicao lida do Gazebo
DESVIO_AVISO_GRAUS = 2.0      # junta mais longe do comando que isso no fim do goal: aviso no log
SCAN_VALIDADE_S = 1.0         # /scan mais velho que isso nao vale como distancia do alvo
DT_FEEDFORWARD_S = 0.01       # passo da derivada numerica dos angulos do alvo (feedforward)
# imagem anotada: confiavel atende assinantes reliable (RViz) e best effort (rqt_image_view)
QOS_VISUALIZACAO = QoSProfile(depth=2, reliability=ReliabilityPolicy.RELIABLE)
CORES = {'OCIOSO': (160, 160, 160), 'PROCURANDO': (200, 200, 0), 'MIRANDO': (0, 220, 255),
         'TRAVADO': (0, 140, 255), 'DISPARO': (0, 0, 255)}


def limitar(v, lo, hi):
    return max(lo, min(hi, v))


def segundos(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


class ServidorEngajar(Node):

    PARAMETROS = {
        'taxa_controle_hz': 10.0,    # ciclos de controle (e de feedback) por segundo
        'hfov_graus': 70.0,          # campo de visao horizontal da camera
        'kp': 4.0,                   # ganho proporcional da torre (1/s)
        'vel_max_graus_s': 90.0,     # velocidade maxima de cada junta
        'pan_limite_graus': 170.0,   # limites das juntas (iguais aos do URDF)
        'tilt_min_graus': -40.0,     # tilt negativo = cano para cima
        'tilt_max_graus': 20.0,
        'tempo_perda_s': 0.5,        # alvo sumido por menos que isso: segue a predicao do Kalman
        'confianca_min': 0.5,        # padroes dos campos do goal enviados com 0
        'tolerancia_px': 15.0,
        'tempo_travar_s': 0.5,
        'tempo_max_s': 30.0,
        'armada_inicial': False,     # trava de seguranca comeca fechada
        'taxa_visao_hz': 10.0,       # publicacao de /torre/visao
        'show': False,               # janela cv2.imshow com a mira
        'comandar_controlador': False,   # true = torre no Gazebo pelo ros2_control (ver o topo)
        'compensar_paralaxe': True,  # mira a partir do eixo de tilt, com a distancia lida do /scan
        'torre_atras_m': 0.12,       # eixo de tilt em relacao a camera (URDF): atras e acima dela
        'torre_acima_m': 0.09,
        'lidar_atras_m': 0.23,       # lidar em relacao a camera (URDF)
    }

    def __init__(self):
        super().__init__('servidor_engajar')
        for nome, padrao in self.PARAMETROS.items():
            self.declare_parameter(nome, padrao)

        self.lock = threading.Lock()
        self.pan = self.tilt = 0.0                       # rad
        self.armada = bool(self.param('armada_inicial'))
        self.ocupado = False
        self.deteccoes = None                            # ultimo DeteccaoArray
        self.frame = None                                # ultimo Image da camera
        self.scan, self.t_scan = None, 0.0               # ultimo LaserScan e quando chegou
        self.dist = None                                 # distancia (m) do ultimo alvo medido
        self.desloc = (0.0, 0.0)                         # eixo de tilt atras e acima da camera (m)
        self.hud = {'estado': 'OCIOSO', 'alvo': None, 'uv': None, 'erro': -1.0,
                    'progresso': 0.0, 't_disparo': -1e9}
        self.bridge = CvBridge()
        self.img_janela = None                           # mostrada pela thread principal (main)

        self.create_subscription(DeteccaoArray, '/vision/deteccoes', self.ao_receber_deteccoes, 10)
        self.create_subscription(Image, '/camera/image_raw', self.ao_receber_frame,
                                 qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/scan', self.ao_receber_scan, qos_profile_sensor_data)
        self.comandar = bool(self.param('comandar_controlador'))
        self.medida = None                               # [pan, tilt] (rad) lidos do Gazebo
        if self.comandar:
            # torre no Gazebo: o comando vai ao controlador de posicao e as juntas voltam medidas.
            # O timer repete o ultimo comando: o controlador pode ser ativado depois deste no
            self.pub_comando = self.create_publisher(Float64MultiArray, TOPICO_COMANDO, 10)
            self.create_subscription(JointState, TOPICO_JUNTAS_MEDIDAS, self.ao_receber_juntas, 10)
            self.create_timer(0.05, self.publicar_comando)
        else:
            self.pub_juntas = self.create_publisher(JointState, '/torre/joint_states', 10)
            self.create_timer(0.05, self.publicar_juntas)
        self.pub_visao = self.create_publisher(Image, '/torre/visao', QOS_VISUALIZACAO)
        self.pub_disparo = self.create_publisher(DeteccaoObj, '/arma/disparo', 10)
        self.create_service(ControleArma, '/arma/controle', self.controlar_arma)
        self.create_timer(1.0 / self.param('taxa_visao_hz'), self.publicar_visao)
        self.action = ActionServer(
            self, EngajarAlvo, '/engajar_alvo', execute_callback=self.executar,
            goal_callback=self.ao_receber_goal, cancel_callback=self.ao_pedir_cancelamento,
            callback_group=ReentrantCallbackGroup())
        self.get_logger().info(
            '/engajar_alvo e /arma/controle prontos; arma '
            f"{'ARMADA' if self.armada else 'DESARMADA'} (ros2 service call /arma/controle "
            'projeto_bloco_interfaces/srv/ControleArma "{armar: true}")')
        self.get_logger().info(
            f'torre no Gazebo: comando de posicao em {TOPICO_COMANDO} (ros2_control)'
            if self.comandar else 'torre sem Gazebo: juntas publicadas em /torre/joint_states')

    def param(self, nome):
        return self.get_parameter(nome).value

    # ---------- entradas ----------
    def ao_receber_deteccoes(self, msg):
        with self.lock:
            self.deteccoes = msg

    def ao_receber_frame(self, msg):
        self.frame = msg

    def ao_receber_scan(self, msg):
        self.scan, self.t_scan = msg, time.monotonic()

    def ao_receber_juntas(self, msg):
        """Posicao das juntas da torre lida do Gazebo pelo joint_state_broadcaster."""
        try:
            self.medida = [msg.position[msg.name.index(j)] for j in JUNTAS]
        except (ValueError, IndexError):
            pass

    def controlar_arma(self, req, resp):
        with self.lock:
            self.armada = bool(req.armar)
            ocupado = self.ocupado
        resp.sucesso = True
        resp.armada = self.armada
        if self.armada:
            resp.mensagem = 'arma ARMADA: goals de /engajar_alvo liberados'
        else:
            resp.mensagem = 'arma DESARMADA' + (': engajamento em curso sera abortado'
                                                if ocupado else '')
        self.get_logger().info(f'/arma/controle -> {resp.mensagem}')
        return resp

    # ---------- action ----------
    def ao_receber_goal(self, goal):
        with self.lock:
            if not self.armada:
                motivo = 'arma desarmada (chame /arma/controle com armar: true)'
            elif self.ocupado:
                motivo = 'ja existe um engajamento em curso'
            else:
                self.ocupado = True
                motivo = None
        if motivo:
            self.get_logger().warn(f'goal "{goal.classe}" REJEITADO: {motivo}')
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def ao_pedir_cancelamento(self, goal_handle):
        self.get_logger().info('cancelamento pedido pelo cliente: aceito')
        return CancelResponse.ACCEPT

    def geometria(self, largura, altura):
        """Distancia focal (px) do modelo pinhole e centro da imagem."""
        f = (largura / 2) / math.tan(math.radians(self.param('hfov_graus')) / 2)
        return f, largura / 2, altura / 2

    # Geometria da mira, em coordenadas normalizadas da camera (xn para a direita, yn para baixo,
    # profundidade 1). O alvo visto em (xn, yn) a `dist` m da camera fica, a partir do eixo de
    # tilt (que esta `atras` e `acima` da camera, sobre o eixo de pan):
    #   frente = dist + atras     lado = -xn * dist (esquerda +)     baixo = yn * dist + acima
    # Sem distancia (dist None) o alvo e tratado como distante: atras = acima = 0.
    def angulos_alvo(self, xn, yn, dist):
        """Pan e tilt (rad) que poem o cano na linha do eixo de tilt ate o alvo."""
        atras, acima = self.desloc if dist else (0.0, 0.0)
        dist = dist or 1.0
        frente, lado = dist + atras, -xn * dist
        return math.atan2(lado, frente), math.atan2(yn * dist + acima, math.hypot(frente, lado))

    def mira_px(self, pan, tilt, f, u0, v0, dist=None):
        """
        Pixel em que a linha do cano cruza o plano do alvo, a `dist` m da camera.

        Inversa de angulos_alvo (pan + = esquerda, tilt + = baixo, como no URDF).
        """
        atras, acima = self.desloc if dist else (0.0, 0.0)
        dist = dist or 1.0
        k = (dist + atras) / dist
        return (u0 - f * k * math.tan(pan),
                v0 + f * (k * math.tan(tilt) / math.cos(pan) - acima / dist))

    def distancia_alvo(self, u, largura_px, f, u0, lidar_atras):
        """
        Distancia (m) do alvo a frente da camera, medida pelo lidar; None sem leitura.

        Cada feixe do /scan vira um ponto no plano do lidar e a coluna da imagem em que ele
        aparece; os que caem na metade central da caixa do alvo (centro u, largura largura_px)
        bateram nele, e a distancia e a mediana da profundidade desses pontos.
        """
        scan = self.scan
        if scan is None or time.monotonic() - self.t_scan > SCAN_VALIDADE_S:
            return None
        profundidades = []
        for i, r in enumerate(scan.ranges):
            if not (scan.range_min <= r <= scan.range_max):      # inf e nan ficam de fora
                continue
            ang = scan.angle_min + i * scan.angle_increment
            frente = r * math.cos(ang) - lidar_atras             # a frente da camera
            if frente > 0.05 and abs(u0 - f * r * math.sin(ang) / frente - u) <= largura_px / 4:
                profundidades.append(frente)
        return statistics.median(profundidades) if profundidades else None

    @staticmethod
    def escolher_alvo(dets, classe, conf_min, id_atual, mira):
        cands = [d for d in dets.deteccoes
                 if (not classe or d.classe == classe) and d.confianca >= conf_min]
        for d in cands:
            if d.id == id_atual:
                return d
        return min(cands, key=lambda d: math.hypot(d.cx - mira[0], d.cy - mira[1]),
                   default=None)

    def executar(self, gh):
        g = gh.request
        classe = g.classe
        conf_min = g.confianca_min or self.param('confianca_min')
        tol = g.tolerancia_px or self.param('tolerancia_px')
        t_travar = g.tempo_travar_s or self.param('tempo_travar_s')
        t_max = g.tempo_max_s or self.param('tempo_max_s')
        dt = 1.0 / self.param('taxa_controle_hz')
        kp, vmax = self.param('kp'), math.radians(self.param('vel_max_graus_s'))
        pan_lim = math.radians(self.param('pan_limite_graus'))
        tilt_lim = (math.radians(self.param('tilt_min_graus')),
                    math.radians(self.param('tilt_max_graus')))
        t_perda = self.param('tempo_perda_s')
        salto_px = max(4 * tol, 40.0)
        compensar = bool(self.param('compensar_paralaxe'))
        lidar_atras = self.param('lidar_atras_m')
        with self.lock:
            self.desloc = ((self.param('torre_atras_m'), self.param('torre_acima_m'))
                           if compensar else (0.0, 0.0))
        self.get_logger().info(
            f'goal aceito: classe="{classe or "qualquer"}" confianca>={conf_min:.2f} '
            f'tolerancia {tol:.0f} px, travar {t_travar:.1f} s, limite {t_max:.0f} s')

        res = EngajarAlvo.Result(classe=classe, id_alvo=-1, tempo_ate_deteccao_s=-1.0,
                                 tempo_ate_disparo_s=-1.0)
        fb = EngajarAlvo.Feedback()
        t0 = proximo = time.monotonic()
        id_alvo, ultimo = -1, None          # ultimo = (DeteccaoObj, stamp, instante visto)
        uv = None                           # posicao (px) do alvo no ciclo anterior
        travado_desde = erro_ref = None
        soma_erro, erro = 0.0, -1.0
        dist, ciclos_dist = None, 0         # distancia do alvo (m) e ciclos em que o lidar a mediu
        desvio_max, par_torre = 0.0, None   # torre no Gazebo: (junta medida, comando anterior)
        fim = None                          # (status, mensagem)
        try:
            while rclpy.ok() and fim is None:
                agora = time.monotonic()
                decorrido = agora - t0
                if gh.is_cancel_requested:
                    fim = ('cancelado', f'cancelado pelo cliente apos {decorrido:.1f} s')
                    break
                if not self.armada:
                    fim = ('abortado', 'arma desarmada durante o engajamento')
                    break
                if decorrido > t_max:
                    fim = ('abortado', f'tempo esgotado ({t_max:.0f} s) sem disparar')
                    break

                with self.lock:
                    dets, pan, tilt, dist_mira = self.deteccoes, self.pan, self.tilt, self.dist
                medida = self.medida
                if medida is not None:
                    # torre no Gazebo: a junta teve um ciclo para chegar ao comando anterior
                    par_torre = (medida, (pan, tilt))
                    desvio_max = max(desvio_max, abs(medida[0] - pan), abs(medida[1] - tilt))
                alvo = visto = None
                if dets is not None and dets.largura:
                    f, u0, v0 = self.geometria(dets.largura, dets.altura)
                    visto = self.escolher_alvo(dets, classe, conf_min, id_alvo,
                                               self.mira_px(pan, tilt, f, u0, v0, dist_mira))
                    if visto is not None:
                        ultimo = (visto, segundos(dets.header.stamp), agora)
                    if ultimo is not None and agora - ultimo[2] <= t_perda:
                        alvo = ultimo[0]
                if alvo is None:
                    estado, progresso, erro = 'PROCURANDO', 0.0, -1.0
                    travado_desde = erro_ref = uv = None
                    id_alvo, ultimo = -1, None
                else:
                    if res.tempo_ate_deteccao_s < 0:
                        res.tempo_ate_deteccao_s = decorrido
                    if alvo.id != id_alvo:
                        # o ByteTrack as vezes troca o id do mesmo objeto: id novo perto do alvo
                        # anterior herda a trava; longe dele e outro alvo e a trava recomeca
                        if uv is None or math.hypot(alvo.cx - uv[0], alvo.cy - uv[1]) > salto_px:
                            travado_desde = erro_ref = dist = None
                        id_alvo = alvo.id
                    # latencia camera -> agora; limitada porque extrapolar muito diverge (quique)
                    lat = limitar(segundos(self.get_clock().now().to_msg()) - ultimo[1], 0.0, 0.25)
                    u, v = uv = alvo.cx + alvo.vx * lat, alvo.cy + alvo.vy * lat
                    xn, yn = (u - u0) / f, (v - v0) / f      # coordenadas normalizadas
                    if compensar:
                        # distancia pelo lidar; sem feixe no alvo neste ciclo, vale a ultima
                        lida = self.distancia_alvo(u, alvo.w, f, u0, lidar_atras)
                        if lida is not None:
                            dist, ciclos_dist = lida, ciclos_dist + 1
                    pan_alvo, tilt_alvo = self.angulos_alvo(xn, yn, dist)
                    # feedforward: derivada dos angulos do alvo com a velocidade dele na imagem
                    pan_seg, tilt_seg = self.angulos_alvo(
                        xn + alvo.vx / f * DT_FEEDFORWARD_S, yn + alvo.vy / f * DT_FEEDFORWARD_S,
                        dist)
                    ff_pan = (pan_seg - pan_alvo) / DT_FEEDFORWARD_S
                    ff_tilt = (tilt_seg - tilt_alvo) / DT_FEEDFORWARD_S
                    w_pan = limitar(kp * (pan_alvo - pan) + ff_pan, -vmax, vmax)
                    w_tilt = limitar(kp * (tilt_alvo - tilt) + ff_tilt, -vmax, vmax)
                    pan = limitar(pan + w_pan * dt, -pan_lim, pan_lim)
                    tilt = limitar(tilt + w_tilt * dt, *tilt_lim)
                    with self.lock:
                        self.pan, self.tilt, self.dist = pan, tilt, dist
                    if self.comandar:
                        self.publicar_comando()     # sem esperar o timer de 20 Hz
                    mu, mv = self.mira_px(pan, tilt, f, u0, v0, dist)
                    erro = math.hypot(mu - u, mv - v)
                    res.ciclos_com_alvo += 1
                    soma_erro += erro
                    if erro_ref is None:
                        erro_ref = max(erro, 2 * tol)
                    if erro <= tol:
                        travado_desde = travado_desde or agora
                        frac = (agora - travado_desde) / t_travar
                        estado, progresso = 'TRAVADO', 0.5 + 0.5 * min(frac, 1.0)
                        if frac >= 1.0 and visto is not None:   # so dispara com o alvo a vista
                            estado, progresso = 'DISPARO', 1.0
                            res.disparou = True
                            res.tempo_ate_disparo_s = decorrido
                            self.pub_disparo.publish(DeteccaoObj(
                                classe=alvo.classe, confianca=alvo.confianca, x=alvo.x, y=alvo.y,
                                w=alvo.w, h=alvo.h, id=alvo.id, cx=float(u), cy=float(v),
                                vx=alvo.vx, vy=alvo.vy))
                            self.hud['t_disparo'] = agora
                            fim = ('sucesso', f'DISPARO em {alvo.classe} #{alvo.id} com erro '
                                              f'{erro:.1f} px apos {decorrido:.1f} s')
                    else:
                        travado_desde = None
                        melhora = 1.0 - (erro - tol) / max(erro_ref - tol, 1e-6)
                        estado, progresso = 'MIRANDO', 0.1 + 0.4 * limitar(melhora, 0.0, 1.0)

                res.ciclos += 1
                res.id_alvo = id_alvo if id_alvo >= 0 else res.id_alvo
                if alvo is not None:
                    res.classe = alvo.classe
                fb.estado, fb.progresso, fb.id_alvo = estado, float(progresso), id_alvo
                fb.erro_px, fb.tempo_decorrido_s = float(erro), float(decorrido)
                fb.pan_graus, fb.tilt_graus = math.degrees(pan), math.degrees(tilt)
                gh.publish_feedback(fb)
                self.hud.update(estado=estado, alvo=alvo, uv=uv, erro=erro, progresso=progresso)
                proximo += dt
                time.sleep(max(0.0, proximo - time.monotonic()))

            if fim is None:
                fim = ('abortado', 'no encerrado durante o engajamento')
            status, res.mensagem = fim
            res.duracao_s = time.monotonic() - t0
            res.erro_medio_px = soma_erro / res.ciclos_com_alvo if res.ciclos_com_alvo else -1.0
            res.erro_final_px = float(erro)
            res.pan_final_graus = math.degrees(self.pan)
            res.tilt_final_graus = math.degrees(self.tilt)
            {'sucesso': gh.succeed, 'cancelado': gh.canceled, 'abortado': gh.abort}[status]()
            resumo = (f'goal {status}: {res.mensagem} | ciclos {res.ciclos} (com alvo '
                      f'{res.ciclos_com_alvo}), erro medio {res.erro_medio_px:.1f} px')
            if status == 'sucesso':      # o rclpy nao aceita trocar a severidade na mesma linha
                self.get_logger().info(resumo)
            else:
                self.get_logger().warn(resumo)
            if self.comandar:
                self.relatar_torre(par_torre, desvio_max)
            if compensar and self.scan is not None and res.ciclos_com_alvo:
                self.relatar_distancia(dist, ciclos_dist, res.ciclos_com_alvo)
            return res
        finally:
            with self.lock:
                self.ocupado = False
            if not res.disparou:
                self.hud.update(estado='OCIOSO', alvo=None, uv=None, erro=-1.0, progresso=0.0)

    def relatar_torre(self, par, desvio_max):
        """Fim do goal com a torre no Gazebo: junta medida x comando, no log."""
        if par is None:
            self.get_logger().warn(
                f'torre no Gazebo: nenhuma leitura em {TOPICO_JUNTAS_MEDIDAS}; os controladores '
                'estao ativos? (ros2 control list_controllers)')
            return
        (m_pan, m_tilt), (c_pan, c_tilt) = ([math.degrees(a) for a in v] for v in par)
        texto = (f'torre no Gazebo: pan {m_pan:+.2f} graus (comando {c_pan:+.2f}), tilt '
                 f'{m_tilt:+.2f} ({c_tilt:+.2f}); maior desvio entre junta e comando no goal: '
                 f'{math.degrees(desvio_max):.2f} graus')
        if max(abs(m_pan - c_pan), abs(m_tilt - c_tilt)) > DESVIO_AVISO_GRAUS:
            self.get_logger().warn(texto + ' (a junta NAO chegou ao comando)')
        else:
            self.get_logger().info(texto)

    def relatar_distancia(self, dist, ciclos_dist, ciclos_com_alvo):
        """Fim do goal com /scan no ar: a distancia usada para compensar a paralaxe, no log."""
        if dist is None:
            self.get_logger().warn(
                'mira: nenhum feixe do /scan na caixa do alvo; paralaxe entre a camera e a torre '
                'NAO compensada (camera e torre tratadas como no mesmo ponto)')
        else:
            self.get_logger().info(
                f'mira: alvo a {dist:.2f} m da camera pelo lidar ({ciclos_dist} de '
                f'{ciclos_com_alvo} ciclos); paralaxe entre a camera e a torre compensada')

    # ---------- saidas continuas ----------
    def publicar_juntas(self):
        """Sem Gazebo: os angulos calculados viram o estado das juntas (/torre/joint_states)."""
        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        js.name = JUNTAS
        with self.lock:
            js.position = [self.pan, self.tilt]
        self.pub_juntas.publish(js)

    def publicar_comando(self):
        """Com Gazebo: os angulos calculados viram o comando do controlador de posicao."""
        with self.lock:
            dados = [self.pan, self.tilt]
        self.pub_comando.publish(Float64MultiArray(data=dados))

    def publicar_visao(self):
        msg = self.frame
        if msg is None:
            return
        img = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8').copy()
        alt, larg = img.shape[:2]
        f, u0, v0 = self.geometria(larg, alt)
        with self.lock:
            pan, tilt, dist, armada = self.pan, self.tilt, self.dist, self.armada
        hud = dict(self.hud)
        disparo = time.monotonic() - hud['t_disparo'] < 1.0
        estado = 'DISPARO' if disparo else hud['estado']
        if not disparo and hud['estado'] == 'DISPARO':      # passou o flash: volta a ocioso
            estado = 'OCIOSO'
            self.hud.update(estado='OCIOSO', alvo=None, uv=None, erro=-1.0, progresso=0.0)
            hud['alvo'] = None
        cor = CORES[estado]
        mu, mv = (int(round(c)) for c in self.mira_px(pan, tilt, f, u0, v0, dist))

        a = hud['alvo']
        if a is not None and hud['uv'] is not None:
            # caixa centrada na posicao prevista (a deteccao chega com ~100 ms de atraso)
            u, v = (int(c) for c in hud['uv'])
            x, y = u - a.w // 2, v - a.h // 2
            cv2.rectangle(img, (x, y), (x + a.w, y + a.h), cor, 2)
            cv2.line(img, (mu, mv), (u, v), cor, 1, cv2.LINE_AA)
            cv2.putText(img, f'{a.classe} #{a.id}', (x, max(y - 6, 40)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.55, cor, 2, cv2.LINE_AA)
        if disparo and a is not None:                       # feixe do emissor ate o alvo
            cv2.line(img, (larg // 2, alt), (mu, mv), (0, 0, 255), 4, cv2.LINE_AA)
            cv2.circle(img, (mu, mv), 30, (255, 255, 255), 3, cv2.LINE_AA)
        mira_cor = (0, 0, 255) if armada else (160, 160, 160)
        cv2.circle(img, (mu, mv), 18, mira_cor, 2, cv2.LINE_AA)
        for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            cv2.line(img, (mu + 8 * dx, mv + 8 * dy), (mu + 28 * dx, mv + 28 * dy), mira_cor, 2)

        erro = f"{hud['erro']:.1f} px" if hud['erro'] >= 0 else '-'
        texto = (f"ARMA {'ARMADA' if armada else 'DESARMADA'} | {estado} | erro {erro} | "
                 f'pan {math.degrees(pan):+.1f}  tilt {math.degrees(tilt):+.1f}')
        cv2.rectangle(img, (0, 0), (larg, 30), (0, 0, 0), -1)
        cv2.putText(img, texto, (8, 21), cv2.FONT_HERSHEY_SIMPLEX, 0.55, cor, 1, cv2.LINE_AA)
        cv2.rectangle(img, (0, alt - 12), (int(larg * hud['progresso']), alt), cor, -1)
        out = self.bridge.cv2_to_imgmsg(img, encoding='bgr8')
        out.header = msg.header
        self.pub_visao.publish(out)
        self.img_janela = img if self.param('show') else None


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = ServidorEngajar()
        executor = MultiThreadedExecutor(num_threads=4)
        executor.add_node(node)
        # O executor roda em outra thread e a janela fica na principal: o HighGUI (Qt) do OpenCV
        # trava se cv2.imshow for chamado das varias threads do MultiThreadedExecutor, e com ele
        # o grupo de callbacks do servico /arma/controle.
        spin = threading.Thread(target=executor.spin, daemon=True)
        spin.start()
        while rclpy.ok() and spin.is_alive():
            img = node.img_janela
            if img is None:
                time.sleep(0.05)
            else:
                cv2.imshow('mira', img)
                cv2.waitKey(30)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)  # 2o Ctrl+C (launch) nao interrompe a limpeza
        cv2.destroyAllWindows()
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
