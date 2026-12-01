"""
O braco visto de fora: um no ROS 2 com os clientes das acoes e dos servicos do `move_group`.

  /move_action                         acao   MoveGroup            planejar (plan_only)
  /execute_trajectory                  acao   ExecuteTrajectory    executar um plano pronto
  /compute_cartesian_path              servico GetCartesianPath    trecho em linha reta
  /compute_ik, /compute_fk             servicos                    cinematica inversa e direta
  /apply_planning_scene                servico ApplyPlanningScene  objetos da cena, anexar/soltar
  /panda_hand_controller/gripper_cmd   acao   GripperCommand       abrir e fechar a garra

Planejar e executar sao passos separados de proposito: o plano volta com o tempo de
planejamento, o numero de pontos e a trajetoria, e so entao a trajetoria e mandada ao
`/execute_trajectory`, que a entrega ao controlador do ros2_control
(panda_arm_controller, um JointTrajectoryController). O hardware e simulado
(mock_components/GenericSystem): devolve como posicao medida a posicao comandada.

Os metodos sao sincronos: cada um espera a resposta girando o proprio no.
"""

import math
import os
import shutil
import subprocess
import time

from builtin_interfaces.msg import Duration
from control_msgs.action import GripperCommand
from geometry_msgs.msg import Point, Quaternion, Vector3
from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from moveit_msgs.msg import (DisplayRobotState, PlanningSceneComponents, PositionIKRequest,
                             RobotState)
from moveit_msgs.srv import (ApplyPlanningScene, GetCartesianPath, GetPlanningScene,
                             GetPositionFK, GetPositionIK)
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray

from tp5_extras.manipulacao import cenario, mensagens


class Resultado:
    """O que aconteceu num pedido de movimento: plano e execucao, com as medidas do plano."""

    def __init__(self, descricao):
        self.descricao = descricao
        self.codigo_plano = None
        self.codigo_execucao = None
        self.tempo_plano = float('nan')
        self.pontos = 0
        self.comprimento = float('nan')
        self.duracao = float('nan')
        self.fracao = None
        self.tentativas = 1
        self.trajetoria = None

    @property
    def planejou(self):
        """Diz se o plano foi calculado."""
        return self.codigo_plano == mensagens.SUCESSO

    @property
    def ok(self):
        """Diz se o plano foi calculado e executado."""
        return self.planejou and self.codigo_execucao == mensagens.SUCESSO

    def texto(self):
        """Resume o resultado numa linha."""
        if not self.planejou:
            extra = '' if self.fracao is None else ' (%.0f%% do trecho)' % (100.0 * self.fracao)
            return 'planejamento %s%s' % (mensagens.nome_do_codigo(self.codigo_plano), extra)
        partes = 'planejamento SUCCESS (%.3f s, %d pontos, %.2f rad, %.1f s de movimento%s)' % (
            self.tempo_plano, self.pontos, self.comprimento, self.duracao,
            '' if self.tentativas == 1 else ', na %da tentativa' % self.tentativas)
        if self.codigo_execucao is None:
            return partes
        return partes + ', execucao %s' % mensagens.nome_do_codigo(self.codigo_execucao)


def medir(trajetoria):
    """Devolve (pontos, comprimento em rad, duracao em s) de uma JointTrajectory."""
    pontos = trajetoria.points
    comprimento = 0.0
    for anterior, atual in zip(pontos, pontos[1:]):
        comprimento += math.sqrt(sum((b - a) ** 2
                                     for a, b in zip(anterior.positions, atual.positions)))
    duracao = 0.0
    if pontos:
        fim = pontos[-1].time_from_start
        duracao = fim.sec + fim.nanosec * 1e-9
    return len(pontos), comprimento, duracao


class Braco(Node):
    """No com os clientes do move_group e da garra; base dos executaveis do pacote."""

    def __init__(self, nome):
        super().__init__(nome)
        self.declare_parameter('velocidade', 0.5)
        self.declare_parameter('saida', '')
        self.declare_parameter('fotos', '')
        self.declare_parameter('tentativas', 3)
        self.velocidade = float(self.get_parameter('velocidade').value)
        self.tentativas = max(1, int(self.get_parameter('tentativas').value))
        self.pasta_fotos = str(self.get_parameter('fotos').value)
        self._mover = ActionClient(self, MoveGroup, 'move_action')
        self._executar = ActionClient(self, ExecuteTrajectory, 'execute_trajectory')
        self._garra = ActionClient(self, GripperCommand, 'panda_hand_controller/gripper_cmd')
        self._cena = self.create_client(ApplyPlanningScene, 'apply_planning_scene')
        self._ler_cena = self.create_client(GetPlanningScene, 'get_planning_scene')
        self._ik = self.create_client(GetPositionIK, 'compute_ik')
        self._fk = self.create_client(GetPositionFK, 'compute_fk')
        self._reta = self.create_client(GetCartesianPath, 'compute_cartesian_path')
        self.juntas = {}
        self.create_subscription(JointState, 'joint_states', self._ao_receber_juntas, 10)
        fixo = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._fantasma = self.create_publisher(DisplayRobotState, 'display_robot_state', fixo)
        self._marcadores = self.create_publisher(MarkerArray, 'manipulador/marcadores', fixo)
        self.para_baixo = None
        self.linhas = []

    # ---------- apoio ----------
    def _ao_receber_juntas(self, msg):
        self.juntas.update(zip(msg.name, msg.position))

    def dizer(self, texto):
        """Escreve no log do no e guarda a linha para o arquivo de saida."""
        self.get_logger().info(texto)
        self.linhas.append(texto)

    def gravar(self, nome):
        """Grava as linhas guardadas em <saida>/<nome> (se o parametro `saida` foi dado)."""
        pasta = str(self.get_parameter('saida').value)
        if not pasta:
            return None
        os.makedirs(pasta, exist_ok=True)
        arquivo = os.path.join(pasta, nome)
        with open(arquivo, 'w', encoding='utf-8') as arq:
            arq.write('\n'.join(self.linhas) + '\n')
        self.get_logger().info('saida gravada em %s' % arquivo)
        return arquivo

    def fotografar(self, nome, espera=1.0):
        """
        Fotografa a tela (RViz2) em <fotos>/<nome>.png, se o parametro `fotos` foi dado.

        Usa o `import` do ImageMagick sobre a janela raiz do servidor X. Serve quando o launch
        roda num X virtual (xvfb); no WSLg a janela raiz nao tem as janelas dos programas.
        """
        if not self.pasta_fotos or not shutil.which('import') or not os.environ.get('DISPLAY'):
            return False
        os.makedirs(self.pasta_fotos, exist_ok=True)
        self.esperar_um_pouco(espera)
        arquivo = os.path.join(self.pasta_fotos, nome + '.png')
        feito = subprocess.run(['import', '-window', 'root', arquivo], check=False,
                               capture_output=True, timeout=30)
        return feito.returncode == 0

    def esperar_tela(self, prazo=60.0, folga=8.0):
        """
        Espera o RViz2 aparecer no grafo e terminar de carregar, quando ha capturas a fazer.

        Sem isto as primeiras capturas pegam a tela de abertura do RViz2.
        """
        if not self.pasta_fotos:
            return
        fim = time.time() + prazo
        while rclpy.ok() and time.time() < fim:
            if any(nome.startswith('rviz') for nome in self.get_node_names()):
                break
            rclpy.spin_once(self, timeout_sec=0.5)
        self.esperar_um_pouco(folga)

    def esperar_um_pouco(self, segundos):
        """Gira o no por alguns segundos (o estado das juntas continua chegando)."""
        fim = time.time() + segundos
        while rclpy.ok() and time.time() < fim:
            rclpy.spin_once(self, timeout_sec=0.05)

    def esperar_pronto(self, prazo=90.0):
        """Espera o move_group, a garra e o estado das juntas; devolve True quando tudo chegou."""
        fim = time.time() + prazo
        pendentes = [('acao /move_action', self._mover.wait_for_server),
                     ('acao /execute_trajectory', self._executar.wait_for_server),
                     ('acao da garra', self._garra.wait_for_server),
                     ('servico /apply_planning_scene', self._cena.wait_for_service),
                     ('servico /get_planning_scene', self._ler_cena.wait_for_service),
                     ('servico /compute_ik', self._ik.wait_for_service),
                     ('servico /compute_fk', self._fk.wait_for_service),
                     ('servico /compute_cartesian_path', self._reta.wait_for_service)]
        for nome, esperar in pendentes:
            while not esperar(timeout_sec=1.0):
                if time.time() > fim or not rclpy.ok():
                    self.get_logger().error('nao achei: %s. O manipulador.launch.py esta no '
                                            'ar?' % nome)
                    return False
        while len([j for j in mensagens.JUNTAS if j in self.juntas]) < len(mensagens.JUNTAS):
            rclpy.spin_once(self, timeout_sec=0.2)
            if time.time() > fim or not rclpy.ok():
                self.get_logger().error('nao chegou o /joint_states do braco')
                return False
        ponta = self.fk(mensagens.PRONTO)
        if ponta is None:
            return False
        self.para_baixo = ponta.orientation      # no estado `ready` a garra aponta para baixo
        return True

    def _chamar(self, cliente, requisicao, prazo=20.0):
        futuro = cliente.call_async(requisicao)
        rclpy.spin_until_future_complete(self, futuro, timeout_sec=prazo)
        return futuro.result() if futuro.done() else None

    def _enviar(self, cliente, objetivo, prazo):
        futuro = cliente.send_goal_async(objetivo)
        rclpy.spin_until_future_complete(self, futuro, timeout_sec=10.0)
        aceito = futuro.result() if futuro.done() else None
        if aceito is None or not aceito.accepted:
            return None
        resultado = aceito.get_result_async()
        rclpy.spin_until_future_complete(self, resultado, timeout_sec=prazo)
        return resultado.result().result if resultado.done() else None

    # ---------- cinematica ----------
    def estado(self, valores=None):
        """Monta um RobotState com os 7 angulos dados (ou vazio: "o estado atual")."""
        estado = RobotState()
        if valores is None:
            estado.is_diff = True
            return estado
        estado.joint_state.name = list(mensagens.JUNTAS)
        estado.joint_state.position = [float(v) for v in valores]
        estado.is_diff = True
        return estado

    def fk(self, valores):
        """Cinematica direta: devolve o Pose do panda_link8 para os 7 angulos (ou None)."""
        requisicao = GetPositionFK.Request()
        requisicao.header.frame_id = mensagens.QUADRO
        requisicao.fk_link_names = [mensagens.ELO_DA_PONTA]
        requisicao.robot_state = self.estado(valores)
        resposta = self._chamar(self._fk, requisicao)
        if resposta is None or resposta.error_code.val != mensagens.SUCESSO:
            return None
        return resposta.pose_stamped[0].pose

    def ik(self, posicao, orientacao=None, evitar_colisao=True, prazo=0.5):
        """
        Cinematica inversa: da pose da ponta para os angulos das 7 juntas.

        Devolve (codigo, angulos ou None). Com `evitar_colisao`, a solucao so vale se o braco,
        nessa postura, nao encostar em nada da cena; a busca parte da postura atual.
        """
        requisicao = GetPositionIK.Request()
        pedido = PositionIKRequest()
        pedido.group_name = mensagens.GRUPO
        pedido.robot_state = self.estado()
        pedido.avoid_collisions = bool(evitar_colisao)
        pedido.ik_link_name = mensagens.ELO_DA_PONTA
        pedido.pose_stamped.header.frame_id = mensagens.QUADRO
        pedido.pose_stamped.pose = mensagens.pose(posicao, orientacao or self.para_baixo)
        pedido.timeout = Duration(sec=int(prazo), nanosec=int((prazo % 1.0) * 1e9))
        requisicao.ik_request = pedido
        resposta = self._chamar(self._ik, requisicao)
        if resposta is None:
            return None, None
        if resposta.error_code.val != mensagens.SUCESSO:
            return resposta.error_code.val, None
        solucao = dict(zip(resposta.solution.joint_state.name,
                           resposta.solution.joint_state.position))
        return mensagens.SUCESSO, [solucao[j] for j in mensagens.JUNTAS]

    def mostrar_fantasma(self, valores):
        """Publica uma postura para o display RobotState do RViz2 (a solucao da IK)."""
        msg = DisplayRobotState()
        msg.state.joint_state.name = list(mensagens.JUNTAS) + ['panda_finger_joint1',
                                                               'panda_finger_joint2']
        msg.state.joint_state.position = [float(v) for v in valores] + \
            [cenario.GARRA_ABERTA, cenario.GARRA_ABERTA]
        self._fantasma.publish(msg)

    def marcar_poses(self, poses):
        """Publica um marcador (esfera e nome) para cada pose [(nome, (x, y, z)), ...]."""
        marcadores = MarkerArray()
        for i, (nome, posicao) in enumerate(poses):
            for tipo, deslocamento in ((Marker.SPHERE, 0.0), (Marker.TEXT_VIEW_FACING, 0.06)):
                m = Marker()
                m.header.frame_id = mensagens.QUADRO
                m.ns = 'poses' if tipo == Marker.SPHERE else 'nomes'
                m.id = i
                m.type = tipo
                m.action = Marker.ADD
                m.pose.position = Point(x=float(posicao[0]), y=float(posicao[1]),
                                        z=float(posicao[2]) + deslocamento)
                m.pose.orientation = Quaternion(w=1.0)
                m.scale = Vector3(x=0.03, y=0.03, z=0.03) if tipo == Marker.SPHERE else \
                    Vector3(x=0.0, y=0.0, z=0.035)
                m.color = ColorRGBA(r=0.1, g=1.0, b=0.9, a=1.0)
                m.text = nome
                marcadores.markers.append(m)
        self._marcadores.publish(marcadores)

    # ---------- movimento ----------
    def planejar(self, restricoes, descricao):
        """
        Pede um plano ao move_group (plan_only) e devolve o Resultado com as medidas.

        O OMPL sorteia: um pedido valido as vezes volta sem plano, ou com um plano que a
        conferencia final do move_group recusa (INVALID_MOTION_PLAN). Nesses casos o pedido e
        repetido, ate `tentativas` vezes; o Resultado diz em qual tentativa saiu.
        """
        repetir = (mensagens.MoveItErrorCodes.INVALID_MOTION_PLAN,
                   mensagens.MoveItErrorCodes.PLANNING_FAILED,
                   mensagens.MoveItErrorCodes.TIMED_OUT)
        resultado = Resultado(descricao)
        objetivo = MoveGroup.Goal()
        objetivo.request = mensagens.pedido(restricoes, velocidade=self.velocidade)
        objetivo.planning_options = mensagens.opcoes(so_planejar=True)
        resposta = None
        for tentativa in range(1, self.tentativas + 1):
            resultado.tentativas = tentativa
            resposta = self._enviar(self._mover, objetivo, prazo=60.0)
            if resposta is None:
                resultado.codigo_plano = mensagens.MoveItErrorCodes.COMMUNICATION_FAILURE
                return resultado
            resultado.codigo_plano = resposta.error_code.val
            if resultado.codigo_plano not in repetir:
                break
        if resultado.planejou:
            resultado.trajetoria = resposta.planned_trajectory
            resultado.tempo_plano = float(resposta.planning_time)
            resultado.pontos, resultado.comprimento, resultado.duracao = medir(
                resposta.planned_trajectory.joint_trajectory)
        return resultado

    def executar(self, resultado):
        """Manda a trajetoria planejada ao /execute_trajectory e completa o Resultado."""
        objetivo = ExecuteTrajectory.Goal()
        objetivo.trajectory = resultado.trajetoria
        resposta = self._enviar(self._executar, objetivo, prazo=resultado.duracao * 3.0 + 30.0)
        resultado.codigo_execucao = mensagens.MoveItErrorCodes.COMMUNICATION_FAILURE \
            if resposta is None else resposta.error_code.val
        return resultado

    def ir_para_pose(self, posicao, descricao, orientacao=None, executar=True):
        """Planeja ate a pose (ponta do braco em `posicao`, garra para baixo) e executa."""
        resultado = self.planejar(
            mensagens.restricoes_de_pose(posicao, orientacao or self.para_baixo), descricao)
        if resultado.planejou and executar:
            self.executar(resultado)
        return resultado

    def ir_para_juntas(self, valores, descricao, executar=True):
        """Planeja ate os angulos dados (por exemplo o estado `ready`) e executa."""
        resultado = self.planejar(mensagens.restricoes_de_juntas(valores), descricao)
        if resultado.planejou and executar:
            self.executar(resultado)
        return resultado

    def linha_reta(self, posicao, descricao, executar=True):
        """
        Leva a ponta em LINHA RETA ate `posicao`, mantendo a garra para baixo.

        O servico /compute_cartesian_path interpola a pose a cada 5 mm, resolve a cinematica
        inversa em cada ponto e para onde houver colisao: `fracao` diz quanto do trecho saiu.
        """
        resultado = Resultado(descricao)
        requisicao = GetCartesianPath.Request()
        requisicao.header.frame_id = mensagens.QUADRO
        requisicao.start_state.is_diff = True
        requisicao.group_name = mensagens.GRUPO
        requisicao.link_name = mensagens.ELO_DA_PONTA
        requisicao.waypoints = [mensagens.pose(posicao, self.para_baixo)]
        requisicao.max_step = 0.005
        requisicao.jump_threshold = 0.0
        requisicao.avoid_collisions = True
        requisicao.max_velocity_scaling_factor = self.velocidade
        requisicao.max_acceleration_scaling_factor = self.velocidade
        inicio = time.time()
        resposta = self._chamar(self._reta, requisicao)
        if resposta is None:
            resultado.codigo_plano = mensagens.MoveItErrorCodes.COMMUNICATION_FAILURE
            return resultado
        resultado.fracao = float(resposta.fraction)
        resultado.codigo_plano = resposta.error_code.val
        if resultado.planejou and resultado.fracao < 0.999:
            resultado.codigo_plano = mensagens.MoveItErrorCodes.PLANNING_FAILED
        if resultado.planejou:
            resultado.trajetoria = resposta.solution
            resultado.tempo_plano = time.time() - inicio
            resultado.pontos, resultado.comprimento, resultado.duracao = medir(
                resposta.solution.joint_trajectory)
            if executar:
                self.executar(resultado)
        return resultado

    def mover_garra(self, posicao):
        """Abre ou fecha a garra: `posicao` e a de UM dedo, em metros (0,04 = toda aberta)."""
        objetivo = GripperCommand.Goal()
        objetivo.command.position = float(posicao)
        objetivo.command.max_effort = 20.0
        resposta = self._enviar(self._garra, objetivo, prazo=15.0)
        return resposta is not None and (resposta.reached_goal or
                                         abs(resposta.position - posicao) < 0.002)

    # ---------- cena ----------
    def aplicar_cena(self, diferenca):
        """Aplica um PlanningScene "diff" pelo servico /apply_planning_scene."""
        requisicao = ApplyPlanningScene.Request()
        requisicao.scene = diferenca
        resposta = self._chamar(self._cena, requisicao)
        return bool(resposta is not None and resposta.success)

    def ler_cena(self):
        """Devolve (ids dos objetos da cena, ids dos objetos presos ao robo)."""
        requisicao = GetPlanningScene.Request()
        requisicao.components.components = (
            PlanningSceneComponents.WORLD_OBJECT_NAMES |
            PlanningSceneComponents.ROBOT_STATE_ATTACHED_OBJECTS)
        resposta = self._chamar(self._ler_cena, requisicao)
        if resposta is None:
            return [], []
        return ([objeto.id for objeto in resposta.scene.world.collision_objects],
                [preso.object.id for preso in
                 resposta.scene.robot_state.attached_collision_objects])

    def limpar_cena(self):
        """Solta o que estiver preso a mao e tira da cena os objetos que estiverem la."""
        na_cena, presos = self.ler_cena()
        if presos:
            self.aplicar_cena(mensagens.cena(anexados=[mensagens.soltar(i) for i in presos]))
        if not na_cena and not presos:
            return True
        return self.aplicar_cena(mensagens.cena(
            objetos=[mensagens.caixa(i, remover=True) for i in na_cena + presos]))

    def montar_cena(self, anteparo=True, pecas=True):
        """Poe na cena a bancada, os suportes e, se pedidos, o anteparo e as pecas."""
        caixas = [cenario.BANCADA] + [cenario.caixa_do_suporte(i) for i in range(3)]
        if anteparo:
            caixas.append(cenario.ANTEPARO)
        if pecas:
            caixas += [cenario.caixa_da_peca(i) for i in range(3)]
        return self.aplicar_cena(mensagens.cena(
            objetos=[mensagens.caixa(i, centro, tamanho) for i, centro, tamanho, _ in caixas],
            cores=[mensagens.cor(i, rgba) for i, _, _, rgba in caixas]))

    def trocar_anteparo(self, presente):
        """Poe ou tira so o anteparo, sem mexer no resto da cena."""
        identificador, centro, tamanho, rgba = cenario.ANTEPARO
        if presente:
            return self.aplicar_cena(mensagens.cena(
                objetos=[mensagens.caixa(identificador, centro, tamanho)],
                cores=[mensagens.cor(identificador, rgba)]))
        return self.aplicar_cena(mensagens.cena(
            objetos=[mensagens.caixa(identificador, remover=True)]))
