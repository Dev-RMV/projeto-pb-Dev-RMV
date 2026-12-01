"""
As mensagens do MoveIt 2 usadas pelo pacote, montadas campo por campo.

O MoveIt 2 nao e uma biblioteca chamada por estes nos: e o no `move_group`, e o que se manda a
ele sao pedidos (acoes e servicos). Este modulo so monta as mensagens; quem as envia e o
`cliente.py`.

  pedido de plano   MotionPlanRequest com as restricoes do objetivo: de POSE (posicao e orientacao
                    da ponta do braco; e aqui que a cinematica inversa entra, dentro do
                    planejador) ou de JUNTAS (angulos dados; sem cinematica inversa)
  cena              PlanningScene "diff" com Collision Objects (caixas) a incluir ou tirar
  anexar / soltar   AttachedCollisionObject: a peca passa a fazer parte da mao (ou volta a cena)

Nomes do Panda (SRDF do pacote moveit_resources_panda_moveit_config): grupo `panda_arm`, ponta
`panda_link8`, base `panda_link0`, estado nomeado `ready`.
"""

from geometry_msgs.msg import Point, Pose, Quaternion, Vector3
from moveit_msgs.msg import (AttachedCollisionObject, BoundingVolume, CollisionObject,
                             Constraints, JointConstraint, MotionPlanRequest, MoveItErrorCodes,
                             ObjectColor, OrientationConstraint, PlanningOptions, PlanningScene,
                             PositionConstraint)
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import ColorRGBA

from tp5_extras.manipulacao import cenario

GRUPO = 'panda_arm'
ELO_DA_PONTA = 'panda_link8'
ELO_DA_MAO = 'panda_hand'
QUADRO = cenario.QUADRO
JUNTAS = ['panda_joint%d' % i for i in range(1, 8)]
PRONTO = [0.0, -0.785, 0.0, -2.356, 0.0, 1.571, 0.785]      # estado `ready` do SRDF

_CODIGOS = ('SUCCESS', 'FAILURE', 'PLANNING_FAILED', 'INVALID_MOTION_PLAN',
            'MOTION_PLAN_INVALIDATED_BY_ENVIRONMENT_CHANGE', 'CONTROL_FAILED',
            'UNABLE_TO_AQUIRE_SENSOR_DATA', 'TIMED_OUT', 'PREEMPTED', 'START_STATE_IN_COLLISION',
            'START_STATE_VIOLATES_PATH_CONSTRAINTS', 'START_STATE_INVALID', 'GOAL_IN_COLLISION',
            'GOAL_VIOLATES_PATH_CONSTRAINTS', 'GOAL_CONSTRAINTS_VIOLATED', 'GOAL_STATE_INVALID',
            'UNRECOGNIZED_GOAL_TYPE', 'INVALID_GROUP_NAME', 'INVALID_GOAL_CONSTRAINTS',
            'INVALID_ROBOT_STATE', 'INVALID_LINK_NAME', 'INVALID_OBJECT_NAME',
            'FRAME_TRANSFORM_FAILURE', 'COLLISION_CHECKING_UNAVAILABLE', 'ROBOT_STATE_STALE',
            'SENSOR_INFO_STALE', 'COMMUNICATION_FAILURE', 'CRASH', 'ABORT', 'NO_IK_SOLUTION')
NOMES_DOS_CODIGOS = {getattr(MoveItErrorCodes, nome): nome for nome in _CODIGOS
                     if hasattr(MoveItErrorCodes, nome)}
SUCESSO = MoveItErrorCodes.SUCCESS


def nome_do_codigo(valor):
    """Devolve 'NOME (valor)' de um MoveItErrorCodes.val."""
    return '%s (%d)' % (NOMES_DOS_CODIGOS.get(int(valor), 'DESCONHECIDO'), int(valor))


def pose(posicao, orientacao):
    """Monta um Pose a partir de (x, y, z) e de um Quaternion."""
    p = Pose()
    p.position = Point(x=float(posicao[0]), y=float(posicao[1]), z=float(posicao[2]))
    p.orientation = Quaternion(x=orientacao.x, y=orientacao.y, z=orientacao.z, w=orientacao.w)
    return p


def restricoes_de_pose(posicao, orientacao, tolerancia_posicao=0.001,
                       tolerancia_orientacao=0.01):
    """
    Monta o objetivo "a ponta do braco nesta pose".

    Posicao: a origem do panda_link8 dentro de uma esfera de 1 mm em volta do ponto pedido.
    Orientacao: a pedida, com 0,01 rad de tolerancia em cada eixo. O planejador sorteia estados
    do braco que cumpram as duas coisas, e para isso chama a cinematica inversa (KDL).
    """
    esfera = SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[tolerancia_posicao])
    posicional = PositionConstraint()
    posicional.header.frame_id = QUADRO
    posicional.link_name = ELO_DA_PONTA
    posicional.target_point_offset = Vector3()
    posicional.constraint_region = BoundingVolume(
        primitives=[esfera], primitive_poses=[pose(posicao, Quaternion(w=1.0))])
    posicional.weight = 1.0
    angular = OrientationConstraint()
    angular.header.frame_id = QUADRO
    angular.link_name = ELO_DA_PONTA
    angular.orientation = Quaternion(x=orientacao.x, y=orientacao.y, z=orientacao.z,
                                     w=orientacao.w)
    angular.absolute_x_axis_tolerance = tolerancia_orientacao
    angular.absolute_y_axis_tolerance = tolerancia_orientacao
    angular.absolute_z_axis_tolerance = tolerancia_orientacao
    angular.weight = 1.0
    return Constraints(position_constraints=[posicional], orientation_constraints=[angular])


def restricoes_de_juntas(valores, tolerancia=0.001):
    """Monta o objetivo "cada junta do braco neste angulo" (sem cinematica inversa)."""
    return Constraints(joint_constraints=[
        JointConstraint(joint_name=nome, position=float(valor), tolerance_above=tolerancia,
                        tolerance_below=tolerancia, weight=1.0)
        for nome, valor in zip(JUNTAS, valores)])


def pedido(restricoes, tempo=5.0, tentativas=5, velocidade=0.5):
    """Monta o MotionPlanRequest para o grupo do braco, partindo do estado atual."""
    req = MotionPlanRequest()
    req.workspace_parameters.header.frame_id = QUADRO
    req.workspace_parameters.min_corner = Vector3(x=-1.5, y=-1.5, z=-1.0)
    req.workspace_parameters.max_corner = Vector3(x=1.5, y=1.5, z=1.5)
    req.start_state.is_diff = True               # parte de onde o braco esta agora
    req.goal_constraints = [restricoes]
    req.pipeline_id = 'ompl'
    req.group_name = GRUPO
    req.num_planning_attempts = int(tentativas)
    req.allowed_planning_time = float(tempo)
    req.max_velocity_scaling_factor = float(velocidade)
    req.max_acceleration_scaling_factor = float(velocidade)
    return req


def opcoes(so_planejar=True):
    """Monta as PlanningOptions: so planejar, ou planejar e executar no mesmo pedido."""
    opc = PlanningOptions()
    opc.plan_only = bool(so_planejar)
    opc.planning_scene_diff.is_diff = True
    opc.planning_scene_diff.robot_state.is_diff = True
    return opc


def caixa(identificador, centro=None, tamanho=None, remover=False):
    """Monta um Collision Object retangular, ou o pedido para tirar da cena o de mesmo id."""
    objeto = CollisionObject()
    objeto.header.frame_id = QUADRO
    objeto.id = identificador
    if remover:
        objeto.operation = CollisionObject.REMOVE
        return objeto
    objeto.pose = pose(centro, Quaternion(w=1.0))
    objeto.primitives = [SolidPrimitive(type=SolidPrimitive.BOX,
                                        dimensions=[float(v) for v in tamanho])]
    objeto.primitive_poses = [Pose(orientation=Quaternion(w=1.0))]
    objeto.operation = CollisionObject.ADD
    return objeto


def cor(identificador, rgba):
    """Monta a cor de um objeto da cena (para o RViz2)."""
    return ObjectColor(id=identificador, color=ColorRGBA(
        r=float(rgba[0]), g=float(rgba[1]), b=float(rgba[2]), a=float(rgba[3])))


def anexar(identificador, elos_de_toque=cenario.ELOS_DA_GARRA):
    """
    Monta o pedido que prende a mao um objeto que ja esta na cena.

    A partir dai o objeto se move com a mao e entra na verificacao de colisao como parte do
    robo. Os elos de toque (a mao e os dois dedos) podem encostar nele sem que isso conte como
    colisao.
    """
    preso = AttachedCollisionObject()
    preso.link_name = ELO_DA_MAO
    preso.object.id = identificador
    preso.object.operation = CollisionObject.ADD
    preso.touch_links = list(elos_de_toque)
    return preso


def soltar(identificador):
    """Monta o pedido que solta o objeto: ele volta a cena na pose em que a mao o deixou."""
    solto = AttachedCollisionObject()
    solto.link_name = ELO_DA_MAO
    solto.object.id = identificador
    solto.object.operation = CollisionObject.REMOVE
    return solto


def cena(objetos=(), cores=(), anexados=()):
    """Monta um PlanningScene "diff": so o que muda (objetos, cores, objetos presos)."""
    diferenca = PlanningScene()
    diferenca.is_diff = True
    diferenca.robot_state.is_diff = True
    diferenca.world.collision_objects = list(objetos)
    diferenca.object_colors = list(cores)
    diferenca.robot_state.attached_collision_objects = list(anexados)
    return diferenca
