"""
Poe (ou tira) os Collision Objects do cenario na cena de planejamento do MoveIt 2.

Objetos: a bancada, o anteparo entre a coleta e a entrega, os tres suportes e as tres pecas
(geometria em `cenario.py`). Sao DECLARADOS pelo servico /apply_planning_scene: o MoveIt nao
enxerga nada, ele desvia do que esta na cena. No RViz2 aparecem no display MotionPlanning (aba
Scene Objects).

  ros2 run tp5_extras cena_manipulador                         # cena completa
  ros2 run tp5_extras cena_manipulador --ros-args -p anteparo:=false
  ros2 run tp5_extras cena_manipulador --ros-args -p acao:=remover

Precisa do manipulador.launch.py no ar.
"""

import rclpy

from tp5_extras.manipulacao import cenario
from tp5_extras.manipulacao.cliente import Braco


def main(args=None):
    rclpy.init(args=args)
    no = Braco('cena_manipulador')
    no.declare_parameter('acao', 'adicionar')
    no.declare_parameter('anteparo', True)
    no.declare_parameter('pecas', True)
    codigo = 1
    try:
        if no.esperar_pronto():
            limpou = no.limpar_cena()
            if no.get_parameter('acao').value == 'remover':
                no.dizer('cena limpa: success = %s' % limpou)
                codigo = 0 if limpou else 1
            else:
                anteparo = bool(no.get_parameter('anteparo').value)
                pecas = bool(no.get_parameter('pecas').value)
                feito = no.montar_cena(anteparo=anteparo, pecas=pecas)
                no.marcar_poses(cenario.poses_destino() + [cenario.pose_de_coleta()])
                no.dizer('cena montada: success = %s (bancada, 3 suportes%s%s)'
                         % (feito, ', anteparo' if anteparo else '',
                            ', 3 pecas' if pecas else ''))
                codigo = 0 if feito else 1
            no.esperar_um_pouco(0.5)             # entrega os marcadores antes de sair
    except KeyboardInterrupt:
        pass
    finally:
        no.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return codigo


if __name__ == '__main__':
    raise SystemExit(main())
