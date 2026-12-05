#!/usr/bin/env python3
"""
menu.py — menu de demonstrações do Robô Sniper (entrega final do Projeto de Bloco).

Uma opção por pergunta da rubrica (5 competências, 4 perguntas cada). Cada opção sobe o launch
que responde à pergunta, com as janelas abertas (Gazebo, RViz2, janelas do OpenCV, rqt), roda
neste terminal os comandos que mostram o que a pergunta pede (ros2 topic, service, action,
param, tf2...) e deixa o sistema no ar até o Enter. Depois vêm as opções dos "extras": os itens
dos TPs 4 e 5 que não fazem parte do robô (pacotes tp4_extras e tp5_extras), pelos mesmos
scripts que o reproduzir.sh chama, com as figuras geradas abertas no fim.

Uso (Ubuntu 22.04 ou WSL2 com WSLg, na raiz do repositório, depois do ./scripts/setup.sh):
  python3 scripts/menu.py              menu interativo
  python3 scripts/menu.py 3.1          roda só essa opção (aceita várias: 1.4 2.1 e7)
  python3 scripts/menu.py --listar     lista as opções e sai
Durante uma opção: Enter passa adiante ou volta ao menu; Ctrl+C interrompe e volta ao menu.
O menu encerra o que subiu (launch, Gazebo, janelas) antes de voltar.

Só usa a biblioteca padrão do Python. O workspace é compilado na primeira vez (colcon build);
o ambiente é o do ros2_ws/ambiente.sh. O log completo de cada launch fica em
ros2_ws/log/menu/<opção>/launch.log; no terminal aparecem só as linhas dos nós do projeto.
Sem DISPLAY (ou com MENU_SEM_JANELAS=1) as opções sobem sem janelas. MENU_MANTER_S=<s> troca a
espera do Enter por um tempo fixo (para testes automáticos).
"""

import collections
import os
import re
import select
import shutil
import signal
import subprocess
import sys
import threading
import time

RAIZ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
WS = os.path.join(RAIZ, 'ros2_ws')
LOG = os.path.join(WS, 'log', 'menu')
DOCS = os.path.join(RAIZ, 'docs', 'evidencias')
PACOTES = ('projeto_bloco_interfaces', 'projeto_bloco', 'projeto_bloco_description',
           'tp4_extras', 'tp5_extras')
VENV_MD = os.path.join(WS, '.venv_tp4')          # MetaDrive + TensorFlow (tp4_extras, condução)
VIDEO_TP1 = os.path.join(WS, 'midia', 'demo.mp4')
PARAMS = os.path.join(WS, 'src', 'projeto_bloco', 'config', 'params.yaml')
SRV = 'projeto_bloco_interfaces/srv/'
JANELAS = bool(os.environ.get('DISPLAY')) and not os.environ.get('MENU_SEM_JANELAS')
AMB = None                                       # ambiente do ROS (ros2_ws/ambiente.sh)

ANSI = re.compile(r'\x1b\[[0-9;]*m')
PREFIXO = re.compile(r'^\[[\w.-]+\] ')
CARIMBO = re.compile(r'\[\d+\.\d+\] ')
ROTULO = re.compile(r'^\[INFO\] |\[launch\.user\]: ')
FILTRO_NAV = (r'\[(patrulha|arvore_navegacao|obstaculo_surpresa)\]: |\[navegacao\]|'
              r'Managed nodes are active')
FILTRO_BRINGUP = r'\[bringup\]|\[(piloto_demo|cliente_engajar)\]: '


class Falha(Exception):
    """Algo não subiu como esperado: a opção para e o menu volta."""


def diga(texto=''):
    print(texto, flush=True)


def sim():
    """Valor dos argumentos de janela dos launches (gui, rviz, show)."""
    return 'true' if JANELAS else 'false'


def _sinal_padrao():
    # filho com o SIGINT no padrão, mesmo se o menu foi iniciado com ele ignorado
    signal.signal(signal.SIGINT, signal.SIG_DFL)


def _matar_grupo(processo, sinal):
    try:
        os.killpg(processo.pid, sinal)
    except (ProcessLookupError, PermissionError):
        pass


def _aguardar(processo, limite):
    try:
        processo.wait(timeout=limite)
        return True
    except subprocess.TimeoutExpired:
        return False


def no_wsl():
    try:
        with open('/proc/version', encoding='utf-8') as arq:
            return 'microsoft' in arq.read().lower()
    except OSError:
        return False


# ---------------------------------------------------------------------------------------------
# Preparação: ROS 2 instalado, workspace compilado e o ambiente do ros2_ws/ambiente.sh
# ---------------------------------------------------------------------------------------------
def preparar(recompilar=False):
    global AMB
    if not os.path.isfile('/opt/ros/humble/setup.bash'):
        raise Falha('ROS 2 Humble não encontrado: rode antes ./scripts/setup.sh')
    compilado = all(os.path.isfile(os.path.join(WS, 'install', p, 'share', p, 'package.xml'))
                    for p in PACOTES)
    if recompilar or not compilado:
        diga('[menu] compilando o workspace (colcon build --symlink-install)')
        codigo = subprocess.call(['bash', '-c', 'source /opt/ros/humble/setup.bash && cd "%s" '
                                  '&& colcon build --symlink-install' % WS])
        if codigo != 0:
            raise Falha('o colcon build falhou (faltam dependências? ./scripts/setup.sh)')
    elif AMB is not None:
        return
    saida = subprocess.run(['bash', '-c', 'source "%s" >/dev/null 2>&1 && env -0'
                            % os.path.join(WS, 'ambiente.sh')],
                           stdout=subprocess.PIPE, check=True).stdout
    AMB = dict(item.split('=', 1) for item in saida.decode('utf-8', 'replace').split('\0')
               if '=' in item)
    AMB['PYTHONUNBUFFERED'] = '1'
    if not os.path.isfile(os.path.join(WS, '.venv', 'bin', 'python')):
        diga('[menu] aviso: não há o venv do YOLO (ros2_ws/.venv); os nós de detecção e de '
             'segmentação não sobem sem ele. Rode ./scripts/setup.sh')
    if not JANELAS:
        diga('[menu] sem DISPLAY (ou MENU_SEM_JANELAS=1): as opções sobem sem janelas')


def limpar_gazebo():
    """Encerra um Gazebo que tenha sobrado: com ele no ar o spawn do robô falha."""
    sobrou = subprocess.run(['pgrep', '-x', 'gzserver|gzclient'], stdout=subprocess.PIPE)
    if sobrou.stdout.strip():
        diga('[menu] havia um Gazebo no ar de uma execução anterior: encerrando')
        subprocess.run(['pkill', '-KILL', '-x', 'gzserver|gzclient'])
        time.sleep(1)


def encerrar_sobras():
    """Encerra launches, Gazebo, RViz e nós do ROS 2 que tenham ficado no ar."""
    padrao = r'gzserver|gzclient|ros2 launch|ros2 bag|--ros-args|rviz2|bin/px4|rqt_'
    listar = ['pgrep', '-a', '-f', padrao]
    achados = subprocess.run(listar, stdout=subprocess.PIPE, text=True).stdout.strip()
    if not achados:
        diga('[menu] nada no ar')
        return
    diga('[menu] processos encontrados:')
    for linha in achados.splitlines():
        diga('   ' + linha[:140])
    subprocess.run(['pkill', '-INT', '-f', 'ros2 launch'])
    for _ in range(10):
        time.sleep(1)
        if not subprocess.run(listar, stdout=subprocess.PIPE).stdout.strip():
            break
    subprocess.run(['pkill', '-KILL', '-f', padrao])
    time.sleep(1)
    resto = subprocess.run(listar, stdout=subprocess.PIPE, text=True).stdout.strip()
    diga('[menu] ainda no ar:\n' + resto if resto else '[menu] encerrados')


# ---------------------------------------------------------------------------------------------
# Sessão: o que uma opção sobe (launch, janelas auxiliares) e como isso é encerrado
# ---------------------------------------------------------------------------------------------
class Sessao:
    def __init__(self, codigo):
        self.codigo = codigo
        self.pasta = os.path.join(LOG, codigo.replace('.', '_'))
        os.makedirs(self.pasta, exist_ok=True)
        self.principal = None            # o `ros2 launch` da vez
        self.auxiliares = []             # janelas extras (rqt, visor de imagens)
        self.leitor = None
        self.ultimas = collections.deque(maxlen=25)

    # ---- launch em segundo plano, com o log num arquivo e as linhas do projeto no terminal ----
    def launch(self, pacote, arquivo, filtro=None, **argumentos):
        limpar_gazebo()
        cmd = ['ros2', 'launch', pacote, arquivo] + ['%s:=%s' % par for par in argumentos.items()]
        arquivo_log = os.path.join(self.pasta, 'launch.log')
        diga('\n[menu] $ ' + ' '.join(cmd))
        diga('[menu] subindo (log completo em %s)' % os.path.relpath(arquivo_log, RAIZ))
        self.principal = subprocess.Popen(
            cmd, env=AMB, cwd=RAIZ, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT, start_new_session=True, preexec_fn=_sinal_padrao)
        self.ultimas.clear()
        padrao = re.compile(filtro) if filtro else None
        self.leitor = threading.Thread(target=self._ler, daemon=True,
                                       args=(self.principal, arquivo_log, padrao))
        self.leitor.start()

    def _ler(self, processo, arquivo_log, padrao):
        with open(arquivo_log, 'w', encoding='utf-8') as arq:
            for bruto in processo.stdout:
                linha = bruto.decode('utf-8', 'replace').rstrip('\n')
                arq.write(linha + '\n')
                arq.flush()
                limpa = ANSI.sub('', linha)
                self.ultimas.append(limpa)
                if padrao and padrao.search(limpa) and 'feedback:' not in limpa:
                    diga('   ' + ROTULO.sub('', CARIMBO.sub('', PREFIXO.sub('', limpa)))[:200])

    def esperar(self, topicos=(), acoes=(), servicos=(), nos=(), limite=180):
        """Espera os nomes aparecerem no grafo do ROS 2 (e confere se o launch continua vivo)."""
        consultas = [('topic', topicos), ('action', acoes), ('service', servicos), ('node', nos)]
        inicio = time.time()
        while True:
            faltam = []
            for tipo, nomes in consultas:
                if not nomes:
                    continue
                try:
                    lista = subprocess.run(['ros2', tipo, 'list'], env=AMB, timeout=30,
                                           stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
                                           text=True).stdout.split()
                except subprocess.TimeoutExpired:
                    lista = []
                faltam += [nome for nome in nomes if nome not in lista]
            decorrido = time.time() - inicio
            if not faltam and decorrido >= 3:    # 3 s: o grafo esquece a opção anterior
                diga('[menu] no ar em %.0f s' % decorrido)
                time.sleep(2)                    # os nós terminam de se descobrir
                return
            if self.principal is not None and self.principal.poll() is not None:
                raise Falha('o launch terminou antes da hora (código %s). Fim do log:\n   %s'
                            % (self.principal.returncode, '\n   '.join(self.ultimas)))
            if decorrido > limite:
                raise Falha('em %d s não apareceu: %s' % (limite, ', '.join(faltam)))
            time.sleep(1)

    # ---- comando curto neste terminal, com o ambiente do ROS ----
    def rodar(self, comando, titulo=None, tempo=None, cwd=None):
        if titulo:
            diga('\n[menu] ── ' + titulo)
        diga('   $ ' + comando)
        processo = subprocess.Popen(
            ['bash', '-c', comando], env=AMB, cwd=cwd or RAIZ, stdin=subprocess.DEVNULL,
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, start_new_session=True,
            preexec_fn=_sinal_padrao)
        relogios = []
        if tempo:
            relogios = [threading.Timer(tempo, _matar_grupo, (processo, signal.SIGINT)),
                        threading.Timer(tempo + 5, _matar_grupo, (processo, signal.SIGKILL))]
            for relogio in relogios:
                relogio.start()
        try:
            for bruto in processo.stdout:
                diga('     ' + ANSI.sub('', bruto.decode('utf-8', 'replace').rstrip()))
            return processo.wait()
        except KeyboardInterrupt:
            _matar_grupo(processo, signal.SIGINT)
            if not _aguardar(processo, 5):
                _matar_grupo(processo, signal.SIGKILL)
            raise
        finally:
            for relogio in relogios:
                relogio.cancel()

    # ---- processo em primeiro plano, dono do terminal (scripts do repositório, MetaDrive) ----
    def primeiro_plano(self, argv, env=None):
        diga('\n[menu] $ ' + ' '.join(argv))
        processo = subprocess.Popen(argv, cwd=RAIZ, env=env)
        try:
            return processo.wait()
        except KeyboardInterrupt:
            # o Ctrl+C do terminal chegou também ao filho: espera ele encerrar o que subiu
            anterior = signal.signal(signal.SIGINT, signal.SIG_IGN)
            try:
                if not _aguardar(processo, 45):
                    processo.kill()
            finally:
                signal.signal(signal.SIGINT, anterior)
            raise

    def script(self, nome, *argumentos, **variaveis):
        """Roda um script do repositório (scripts/<nome>) e devolve o código de saída."""
        env = dict(os.environ, **variaveis)
        if not JANELAS:
            env['GUI'] = 'false'
        return self.primeiro_plano(['bash', os.path.join('scripts', nome)] + list(argumentos),
                                   env=env)

    def metadrive(self, modulo, *argumentos):
        """Roda um módulo do tp4_extras ou do tp5_extras com o venv do MetaDrive."""
        if self.script('reproduzir_tp4_extras.sh', '--preparar') != 0:
            raise Falha('o venv ros2_ws/.venv_tp4 não ficou pronto')
        pacote = modulo.split('.')[0]
        env = dict(os.environ, PYTHONPATH=os.path.join(WS, 'src', pacote))
        argumentos = [a for a in argumentos if JANELAS or a not in ('--mostrar', '--janela')]
        return self.primeiro_plano([os.path.join(VENV_MD, 'bin', 'python'), '-m', modulo]
                                   + list(argumentos), env=env)

    # ---- janelas auxiliares ----
    def janela(self, pacote, executavel, *argumentos, topico=None):
        """Abre uma ferramenta gráfica do ROS (rqt_graph, rqt_image_view); some no encerrar."""
        if not JANELAS:
            return
        tem = subprocess.run(['ros2', 'pkg', 'prefix', pacote], env=AMB,
                             stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        if tem.returncode != 0:
            diga('[menu] (%s não está instalado: sudo apt install ros-humble-%s)'
                 % (pacote, pacote.replace('_', '-')))
            return
        comando = 'exec ros2 run %s %s %s' % (pacote, executavel, ' '.join(argumentos))
        if topico:     # só abre quando o tópico existir
            comando = ('until ros2 topic list 2>/dev/null | grep -qx "%s"; do sleep 2; done; '
                       % topico) + comando
        diga('[menu] janela: %s %s' % (executavel, ' '.join(argumentos)))
        with open(os.path.join(self.pasta, executavel + '.log'), 'w') as arq:
            self.auxiliares.append(subprocess.Popen(
                ['bash', '-c', comando], env=AMB, stdin=subprocess.DEVNULL, stdout=arq,
                stderr=subprocess.STDOUT, start_new_session=True, preexec_fn=_sinal_padrao))

    def imagens(self, *arquivos):
        """Abre figuras em janelas (OpenCV); somem no encerrar."""
        existem = [a for a in arquivos if os.path.isfile(a)]
        for arquivo in arquivos:
            diga('[menu] %s: %s' % ('figura' if arquivo in existem else 'figura não encontrada',
                                    os.path.relpath(arquivo, RAIZ)))
        if not existem or not JANELAS:
            return
        self.auxiliares.append(subprocess.Popen(
            [sys.executable, os.path.abspath(__file__), '--ver'] + existem,
            stdin=subprocess.DEVNULL, start_new_session=True, preexec_fn=_sinal_padrao))

    def abrir(self, arquivo):
        """Abre um arquivo (SVG, PDF) no programa padrão do sistema."""
        diga('[menu] documento: ' + os.path.relpath(arquivo, RAIZ))
        if not JANELAS or not os.path.isfile(arquivo):
            return
        if no_wsl() and shutil.which('explorer.exe') and shutil.which('wslpath'):
            caminho = subprocess.run(['wslpath', '-w', arquivo], stdout=subprocess.PIPE,
                                     text=True).stdout.strip()
            cmd = ['explorer.exe', caminho]
        elif shutil.which('xdg-open'):
            cmd = ['xdg-open', arquivo]
        else:
            return
        subprocess.Popen(cmd, stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL,
                         stderr=subprocess.DEVNULL, start_new_session=True)

    # ---- esperas ----
    def acompanhar(self, limite=900):
        """Espera o launch terminar sozinho (encerrar:=true)."""
        inicio = time.time()
        while self.principal.poll() is None:
            if time.time() - inicio > limite:
                diga('[menu] passou de %d s: encerrando' % limite)
                break
            time.sleep(0.5)

    def manter(self, texto='Enter encerra e volta ao menu'):
        """Deixa tudo no ar até o Enter (ou até o launch cair)."""
        fixo = os.environ.get('MENU_MANTER_S')
        diga('\n[menu] >>> ' + ('no ar por %s s (MENU_MANTER_S)' % fixo if fixo else
                                texto + ' (Ctrl+C também volta)'))
        if not fixo and sys.stdin.isatty():
            import termios
            termios.tcflush(sys.stdin, termios.TCIFLUSH)   # descarta o que foi digitado antes
        inicio = time.time()
        while True:
            if self.principal is not None and self.principal.poll() is not None:
                diga('[menu] o launch terminou (código %s)' % self.principal.returncode)
                return
            if fixo:
                if time.time() - inicio >= float(fixo):
                    return
                time.sleep(0.5)
            elif select.select([sys.stdin], [], [], 1.0)[0]:
                sys.stdin.readline()
                return

    def encerrar(self):
        anterior = signal.signal(signal.SIGINT, signal.SIG_IGN)
        try:
            processo = self.principal
            if processo is not None:
                if processo.poll() is None:
                    diga('[menu] encerrando o launch')
                    _matar_grupo(processo, signal.SIGINT)
                    if not _aguardar(processo, 25):
                        diga('[menu] forçando o encerramento')
                _matar_grupo(processo, signal.SIGKILL)      # sobras do grupo, se houver
                _aguardar(processo, 5)
                if self.leitor is not None:
                    self.leitor.join(timeout=3)
            for auxiliar in self.auxiliares:
                if auxiliar.poll() is None:
                    _matar_grupo(auxiliar, signal.SIGINT)
                    if not _aguardar(auxiliar, 3):
                        _matar_grupo(auxiliar, signal.SIGKILL)
                _matar_grupo(auxiliar, signal.SIGKILL)
            self.principal, self.leitor, self.auxiliares = None, None, []
        finally:
            signal.signal(signal.SIGINT, anterior)


# ---------------------------------------------------------------------------------------------
# Competência 1 (TP1): ROS 2 básico e visão com OpenCV
# ---------------------------------------------------------------------------------------------
def visao_tp1(s):
    s.launch('projeto_bloco', 'projeto_bloco.launch.py', source=VIDEO_TP1, show=sim())
    s.esperar(topicos=['/camera/image_raw', '/vision/segmented', '/vision/faces'],
              servicos=['/vision/status', '/vision/face_status'], limite=60)


def c1_1(s):
    visao_tp1(s)
    s.janela('rqt_graph', 'rqt_graph')
    s.rodar('echo "ROS_DISTRO=$ROS_DISTRO"; '
            'echo "RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp (padrão, Humble)}"; '
            'echo "FASTRTPS_DEFAULT_PROFILES_FILE=$FASTRTPS_DEFAULT_PROFILES_FILE"; '
            'ros2 pkg list | grep -E "projeto_bloco|tp[45]_extras"',
            titulo='ambiente: distribuição, middleware (Fast-DDS com perfil próprio) e pacotes')
    s.rodar('ros2 node list --no-daemon --spin-time 2', titulo='nós')
    s.rodar('ros2 topic list -t | grep -E "^/(camera|vision)"', titulo='tópicos')
    s.rodar('ros2 service list -t | grep -E "^/vision"', titulo='serviços')
    s.manter()


def c1_2(s):
    s.launch('projeto_bloco_description', 'gazebo.launch.py', gui=sim(), rviz=sim())
    s.esperar(topicos=['/scan', '/camera/image_raw', '/odom', '/joint_states',
                       '/controlador_torre/commands'], limite=120)
    s.rodar('ros2 topic list -t | grep -E "^/(camera/(image_raw|camera_info)|scan|cmd_vel|odom|'
            'tf|joint_states|gazebo/joint_states|joint_state_broadcaster/joint_states|'
            'controlador_torre/commands) "',
            titulo='sensores (câmera, lidar, odometria, juntas) e atuadores (esteiras, torre)')
    s.rodar('ros2 topic hz /scan', titulo='sensor: lidar em /scan', tempo=5)
    s.rodar('ros2 topic hz /camera/image_raw', titulo='sensor: câmera em /camera/image_raw',
            tempo=5)
    s.rodar("ros2 topic pub -t 30 -r 10 /cmd_vel geometry_msgs/msg/Twist "
            "'{angular: {z: 0.8}}' >/dev/null; "
            "ros2 topic pub -t 3 -r 10 /cmd_vel geometry_msgs/msg/Twist '{}' >/dev/null",
            titulo='atuador: esteiras por /cmd_vel (o robô gira no lugar por 3 s)', tempo=20)
    s.rodar("ros2 topic pub -1 /controlador_torre/commands std_msgs/msg/Float64MultiArray "
            "'{data: [0.6, -0.2]}' >/dev/null; sleep 3; "
            "ros2 topic pub -1 /controlador_torre/commands std_msgs/msg/Float64MultiArray "
            "'{data: [0.0, 0.0]}' >/dev/null",
            titulo='atuador: torre pan/tilt (ros2_control) vai a 0,6 rad e volta', tempo=30)
    s.manter()


def c1_3(s):
    visao_tp1(s)
    s.rodar('ros2 topic info -v /camera/image_raw | grep -E "Node name|Endpoint type|Reliability"',
            titulo='assíncrono: um publisher e os subscribers de /camera/image_raw')
    s.rodar('ros2 topic hz /camera/image_raw', tempo=6)
    s.rodar('ros2 service call /vision/status %sVisionStatus' % SRV, tempo=20,
            titulo='síncrono: um cliente chama o serviço /vision/status e espera a resposta')
    s.rodar('ros2 service call /vision/face_status %sFaceStatus' % SRV, tempo=20)
    s.manter()


def c1_4(s):
    visao_tp1(s)
    s.rodar('ros2 topic hz /vision/mask', tempo=6,
            titulo='máscara HSV (BGR → HSV, inRange, morfologia, contornos) em /vision/mask')
    s.rodar('ros2 topic echo --once /vision/faces | head -30', tempo=20,
            titulo='rostos (Haar) com as características extraídas (ORB, HOG) em /vision/faces')
    s.manter()


# ---------------------------------------------------------------------------------------------
# Competência 2 (TP2): interfaces, action, parâmetros, URDF, detecção e rastreamento
# ---------------------------------------------------------------------------------------------
def tp2(s, rviz):
    s.launch('projeto_bloco', 'tp2.launch.py', show=sim(), rviz=sim() if rviz else 'false')
    s.esperar(topicos=['/vision/deteccoes'], acoes=['/engajar_alvo'], nos=['/rastreador_yolo'],
              limite=90)


def c2_1(s):
    tp2(s, rviz=True)
    s.rodar('ros2 interface list | grep projeto_bloco_interfaces',
            titulo='interfaces próprias: .msg, .srv e .action')
    s.rodar('ros2 action list -t; ros2 service list -t | grep arma')
    s.rodar('ros2 run projeto_bloco cliente_engajar', tempo=90,
            titulo='action /engajar_alvo: goal, feedback a cada ciclo e result com métricas')
    s.rodar('ros2 run projeto_bloco cliente_engajar --ros-args -p tempo_travar_s:=5.0 '
            '-p cancelar_apos_s:=2.0', tempo=60, titulo='o mesmo goal, cancelado depois de 2 s')
    s.manter()


def c2_2(s):
    diga('\n[menu] ===== parte 1 de 2: o URDF do robô no RViz2, com sliders nas juntas =====')
    s.launch('projeto_bloco_description', 'display.launch.py', gui=sim())
    s.esperar(topicos=['/robot_description', '/joint_states'], limite=60)
    s.rodar('xacro "$(ros2 pkg prefix projeto_bloco_description)/share/projeto_bloco_description'
            '/urdf/robo_sniper.urdf.xacro" | grep -oE "<link name=\\"[^\\"]+\\"|'
            '<joint name=\\"[^\\"]+\\" type=\\"[^\\"]+\\"" | sed "s/^<//" | sort',
            titulo='links e joints do URDF (xacro)')
    s.manter('mexa os sliders da torre; Enter passa para a parte 2 (parâmetros)')
    s.encerrar()
    diga('\n[menu] ===== parte 2 de 2: parâmetros do YAML alterados com o nó rodando =====')
    tp2(s, rviz=False)
    # pesos YOLO11n oficiais, usados na troca de modelo em execução (baixados na 1ª vez)
    s.rodar('mkdir -p ~/.cache/projeto_bloco/modelos && "%s/.venv/bin/python" -c "from '
            'ultralytics import YOLO; YOLO(\'$HOME/.cache/projeto_bloco/modelos/yolo11n.pt\')" '
            '>/dev/null 2>&1; true' % WS)
    s.rodar('bash scripts/demo_parametros.sh', tempo=240,
            titulo='ros2 param get, set, load e dump no /rastreador_yolo (cerca de 1,5 min)')
    s.manter()


def c2_3(s):
    tp2(s, rviz=False)
    s.rodar('for p in modelo classes confianca frequencia_hz; do '
            'printf "%-14s " $p; ros2 param get /rastreador_yolo $p; done',
            titulo='detector: YOLOv8s treinado para a classe "alvo"')
    s.rodar('ros2 topic echo --once /vision/deteccoes | head -45', tempo=30,
            titulo='rastreamento: id do ByteTrack e posição/velocidade do filtro de Kalman')
    s.manter()


def c2_4(s):
    tp2(s, rviz=False)
    s.rodar('ros2 topic hz /vision/deteccoes', tempo=10,
            titulo='detecção em tempo real: taxa de /vision/deteccoes')
    treino = os.path.join(DOCS, 'tp2', 'treino_alvo_yolov8s_640')
    s.imagens(os.path.join(treino, 'results.png'), os.path.join(treino, 'val_batch0_pred.jpg'))
    diga('[menu] treino: scripts/alvos/ (gerador do dataset no Blender e treino), datasets/alvos/')
    s.manter()


# ---------------------------------------------------------------------------------------------
# Competência 3 (TP3): launch files, SLAM, TF, segmentação e percepção veicular
# ---------------------------------------------------------------------------------------------
def c3_1(s):
    s.launch('projeto_bloco', 'bringup.launch.py', filtro=FILTRO_BRINGUP, gui=sim(), rviz=sim())
    s.esperar(topicos=['/map', '/vision/segmented'], acoes=['/engajar_alvo'], limite=180)
    s.rodar('ros2 node list --no-daemon --spin-time 3',
            titulo='nós que o bringup.launch.py subiu, em sequência, com um comando')
    s.rodar('ros2 launch projeto_bloco bringup.launch.py --show-args | grep -A1 -E "^    \'" '
            '| grep -v "^--" | sed -n "1,18p"',
            titulo='argumentos do launch (os parâmetros dos nós vêm de config/*.yaml)')
    s.manter('o piloto percorre a rota e o mapa cresce no RViz2; Enter encerra e volta ao menu')


def c3_2(s):
    s.launch('projeto_bloco', 'bringup.launch.py', filtro=FILTRO_BRINGUP, gui=sim(), rviz=sim(),
             engajar='false')
    s.esperar(topicos=['/map', '/tf', '/joint_states'], limite=180)
    time.sleep(5)
    s.rodar('ros2 run tf2_tools view_frames -o frames --ros-args -p use_sim_time:=true '
            '2>&1 | tail -1; dot -Tpng frames.gv -o frames.png', cwd=s.pasta, tempo=40,
            titulo='árvore de TF (tf2_tools view_frames): map → odom → base_footprint → ...')
    s.imagens(os.path.join(s.pasta, 'frames.png'))
    for pai, filho in (('map', 'odom'), ('odom', 'base_footprint'),
                       ('base_link', 'torre_tilt_link')):
        s.rodar('stdbuf -oL ros2 run tf2_ros tf2_echo %s %s --ros-args -p use_sim_time:=true '
                '2>/dev/null | grep -m2 -E "Translation|RPY"' % (pai, filho), tempo=8,
                titulo='transformada %s → %s' % (pai, filho))
    s.manter()


def c3_3(s):
    s.launch('projeto_bloco', 'bringup.launch.py', filtro=FILTRO_BRINGUP, gui=sim(), rviz=sim(),
             show=sim(), piloto='false', engajar='false')
    s.esperar(topicos=['/vision/segmented', '/vision/segmentacao'], limite=180)
    s.rodar('ros2 topic hz /vision/segmented', tempo=8,
            titulo='máscaras por instância pintadas por classe em /vision/segmented')
    s.rodar('ros2 topic echo --once /vision/segmentacao | head -40', tempo=30,
            titulo='as instâncias (uma por alvo) em /vision/segmentacao')
    s.manter()


def c3_4(s):
    diga('[menu] análise dos protocolos (CAN FD, Ethernet automotiva, LIN) e dos sensores '
         'automotivos:\n       relatório do TP3, seção 4, e o diagrama abaixo')
    s.abrir(os.path.join(DOCS, 'tp3', 'arquitetura_veicular.svg'))
    diga('[menu] OpenCV na percepção veicular: o carro na via (janela do MetaDrive) e as placas '
         'na câmera dele (Hough Circle e Harris Corner); q fecha')
    s.metadrive('tp4_extras.deteccao_formas', '--mostrar', '--janela')
    s.imagens(os.path.join(WS, 'log', 'tp4_extras', 'formas', 'formas_etapas.jpg'))
    s.manter()


# ---------------------------------------------------------------------------------------------
# Competências 4 e 5 (TP4, TP5): navegação, behavior tree, bag, faixas, CNN, drone, BC
# ---------------------------------------------------------------------------------------------
def c4_1(s):
    s.launch('projeto_bloco', 'navegacao.launch.py', filtro=FILTRO_NAV, gui=sim(), rviz=sim(),
             encerrar='true')
    s.esperar(topicos=['/arvore/estado', '/amcl_pose'], limite=180)
    s.rodar('stdbuf -oL ros2 run tf2_ros tf2_echo map base_footprint --ros-args '
            '-p use_sim_time:=true 2>/dev/null | grep -m2 -E "Translation|RPY"', tempo=8,
            titulo='TF map → base_footprint (AMCL + odometria de encoder + URDF)')
    diga('\n[menu] ── a patrulha segue até o fim (cerca de 3 min); abaixo, as decisões da '
         'behavior tree e os postos')
    s.acompanhar()


def figuras_do_robo(s, pasta):
    s.imagens(*[os.path.join(pasta, nome) for nome in
                ('trajetoria.png', 'odometria_x_amcl.png', 'pausa_obstaculo.png')])
    s.manter()


def c4_2(s):
    s.script('reproduzir_tp4.sh', 'show:=' + sim(), SEM_EXTRAS='1')
    figuras_do_robo(s, os.path.join(WS, 'log', 'tp4'))


def faixas(s, figura):
    diga('[menu] o carro na via (janela do MetaDrive) e a detecção de faixas ao vivo na câmera '
         'dele; q fecha')
    s.metadrive('tp4_extras.deteccao_faixas', '--mostrar', '--janela')
    pasta = os.path.join(WS, 'log', 'tp4_extras', 'faixas')
    s.imagens(os.path.join(pasta, figura))
    s.rodar('python3 -c "import json; r = json.load(open(\'%s\')); '
            '[print(k, \'=\', v) for k, v in r.items() if not isinstance(v, (dict, list))]"'
            % os.path.join(pasta, 'faixas_resumo.json'), titulo='resumo (faixas_resumo.json)')
    s.manter()


def c4_3(s):
    faixas(s, 'faixas_etapas.jpg')


def c4_4(s):
    s.script('reproduzir_tp4_extras.sh', 'cnn')
    pasta = os.path.join(WS, 'log', 'tp4_extras')
    s.imagens(os.path.join(pasta, 'dataset_amostras.jpg'),
              os.path.join(pasta, 'cnn', 'cnn_curvas.png'))
    s.manter()


def c5_1(s):
    s.script('reproduzir.sh', 'show:=' + sim(), SEM_EXTRAS='1')
    figuras_do_robo(s, os.path.join(WS, 'log', 'tp5'))


def drone(s):
    s.janela('rqt_image_view', 'rqt_image_view', '/drone/profundidade_previa',
             topico='/drone/profundidade_previa')
    s.script('reproduzir_tp5_extras.sh', 'drone')
    pasta = os.path.join(WS, 'log', 'tp5_extras', 'drone')
    s.imagens(os.path.join(pasta, 'trajetoria_3d.png'),
              os.path.join(pasta, 'altitude_distancia.png'))
    s.manter()


def c5_3(s):
    faixas(s, 'faixas_reta_x_curva.jpg')


def c5_4(s):
    base = os.path.join(WS, 'log', 'tp5_extras', 'conducao')
    modelo = os.path.join(base, 'bc', 'bc.keras')
    if not os.path.isfile(modelo):
        modelo = os.path.join(DOCS, 'tp5', 'conducao', 'bc.keras')   # o da rodada do relatório
    pid = subprocess.run([os.path.join(VENV_MD, 'bin', 'python'), '-c', 'import simple_pid'],
                         stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL).returncode == 0
    if not pid and os.path.isdir(VENV_MD):
        s.primeiro_plano([os.path.join(VENV_MD, 'bin', 'pip'), 'install', '-q', '-r',
                          'requirements_tp5_extras.txt'])
    if not os.path.isfile(modelo):
        diga('[menu] não há modelo treinado: coletando 1000 quadros e treinando a CNN (minutos)')
        for etapa in ('coletar', 'histograma', 'treinar_bc'):
            if s.metadrive('tp5_extras.conducao.' + etapa) != 0:
                raise Falha('a etapa %s não terminou' % etapa)
        modelo = os.path.join(base, 'bc', 'bc.keras')
    diga('[menu] a CNN do Behavioral Cloning dirige o carro só com a câmera (2 episódios)')
    s.metadrive('tp5_extras.conducao.avaliar', '--controlador', 'bc', '--modelo', modelo,
                '--episodios', '2', '--nome', 'bc_ao_vivo', '--janela')
    figuras = [os.path.join(base, 'histograma.png'), os.path.join(base, 'bc', 'bc_curvas.png')]
    if not os.path.isfile(figuras[0]):     # sem rodada local: as figuras da rodada do relatório
        figuras = [os.path.join(DOCS, 'tp5', 'histograma.png'),
                   os.path.join(DOCS, 'tp5', 'conducao', 'bc_curvas.png')]
    s.imagens(*figuras)
    s.manter()


# ---------------------------------------------------------------------------------------------
# Extras: itens dos TPs 4 e 5 que não fazem parte do robô (pacotes tp4_extras e tp5_extras)
# ---------------------------------------------------------------------------------------------
def extra_tp4(*etapas, figuras=()):
    def roteiro(s):
        # JANELA=1: nas etapas faixas e formas, o carro na via e a detecção ao vivo
        s.script('reproduzir_tp4_extras.sh', *etapas, JANELA='1' if JANELAS else '0')
        s.imagens(*[os.path.join(WS, 'log', 'tp4_extras', f) for f in figuras])
        s.manter()
    return roteiro


def extra_tp5(*etapas, figuras=()):
    def roteiro(s):
        s.script('reproduzir_tp5_extras.sh', *etapas)
        s.imagens(*[os.path.join(WS, 'log', 'tp5_extras', f) for f in figuras])
        s.manter()
    return roteiro


FIG_TP4 = ('faixas/faixas_etapas.jpg', 'formas/formas_etapas.jpg', 'dataset_amostras.jpg',
           'cnn/cnn_curvas.png')
FIG_TP5 = ('drone/trajetoria_3d.png', 'conducao/histograma.png', 'conducao/bc/bc_curvas.png',
           'conducao/resultados/empurrao.png', 'ppo/ppo_curva.png', 'comparativo/barras.png')

COMPETENCIAS = {
    '1': 'Sistemas robóticos perceptivos básicos com ROS 2 e OpenCV (TP1)',
    '2': 'Interfaces avançadas em ROS 2, detecção e rastreamento com redes neurais (TP2)',
    '3': 'Localização, mapeamento (SLAM) e percepção veicular com launch files (TP3)',
    '4': 'Navegação autônoma 2D e percepção veicular com OpenCV e CNNs (TP4)',
    '5': 'Sistema completo: simulação avançada, Behavioral Cloning e reforço (TP5)',
    'e': 'Extras: itens dos TPs 4 e 5 fora do robô (pacotes tp4_extras e tp5_extras)',
}

# código, título, roteiro, o que abre, duração, pergunta da rubrica
OPCOES = [
    ('1.1', 'Ambiente ROS 2 e arquitetura (nós, tópicos, serviços, middleware)', c1_1,
     'projeto_bloco.launch.py: janelas do OpenCV (segmentado, mascara, rostos) e rqt_graph',
     'até o Enter',
     'O aluno configurou o ambiente de desenvolvimento para o ROS 2 e descreveu com precisão a '
     'arquitetura do sistema, abordando os nós, os tópicos, os serviços e o middleware de '
     'comunicação utilizados?'),
    ('1.2', 'Sensores, atuadores e componentes, com os tópicos padrão', c1_2,
     'gazebo.launch.py: Gazebo e RViz2 (lidar e câmera); o robô gira e a torre se move',
     'até o Enter',
     'O aluno identificou corretamente os sensores, os atuadores e os componentes (físicos ou '
     'simulados) do sistema robótico, mapeando de forma adequada os seus respectivos tópicos '
     'padrão no ROS 2?'),
    ('1.3', 'Publisher/Subscriber e Client/Server', c1_3,
     'projeto_bloco.launch.py: janelas do OpenCV; no terminal, o tópico da câmera e os serviços',
     'até o Enter',
     'O aluno implementou adequadamente a comunicação assíncrona baseada em tópicos '
     '(Publisher/Subscriber) e a comunicação síncrona baseada em serviços (Client/Server) '
     'utilizando o ROS 2?'),
    ('1.4', 'OpenCV: vídeo, espaços de cor, faces e características', c1_4,
     'projeto_bloco.launch.py: janelas segmentado, mascara (HSV) e rostos (Haar, ORB, HOG)',
     'até o Enter',
     'O aluno configurou corretamente o OpenCV e o utilizou para manipular imagens e vídeos, '
     'aplicar transformações em espaços de cor, detectar faces e extrair características visuais '
     'relevantes?'),
    ('2.1', 'Interfaces .msg/.srv e action com feedback e cancelamento', c2_1,
     'tp2.launch.py: janelas rastreamento e mira, RViz2 com a torre; action pelo terminal',
     'cerca de 1 min + Enter',
     'O aluno criou interfaces customizadas (.msg e .srv) no ROS 2 e implementou ações '
     'assíncronas que suportam o controle de tarefas de longa duração, incluindo envio de '
     'feedback e suporte ao cancelamento?'),
    ('2.2', 'Parâmetros dinâmicos e URDF (links, joints, sensores)', c2_2,
     'parte 1: display.launch.py (RViz2 e sliders); parte 2: tp2.launch.py e ros2 param',
     'cerca de 3 min',
     'O aluno parametrizou nós do ROS 2 de forma dinâmica e elaborou a descrição completa do '
     'robô móvel utilizando o formato URDF, incluindo a correta definição dos links, joints e '
     'sensores acoplados?'),
    ('2.3', 'Detector com aprendizado de máquina e rastreamento', c2_3,
     'tp2.launch.py: janela rastreamento (caixas, ids e velocidade) e mira',
     'até o Enter',
     'O aluno desenvolveu detectores de objetos empregando técnicas de aprendizado de máquina e '
     'implementou algoritmos de rastreamento do OpenCV para acompanhar objetos em vídeo?'),
    ('2.4', 'Redes treinadas e detecção em tempo real', c2_4,
     'tp2.launch.py: detecção ao vivo, taxa medida e as curvas do treino do YOLOv8s',
     'até o Enter',
     'O aluno treinou redes neurais com o objetivo de reconhecer padrões visuais e implementou a '
     'detecção de objetos operando em tempo real?'),
    ('3.1', 'Launch file que orquestra simulação, nós, parâmetros e visualização', c3_1,
     'bringup.launch.py: Gazebo, RViz2 (mapa, lidar, TF, imagens), SLAM, percepção e piloto',
     'até o Enter (rota de ~1,5 min)',
     'O aluno criou arquivos Launch no ROS 2 capazes de orquestrar múltiplos nós, carregar '
     'parâmetros do sistema e iniciar de forma integrada os ambientes de simulação e '
     'visualização?'),
    ('3.2', 'TFs e modelo cinemático (URDF) dando suporte ao SLAM', c3_2,
     'bringup.launch.py: Gazebo e RViz2 (TF e mapa); a árvore de TF aberta numa janela',
     'até o Enter',
     'O aluno interpretou corretamente as transformadas de referência (TFs) do ROS 2 e construiu '
     'o modelo cinemático 3D do robô utilizando URDF para dar suporte estrutural ao pipeline de '
     'SLAM?'),
    ('3.3', 'Segmentação semântica e por instância', c3_3,
     'bringup.launch.py com o robô parado diante dos alvos: janela segmentacao, Gazebo e RViz2',
     'até o Enter',
     'O aluno aplicou técnicas de segmentação semântica e segmentação por instância no '
     'processamento de imagens e vídeos, permitindo a análise avançada das cenas operacionais do '
     'robô?'),
    ('3.4', 'Protocolos veiculares, sensores automotivos e OpenCV veicular', c3_4,
     'diagrama da arquitetura veicular; o carro na via e as placas ao vivo no MetaDrive',
     'cerca de 1 min',
     'O aluno identificou protocolos de comunicação veicular e os principais sensores '
     'automotivos, aplicando os fundamentos do OpenCV direcionados especificamente aos desafios '
     'da percepção de veículos?'),
    ('4.1', 'Simulação, TFs e decisão por behavior tree', c4_1,
     'navegacao.launch.py: Gazebo e RViz2; patrulha com Nav2, pausa da árvore diante da caixa',
     'cerca de 3,5 min',
     'O aluno configurou e lançou simulações robóticas, publicando corretamente as transformadas '
     'de referência e implementando a lógica de tomada de decisão do robô baseada em árvores de '
     'comportamento (Behavior Trees)?'),
    ('4.2', 'Câmera e lidar no pipeline, navegação 2D e registro em bag', c4_2,
     'reproduzir_tp4.sh: patrulha com janelas, ros2 bag record, validação offline e gráficos',
     'cerca de 4 min',
     'O aluno integrou câmeras e sensores de profundidade ao pipeline do ROS 2, implementou o '
     'projeto de navegação 2D do robô e registrou adequadamente os dados da operação para '
     'posterior validação?'),
    ('4.3', 'Faixas: cor, bordas, perspectiva e filtragem', c4_3,
     'o carro na via e as faixas ao vivo no MetaDrive; figura das etapas (HSV, Canny, Hough, '
     'vista de cima)', 'cerca de 1 min',
     'O aluno implementou um pipeline de detecção de faixas de rolamento, aplicando técnicas do '
     'OpenCV como segmentação por cor, detecção de bordas, transformações de perspectiva e '
     'filtragem espacial?'),
    ('4.4', 'Data augmentation e arquitetura da CNN', c4_4,
     'treino da CNN de estados da via com e sem augmentation; amostras do dataset e curvas',
     '1 a 4 min (mais ~6,5 min se o dataset ainda não foi coletado)',
     'O aluno estruturou o workflow de Deep Learning incorporando técnicas de aumento de dados '
     '(data augmentation) e otimizou a arquitetura das redes neurais convolucionais para atuar '
     'de maneira eficiente nos ambientes de simulação?'),
    ('5.1', 'Simulação final do projeto: TFs e behavior tree', c5_1,
     'reproduzir.sh (parte do robô): Gazebo, RViz2, rastreamento e mira; bag, validação e '
     'gráficos', 'cerca de 4 min',
     'O aluno configurou e lançou a simulação final do projeto, publicando transformadas de '
     'referência e demonstrando a tomada de decisão autônoma utilizando árvores de comportamento '
     '(Behavior Trees) no ambiente simulado?'),
    ('5.2', 'Câmera de profundidade em simulação avançada (drone PX4), navegação e bag', drone,
     'drone.launch.py: Gazebo com o drone, prévia da câmera de profundidade, bag e gráficos',
     'cerca de 2 min',
     'O aluno integrou adequadamente os sensores de profundidade e as câmeras do hardware físico '
     '(ou da simulação avançada) ao pipeline ROS 2, garantindo o funcionamento da navegação e o '
     'registro de dados vitais no ROS2 Bag?'),
    ('5.3', 'Faixas no pipeline veicular: cor, bordas e transformações geométricas', c5_3,
     'o carro na via e as faixas ao vivo no MetaDrive; comparação reta × curva na vista de cima',
     'cerca de 1 min',
     'O aluno implementou a detecção de faixas do pipeline veicular, combinando segmentação por '
     'cor e detecção de bordas via OpenCV com as transformações geométricas e filtragem '
     'necessárias?'),
    ('5.4', 'Workflow de Deep Learning: Behavioral Cloning dirigindo', c5_4,
     'MetaDrive com a janela do simulador: a CNN dirige; histograma das ações e curvas do treino',
     'cerca de 2 min',
     'O aluno estruturou o workflow completo de Deep Learning, demonstrando desde o aumento dos '
     'dados gerados no simulador até a otimização da rede neural convolucional (Behavioral '
     'Cloning) para o controle da navegação?'),
    ('e1', 'TP4: detecção de faixas (HSV, Canny, Hough, vista de cima)',
     extra_tp4('faixas', figuras=FIG_TP4[:1] + ('faixas/faixas_reta_x_curva.jpg',)),
     'reproduzir_tp4_extras.sh faixas: o carro na via e a detecção ao vivo; figuras no fim',
     'menos de 1 min', ''),
    ('e2', 'TP4: placas com Hough Circle e Harris Corner',
     extra_tp4('formas', figuras=FIG_TP4[1:2]),
     'reproduzir_tp4_extras.sh formas: o carro na via e as placas ao vivo; figura no fim',
     'menos de 1 min', ''),
    ('e3', 'TP4: coleta do dataset de estados da via (500 quadros)',
     extra_tp4('dataset', figuras=FIG_TP4[2:3]),
     'reproduzir_tp4_extras.sh dataset; amostras no fim', 'cerca de 6,5 min', ''),
    ('e4', 'TP4: CNN com e sem data augmentation',
     extra_tp4('cnn', figuras=FIG_TP4[2:]),
     'reproduzir_tp4_extras.sh cnn; curvas no fim', '1 a 4 min (+ a coleta, se faltar)', ''),
    ('e5', 'TP4: todos os itens acima', extra_tp4(figuras=FIG_TP4),
     'reproduzir_tp4_extras.sh: as quatro etapas, com o carro na via nas duas primeiras',
     'cerca de 10 min', ''),
    ('e6', 'TP5: MoveIt 2, pick-and-place com o braço Panda', extra_tp5('manipulador'),
     'manipulador.launch.py com o RViz2: poses destino e pick-and-place desviando do anteparo',
     'cerca de 3,5 min', ''),
    ('e7', 'TP5: drone PX4 com desvio pela câmera de profundidade', drone,
     'drone.launch.py: Gazebo, prévia da profundidade, bag e gráficos do voo', 'cerca de 2 min',
     ''),
    ('e8', 'TP5: PID × Behavioral Cloning no MetaDrive',
     extra_tp5('conducao', figuras=FIG_TP5[1:4]),
     'reproduzir_tp5_extras.sh conducao; figuras no fim', 'cerca de 7 min', ''),
    ('e9', 'TP5: PPO (Stable Baselines3) no highway-env', extra_tp5('ppo', figuras=FIG_TP5[4:5]),
     'reproduzir_tp5_extras.sh ppo; curva no fim',
     'avaliação: 1 a 2 min; sem modelo salvo, treina antes (~19 min)', ''),
    ('e10', 'TP5: comparativo PID × BC × PPO', extra_tp5('comparar', figuras=FIG_TP5[5:]),
     'reproduzir_tp5_extras.sh comparar; gráfico de barras no fim', 'segundos', ''),
    ('e11', 'TP5: todos os itens acima', extra_tp5(figuras=FIG_TP5),
     'reproduzir_tp5_extras.sh', 'cerca de 31 min', ''),
]
POR_CODIGO = {opcao[0]: opcao for opcao in OPCOES}


# ---------------------------------------------------------------------------------------------
# Menu
# ---------------------------------------------------------------------------------------------
def mostrar_menu():
    diga('\n' + '═' * 96)
    diga(' ROBÔ SNIPER — demonstrações por pergunta da rubrica e extras dos TPs')
    diga('═' * 96)
    grupo = None
    for codigo, titulo, *_ in OPCOES:
        if codigo[0] != grupo:
            grupo = codigo[0]
            rotulo = 'Competência %s: ' % grupo if grupo != 'e' else ''
            diga('\n %s%s' % (rotulo, COMPETENCIAS[grupo]))
        diga('   %-4s %s' % (codigo, titulo))
    diga('\n   c    recompilar o workspace        k    encerrar sobras de simulação        '
         'q    sair')


def executar(codigo):
    codigo, titulo, roteiro, abre, duracao, pergunta = POR_CODIGO[codigo]
    diga('\n' + '─' * 96)
    diga(' %s  %s' % (codigo, titulo))
    if pergunta:
        diga(' Pergunta da rubrica: ' + pergunta)
    diga(' O que abre: ' + abre)
    diga(' Duração: %s. Ctrl+C interrompe e volta ao menu.' % duracao)
    diga('─' * 96)
    sessao = Sessao(codigo)
    try:
        preparar()
        roteiro(sessao)
    except KeyboardInterrupt:
        diga('\n[menu] interrompido')
    except Falha as erro:
        diga('\n[menu] NÃO DEU CERTO: %s' % erro)
    finally:
        sessao.encerrar()
    diga('[menu] opção %s encerrada' % codigo)


def ver_imagens(arquivos):
    """Visor das figuras: uma janela por arquivo; q, Esc ou fechar as janelas encerra."""
    import cv2
    signal.signal(signal.SIGINT, signal.SIG_DFL)     # o menu fecha o visor com SIGINT
    abertas = []
    for i, arquivo in enumerate(arquivos):
        imagem = cv2.imread(arquivo)
        if imagem is None:
            continue
        nome = os.path.basename(arquivo)
        altura, largura = imagem.shape[:2]
        fator = min(1.0, 1500.0 / largura, 850.0 / altura)
        cv2.namedWindow(nome, cv2.WINDOW_NORMAL | cv2.WINDOW_KEEPRATIO)
        cv2.resizeWindow(nome, int(largura * fator), int(altura * fator))
        cv2.moveWindow(nome, 60 + 70 * i, 40 + 50 * i)
        cv2.imshow(nome, imagem)
        abertas.append(nome)

    def aberta(nome):
        # WND_PROP_VISIBLE não existe no OpenCV com GTK (devolve -1 sempre); a propriedade
        # AUTOSIZE devolve -1, ou levanta erro, só depois que a janela foi fechada
        try:
            return cv2.getWindowProperty(nome, cv2.WND_PROP_AUTOSIZE) >= 0
        except cv2.error:
            return False

    while abertas:
        if cv2.waitKey(200) & 0xFF in (27, ord('q')):
            break
        abertas = [nome for nome in abertas if aberta(nome)]
    cv2.destroyAllWindows()


def main(argv):
    if argv and argv[0] == '--ver':
        ver_imagens(argv[1:])
        return 0
    if argv and argv[0] in ('-h', '--help'):
        diga(__doc__)
        return 0
    if argv and argv[0] == '--listar':
        signal.signal(signal.SIGPIPE, signal.SIG_DFL)      # `--listar | head` sem traceback
        for codigo, titulo, _, abre, duracao, _ in OPCOES:
            diga('%-4s %s\n       abre: %s (%s)' % (codigo, titulo, abre, duracao))
        return 0
    desconhecidas = [a for a in argv if a.lower() not in POR_CODIGO]
    if desconhecidas:
        diga('[menu] opção desconhecida: %s (veja --listar)' % ' '.join(desconhecidas))
        return 2
    for codigo in argv:
        executar(codigo.lower())
    if argv:
        return 0
    try:
        preparar()
    except Falha as erro:
        diga('[menu] ' + str(erro))
        return 1
    while True:
        mostrar_menu()
        try:
            escolha = input('\nOpção: ').strip().lower()
        except EOFError:
            break
        except KeyboardInterrupt:
            diga('\n[menu] (q sai)')
            continue
        if escolha in ('q', 'sair'):
            break
        if escolha == 'k':
            encerrar_sobras()
        elif escolha == 'c':
            try:
                preparar(recompilar=True)
            except Falha as erro:
                diga('[menu] ' + str(erro))
        elif escolha in POR_CODIGO:
            executar(escolha)
        elif escolha:
            diga('[menu] opção desconhecida: ' + escolha)
    return 0


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
