#!/usr/bin/env python3
"""troca_v2.py -- A10 v2: troca automatica mapeamento -> localizacao pura numa
execucao so, com o bag tocando sem pausa. NAO assina nenhum /gt/* (o GT so e
usado depois, pelo compare_v2.py, para medir).

Papeis:
  * PORTA: repassa /mapping/points_level -> /v2/points_level e
    /mapping/odom_2d -> /v2/odom_2d (desde a volta 1, nos dois modos). O
    Cartographer so le /v2/*. Na troca a porta RETEM as duas e, ao reabrir,
    publica em ordem de carimbo, num ritmo de 1 mensagem / PACE_S (o
    Cartographer assina com SensorDataQoS = best_effort KEEP_LAST 5,
    node.cpp:68; rajada perde mensagem).
  * DETECCAO: fim da volta 3 pela TF map->base_link do proprio Cartographer
    (afastou > FAR_M da 1a pose, voltou a < NEAR_M; 3 vezes). Depois espera a
    reta: |taxa de giro| (yaw de /mapping/odom_2d, janela RATE_WIN_S) < limiar
    por HOLD_S, com limite de MAX_DIST_M percorridos (passou disso, troca assim
    mesmo e registra reta=false).
  * TROCA (thread propria, nunca chama spin; o MultiThreadedExecutor continua
    girando porta, TF e respostas de servico):
      fecha a porta -> /finish_trajectory 0 -> assinantes de /v2/* caem a 0
      modo a: trajetoria 0 FINISHED + espera a otimizacao do finish (poses
              mudarem e estabilizarem, no maximo OPT_WAIT_MAX_S; se nao mudarem,
              registra otimizacao_nao_observada e segue) ->
              /write_state -> RESTART_REQUEST -> espera RESTARTED (o
              rodar_replay_localizacao.sh mata e sobe o no com -load_frozen_state) ->
              /get_trajectory_states repetido ate a trajetoria 0 FROZEN
      /trajectory_query 0 -> A (1o no), L (ultimo no, carimbo t_L)
      C = nuvem retida mais recente (carimbo t_C = origem do frame local da
          trajetoria 1, local_trajectory_builder_2d.cc:115-119)
      desejada = L o O(t_L)^-1 o O(t_C), O = /mapping/odom_2d interpolado
          (historico de ODOM_HIST_S, separado do buffer da porta); registra
          tambem a mesma conta com a TF odom->base_link e a diferenca
      /start_trajectory (lua de localizacao da v1) com inv(A)*desejada,
          relative_to_trajectory_id=0 (node.cpp:616 + pose_graph_2d.cc:1114)
      assinantes de /v2/* voltam a >= 1 -> publica odometria desde
          t_C - ODOM_PRE_S, C, e o resto retido, em ordem de carimbo -> porta
          aberta
  * ACOMPANHAMENTO: depois da troca, consulta a trajetoria 0 a cada
    MONITOR_PERIOD_S (a 1a apos 1 s) e registra o deslocamento medio/maximo
    dos nos contra o instantaneo da troca; quando o rodar_replay_localizacao.sh escreve
    BAG_ENDED, faz a consulta final e escreve FINAL_DONE.

Sentinelas em out_dir: V2_READY, RESTART_REQUEST/RESTARTED (modo a),
V2_SWITCH_DONE, V2_ERROR (com a mensagem), BAG_ENDED/FINAL_DONE.
Eventos em out_dir/eventos_v2.jsonl (t_sim e t_wall em cada linha).

Parametros de ajuste da deteccao (far_m, near_m, n_laps, yaw_rate_max_deg_s,
rate_window_s, hold_s, max_dist_m): config/troca_v2.yaml, carregado pelo
slam.launch.py; o padrao no codigo e o mesmo valor. As constantes em maiusculas
abaixo (prazos, porta, PACE_S) sao do protocolo com o Cartographer e ficam aqui.

AO VIVO (rodar_simulacao.sh, sempre; so modo b). Os padroes dos parametros abaixo
reproduzem o comportamento do replay, que nao muda:
  * ao_vivo:=true  -- a porta nunca morre por um erro ANTES do finish:
      - falha do run_ready ou do acompanhamento vira 'aviso' (V2_AVISO);
      - so dispara a troca com /finish_trajectory, /trajectory_query e
        /start_trajectory prontos;
      - falha ate o finish ser aceito: consulta /get_trajectory_states; se a
        trajetoria 0 continua ACTIVE, reabre a porta (segue mapeando, sem nova
        tentativa, sentinela V2_ABORTADA) e confere por ABORT_CONFIRM_S mais;
        se a 0 deixar de ser ACTIVE nesse tempo (o finish atrasado foi
        processado), ou se o Cartographer nao responder, fail() -> V2_ERROR;
      - falha depois do finish: fail() -> V2_ERROR e o no sai (o rodar_simulacao.sh freia
        o carro).
    Sem use_sim_time: os carimbos sao de parede e o campo t_sim dos eventos
    guarda a hora de parede.
  * esperar_voltas_carnode:=N (>0) -- a busca pela reta so comeca depois de N
    mensagens em /mapping/lap_closed (o CarNode congela o mapa ao fechar a
    volta N; a troca antes disso deixaria deteccoes das voltas 1..N alem do
    ultimo no da trajetoria 0).
  * troca_max_s:=S (>0) -- orcamento da troca, contado do fechamento da porta;
    cada passo da troca usa S como prazo no lugar de STEP_TIMEOUT_S.
"""
import bisect
import collections
import json
import math
import os
import sys
import threading
import time

import numpy as np
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time as RclpyTime
from geometry_msgs.msg import Pose
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Bool
from tf2_ros import Buffer, TransformException, TransformListener

from cartographer_ros_msgs.msg import StatusCode, TrajectoryStates
from cartographer_ros_msgs.srv import (FinishTrajectory, GetTrajectoryStates,
                                       StartTrajectory, TrajectoryQuery, WriteState)

from mapping_slam.svc_util_mt import StepError, call, call_once, wait_until
# Funcoes de pose 3D da v1, movidas sem mudanca do fase_b_start para o pose_util
# (o fase_b_start puxa o rosbag2_interfaces, que nao existe no Foxy)
from mapping_slam.pose_util import pose_compose, pose_inverse, pose_msg_to_arrays

HERE = os.path.dirname(os.path.abspath(__file__))


def _config_dir_padrao():
    """Padrao do loc_config_dir: share/mapping_slam/config (instalado pelo colcon).
    Rodando do codigo-fonte sem o pacote no indice do ament: src/slam/config, ao
    lado deste arquivo. O dirname(HERE)/config de antes, instalado sem symlink,
    caia no site-packages, onde nao ha .lua."""
    try:
        from ament_index_python.packages import (PackageNotFoundError,
                                                 get_package_share_directory)
    except ImportError:
        return os.path.join(os.path.dirname(HERE), 'config')
    try:
        return os.path.join(get_package_share_directory('mapping_slam'), 'config')
    except PackageNotFoundError:
        return os.path.join(os.path.dirname(HERE), 'config')


STEP_TIMEOUT_S = 20.0
FROZEN_POLL_TIMEOUT_S = 0.5     # cada /get_trajectory_states do laco do modo a
OPT_WAIT_MAX_S = 3.0            # modo a: espera maxima pela otimizacao do finish
OPT_POLL_S = 0.25
OPT_STABLE_EQUAL = 2            # consultas iguais seguidas depois de uma mudanca
GATE_KEEP_S = 3.0               # buffer da porta (por carimbo)
ODOM_HIST_S = 60.0              # historico so para O(t_L), O(t_C)
ODOM_PRE_S = 0.2                # odometria publicada antes de t_C ao reabrir
PACE_S = 0.005
MONITOR_PERIOD_S = 30.0
MONITOR_FIRST_S = 1.0
ABORT_CONFIRM_S = 3.0           # ao vivo: consultas da trajetoria 0 depois de abortar
ABORT_POLL_TIMEOUT_S = 0.5

STATE_NAMES = {TrajectoryStates.ACTIVE: 'ACTIVE', TrajectoryStates.FINISHED: 'FINISHED',
               TrajectoryStates.FROZEN: 'FROZEN', TrajectoryStates.DELETED: 'DELETED'}


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def stamp_ns(header):
    return header.stamp.sec * 1_000_000_000 + header.stamp.nanosec


def inv2(p):
    x, y, th = p
    c, s = math.cos(th), math.sin(th)
    return (-c * x - s * y, s * x - c * y, -th)


def comp2(a, b):
    ax, ay, ath = a
    bx, by, bth = b
    c, s = math.cos(ath), math.sin(ath)
    return (ax + c * bx - s * by, ay + s * bx + c * by, wrap(ath + bth))


def diff2(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1]), math.degrees(abs(wrap(a[2] - b[2])))


class Troca(Node):
    def __init__(self):
        super().__init__('troca_v2')
        p = self.declare_parameter
        p('modo', '')
        p('out_dir', '')
        p('loc_config_dir', _config_dir_padrao())
        p('loc_config_basename', 'fsds_cartographer_localization.lua')
        p('far_m', 50.0)
        p('near_m', 5.0)
        p('n_laps', 3)
        p('yaw_rate_max_deg_s', 8.0)
        p('rate_window_s', 0.2)
        p('hold_s', 0.5)
        p('max_dist_m', 40.0)
        p('ao_vivo', False)
        p('esperar_voltas_carnode', 0)
        p('troca_max_s', 0.0)
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.modo = g('modo')
        self.out_dir = g('out_dir')
        self.loc_dir = g('loc_config_dir')
        self.loc_base = g('loc_config_basename')
        self.far_m, self.near_m = float(g('far_m')), float(g('near_m'))
        self.n_laps = int(g('n_laps'))
        self.rate_max = math.radians(float(g('yaw_rate_max_deg_s')))
        self.rate_win_ns = int(float(g('rate_window_s')) * 1e9)
        self.hold_ns = int(float(g('hold_s')) * 1e9)
        self.max_dist = float(g('max_dist_m'))
        self.ao_vivo = bool(g('ao_vivo'))
        self.esperar_carnode = int(g('esperar_voltas_carnode'))
        self.troca_max_s = float(g('troca_max_s'))
        if self.modo not in ('a', 'b') or not self.out_dir:
            raise RuntimeError("parametros obrigatorios: modo:=a|b e out_dir")
        if self.ao_vivo and self.modo != 'b':
            raise RuntimeError("ao_vivo:=true so existe no modo b")
        # prazo de cada passo da troca (o replay segue com STEP_TIMEOUT_S)
        self.step_s = (self.troca_max_s if self.ao_vivo and self.troca_max_s > 0
                       else STEP_TIMEOUT_S)

        self.events_fh = open(os.path.join(self.out_dir, 'eventos_v2.jsonl'), 'a')
        self.events_lock = threading.Lock()
        self.stop_event = threading.Event()
        self.failed = False

        # ---- porta + deteccao: tudo sob self.lock
        self.lock = threading.Lock()
        self.gate = 'OPEN'                 # OPEN | HOLD | DRAIN
        self.held = []                     # (stamp_ns, kind, msg)  kind: 'odom' | 'pts'
        self.drain = collections.deque()
        self.last_in = {'odom': None, 'pts': None}
        # maior carimbo ja repassado a /v2/* (nuvem ou odometria) e o valor dele
        # no instante em que a porta fechou: o coletor do Cartographer tem UM
        # last_dispatched_time_ para todas as trajetorias (collate_by_trajectory
        # = false; ordered_multi_queue.cc:112, CHECK_LE fatal), entao nada da
        # trajetoria 1 pode ser mais antigo que isso.
        self.last_fwd_ns = None
        self.fwd_at_close_ns = None
        self.n_dropped_nonmono = {'odom': 0, 'pts': 0}
        self.odom_hist = collections.deque()   # (stamp_ns, x, y, yaw), ODOM_HIST_S
        self.phase = 'LAPS'                # LAPS | WAIT_STRAIGHT | SWITCHING | DONE
        self.origin = None
        self.away = False
        self.n_cross = 0
        self.cross_stamp = None
        self.dist = 0.0
        self.prev_odom_xy = None
        self.straight_since = None
        # ao vivo: voltas fechadas pelo CarNode e controle da troca
        self.n_lap_carnode = 0
        self.wait_carnode_logged = False
        self.last_not_ready_wall = None
        self.switch_lock = threading.Lock()
        self.switch_t0 = None              # time.monotonic() do fechamento da porta
        self.switch_step = None            # ultimo passo iniciado (para a mensagem de erro)
        self.switch_handled = False        # uma falha ja foi tratada (aborto ou fail)
        self.switch_completed = False      # troca chegou a reabrir a porta
        self.finish_accepted = False       # /finish_trajectory respondeu OK

        self.tf_buffer = Buffer(cache_time=Duration(seconds=ODOM_HIST_S))
        self.tf_listener = TransformListener(self.tf_buffer, self, spin_thread=True)

        gate_grp = MutuallyExclusiveCallbackGroup()
        det_grp = MutuallyExclusiveCallbackGroup()
        cli_grp = ReentrantCallbackGroup()
        pub_qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                             history=HistoryPolicy.KEEP_LAST, depth=50)
        self.pub = {
            'odom': self.create_publisher(Odometry, '/v2/odom_2d', pub_qos),
            'pts': self.create_publisher(PointCloud2, '/v2/points_level', pub_qos),
        }
        be = lambda d: QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,  # noqa: E731
                                  history=HistoryPolicy.KEEP_LAST, depth=d)
        self.create_subscription(Odometry, '/mapping/odom_2d', self.cb_odom, be(50),
                                 callback_group=gate_grp)
        self.create_subscription(PointCloud2, '/mapping/points_level', self.cb_pts, be(10),
                                 callback_group=gate_grp)
        self.create_timer(0.05, self.cb_detect, callback_group=det_grp)
        if self.esperar_carnode > 0:
            # CarNode: Bool(True) a cada volta fechada (reliable, depth 10)
            self.create_subscription(Bool, '/mapping/lap_closed', self.cb_lap_carnode, 10,
                                     callback_group=det_grp)
        if self.ao_vivo and self.troca_max_s > 0:
            self.create_timer(0.05, self.cb_budget, callback_group=det_grp)

        cl = lambda t, n: self.create_client(t, n, callback_group=cli_grp)  # noqa: E731
        self.finish_cli = cl(FinishTrajectory, '/finish_trajectory')
        self.states_cli = cl(GetTrajectoryStates, '/get_trajectory_states')
        self.query_cli = cl(TrajectoryQuery, '/trajectory_query')
        self.write_cli = cl(WriteState, '/write_state')
        self.start_cli = cl(StartTrajectory, '/start_trajectory')

        self.event('no_iniciado', modo=self.modo, far_m=self.far_m, near_m=self.near_m,
                   n_laps=self.n_laps, yaw_rate_max_deg_s=math.degrees(self.rate_max),
                   rate_window_s=self.rate_win_ns / 1e9, hold_s=self.hold_ns / 1e9,
                   max_dist_m=self.max_dist, loc_config=os.path.join(self.loc_dir, self.loc_base),
                   ao_vivo=self.ao_vivo, esperar_voltas_carnode=self.esperar_carnode,
                   troca_max_s=self.troca_max_s, prazo_passo_s=self.step_s)
        threading.Thread(target=self._guarded, args=(self.run_ready,), daemon=True).start()

    # ------------------------------------------------------------ util
    def sim_ns(self):
        return self.get_clock().now().nanoseconds

    def event(self, ev, **fields):
        rec = {'t_sim': round(self.sim_ns() / 1e9, 6), 't_wall': round(time.time(), 6), 'ev': ev}
        rec.update(fields)
        line = json.dumps(rec, separators=(',', ':'), default=float)
        with self.events_lock:
            self.events_fh.write(line + '\n')
            self.events_fh.flush()
        self.get_logger().info(f"[troca_v2] {ev} {json.dumps(fields, default=float)[:300]}")

    def sentinel(self, name, text=''):
        with open(os.path.join(self.out_dir, name), 'w') as fh:
            fh.write(text)

    def has_sentinel(self, name):
        return os.path.exists(os.path.join(self.out_dir, name))

    def fail(self, message):
        self.failed = True
        self.get_logger().error(f"[troca_v2] FALHOU: {message}")
        try:
            self.event('erro', mensagem=message)
        finally:
            self.sentinel('V2_ERROR', message + '\n')
            self.stop_event.set()

    def _guarded(self, fn):
        try:
            fn()
        except StepError as e:
            self.fail(str(e))
        except Exception as e:  # noqa: BLE001 -- qualquer erro inesperado vira V2_ERROR
            self.fail(f"erro inesperado em {fn.__name__}: {type(e).__name__}: {e}")

    def subs(self, topic):
        return self.count_subscribers(topic)

    def warn(self, message):
        """Ao vivo: erro que NAO derruba a porta."""
        self.get_logger().warn(f"[troca_v2] AVISO: {message}")
        self.event('aviso', mensagem=message)
        with open(os.path.join(self.out_dir, 'V2_AVISO'), 'a') as fh:
            fh.write(message + '\n')

    # ------------------------------------------------------------ prontidao
    def run_ready(self):
        try:
            wait_until(lambda: self.subs('/v2/points_level') >= 1 and self.subs('/v2/odom_2d') >= 1,
                       "cartographer_node assinar /v2/points_level e /v2/odom_2d (no inicio)",
                       STEP_TIMEOUT_S)
        except StepError as e:
            if not self.ao_vivo:
                raise
            self.warn(f"{e}; a porta segue repassando")
            return
        self.event('pronto')
        self.sentinel('V2_READY')

    # ------------------------------------------------------------ porta
    def _gate_in(self, kind, msg):
        """Chamado com self.lock. Devolve True se a mensagem deve ser
        publicada ja (porta aberta)."""
        st = stamp_ns(msg.header)
        last = self.last_in[kind]
        if last is not None and st <= last:
            self.n_dropped_nonmono[kind] += 1
            return False
        self.last_in[kind] = st
        if self.gate == 'OPEN':
            if self.last_fwd_ns is None or st > self.last_fwd_ns:
                self.last_fwd_ns = st
            return True
        if self.gate == 'HOLD':
            self.held.append((st, kind, msg))
            newest = st
            while self.held and self.held[0][0] < newest - int(GATE_KEEP_S * 1e9):
                self.held.pop(0)
        else:  # DRAIN: entra no fim da fila (o Cartographer reordena entre tipos)
            self.drain.append((st, kind, msg))
        return False

    def cb_pts(self, msg):
        with self.lock:
            now_pub = self._gate_in('pts', msg)
        if now_pub:
            self.pub['pts'].publish(msg)

    def cb_odom(self, msg):
        st = stamp_ns(msg.header)
        p = msg.pose.pose
        x, y, yaw = p.position.x, p.position.y, yaw_of(p.orientation)
        trigger = None
        not_ready = None
        with self.lock:
            if not self.odom_hist or st > self.odom_hist[-1][0]:
                self.odom_hist.append((st, x, y, yaw))
                while self.odom_hist[0][0] < st - int(ODOM_HIST_S * 1e9):
                    self.odom_hist.popleft()
            if self.phase == 'WAIT_STRAIGHT':
                trigger = self._check_straight(st, x, y)
                if trigger is not None and self.ao_vivo and not self._services_ready():
                    # nao fecha a porta sem os servicos: segue mapeando e tenta
                    # de novo na proxima odometria (aviso no maximo 1x/s)
                    now_w = time.monotonic()
                    if self.last_not_ready_wall is None or now_w - self.last_not_ready_wall > 1.0:
                        self.last_not_ready_wall = now_w
                        not_ready = trigger
                    trigger = None
                if trigger is not None:
                    self.switch_t0 = time.monotonic()
                    self.phase = 'SWITCHING'
                    self.gate = 'HOLD'     # esta mensagem ja fica retida
                    self.held = []
                    self.fwd_at_close_ns = self.last_fwd_ns
                    trigger['ultimo_repassado'] = (None if self.last_fwd_ns is None
                                                   else self.last_fwd_ns / 1e9)
            now_pub = self._gate_in('odom', msg)
        if now_pub:
            self.pub['odom'].publish(msg)
        if not_ready is not None:
            self.event('troca_adiada_servicos', **not_ready)
        if trigger is not None:
            self.event('gatilho_troca', **trigger)
            if self.ao_vivo:
                threading.Thread(target=self._switch_entry, daemon=True).start()
            else:
                threading.Thread(target=self._guarded, args=(self.run_switch,), daemon=True).start()

    def _services_ready(self):
        return (self.finish_cli.service_is_ready() and self.query_cli.service_is_ready()
                and self.start_cli.service_is_ready())

    def cb_lap_carnode(self, msg):
        with self.lock:
            self.n_lap_carnode += 1
            n = self.n_lap_carnode
        self.event('volta_carnode', n=n)

    def _rate_at(self, st):
        """|taxa de giro| (rad/s) de /mapping/odom_2d na janela que termina em st.
        Chamado com self.lock."""
        ref = None
        for s in reversed(self.odom_hist):
            if s[0] <= st - self.rate_win_ns:
                ref = s
                break
        if ref is None:
            return None
        cur = None
        for s in reversed(self.odom_hist):
            if s[0] <= st:
                cur = s
                break
        if cur is None or cur[0] == ref[0]:
            return None
        return abs(wrap(cur[3] - ref[3])) / ((cur[0] - ref[0]) / 1e9)

    def _check_straight(self, st, x, y):
        if self.prev_odom_xy is not None:
            self.dist += math.hypot(x - self.prev_odom_xy[0], y - self.prev_odom_xy[1])
        self.prev_odom_xy = (x, y)
        rate = self._rate_at(st)
        if rate is not None and rate < self.rate_max:
            if self.straight_since is None:
                self.straight_since = st
            if st - self.straight_since >= self.hold_ns:
                return dict(reta=True, dist_m=self.dist, taxa_deg_s=math.degrees(rate),
                            s_apos_cruzamento=(st - self.cross_stamp) / 1e9, odom_stamp=st / 1e9)
        else:
            self.straight_since = None
        if self.dist >= self.max_dist:
            return dict(reta=False, dist_m=self.dist,
                        taxa_deg_s=None if rate is None else math.degrees(rate),
                        s_apos_cruzamento=(st - self.cross_stamp) / 1e9, odom_stamp=st / 1e9)
        return None

    # ------------------------------------------------------------ deteccao de volta
    def cb_detect(self):
        if self.phase != 'LAPS':
            return
        if self.n_cross < self.n_laps:
            try:
                tf = self.tf_buffer.lookup_transform('map', 'base_link', RclpyTime())
            except TransformException:
                return
            x, y = tf.transform.translation.x, tf.transform.translation.y
            if self.origin is None:
                self.origin = (x, y)
                self.event('origem', pm=[x, y])
                return
            d = math.hypot(x - self.origin[0], y - self.origin[1])
            if not self.away and d > self.far_m:
                self.away = True
            elif self.away and d < self.near_m:
                self.away = False
                self.n_cross += 1
                tf_stamp = stamp_ns(tf.header) / 1e9
                self.event('cruzamento', n=self.n_cross, pm=[x, y, yaw_of(tf.transform.rotation)],
                           tf_stamp=tf_stamp, d_origem_m=d)
            if self.n_cross < self.n_laps:
                return
        # ao vivo: o CarNode precisa ter fechado (e congelado) a volta N antes
        if self.esperar_carnode > 0:
            with self.lock:
                n_car = self.n_lap_carnode
            if n_car < self.esperar_carnode:
                if not self.wait_carnode_logged:
                    self.wait_carnode_logged = True
                    self.event('esperando_volta_carnode', voltas_carnode=n_car,
                               precisa=self.esperar_carnode)
                return
        with self.lock:
            self.cross_stamp = self.odom_hist[-1][0] if self.odom_hist else self.sim_ns()
            self.dist = 0.0
            self.prev_odom_xy = None
            self.straight_since = None
            self.phase = 'WAIT_STRAIGHT'
            n_car = self.n_lap_carnode
        self.event('esperando_reta', **({'voltas_carnode': n_car}
                                         if self.esperar_carnode > 0 else {}))

    # ------------------------------------------------------------ consultas
    def query_traj0(self, timeout_s=STEP_TIMEOUT_S):
        r = call(self.query_cli, '/trajectory_query', TrajectoryQuery.Request(trajectory_id=0),
                 timeout_s)
        if not r.trajectory:
            raise StepError("/trajectory_query devolveu 0 nos para trajectory_id=0")
        return r.trajectory

    @staticmethod
    def nodes_xy(traj):
        return {stamp_ns(ps.header): (ps.pose.position.x, ps.pose.position.y) for ps in traj}

    @staticmethod
    def displacement(ref, cur):
        common = [k for k in ref if k in cur]
        if not common:
            return None
        d = np.array([math.hypot(cur[k][0] - ref[k][0], cur[k][1] - ref[k][1]) for k in common])
        return dict(n=len(common), media_m=float(d.mean()), max_m=float(d.max()))

    def traj0_state(self, resp):
        if resp is None:
            return None
        ts = resp.trajectory_states
        for tid, st in zip(ts.trajectory_id, ts.trajectory_state):
            if tid == 0:
                return st
        return None

    def wait_traj0_state(self, wanted, description, per_call_timeout_s):
        """Repete /get_trajectory_states com requisicao NOVA a cada vez
        (timeout curto), ate a trajetoria 0 ficar em `wanted`."""
        deadline = time.monotonic() + STEP_TIMEOUT_S
        last = None
        n = 0
        while time.monotonic() < deadline:
            n += 1
            resp = call_once(self.states_cli, GetTrajectoryStates.Request(), per_call_timeout_s)
            last = self.traj0_state(resp)
            if last == wanted:
                return n
            time.sleep(0.05)
        raise StepError(f"{description} nao aconteceu em {STEP_TIMEOUT_S:.0f} s "
                        f"(ultimo estado visto: {STATE_NAMES.get(last, last)}, {n} consultas)")

    # ------------------------------------------------------------ odometria O(t)
    def odom_at(self, t_ns):
        with self.lock:
            hist = list(self.odom_hist)
        stamps = [h[0] for h in hist]
        i = bisect.bisect_left(stamps, t_ns)
        if i < len(hist) and stamps[i] == t_ns:
            h = hist[i]
            return (h[1], h[2], h[3])
        if i == 0 or i >= len(hist):
            raise StepError(
                f"carimbo {t_ns / 1e9:.3f} fora do historico de /mapping/odom_2d "
                f"([{stamps[0] / 1e9 if stamps else float('nan'):.3f}, "
                f"{stamps[-1] / 1e9 if stamps else float('nan'):.3f}] s)")
        a, b = hist[i - 1], hist[i]
        f = (t_ns - a[0]) / (b[0] - a[0])
        return (a[1] + f * (b[1] - a[1]), a[2] + f * (b[2] - a[2]),
                wrap(a[3] + f * wrap(b[3] - a[3])))

    def tf_odom_at(self, t_ns):
        tf = self.tf_buffer.lookup_transform('odom', 'base_link', RclpyTime(nanoseconds=t_ns))
        t = tf.transform
        return (t.translation.x, t.translation.y, yaw_of(t.rotation))

    # ------------------------------------------------------------ troca
    def _step(self, name):
        """Marca o passo atual; ao vivo, para a thread se a falha ja foi tratada."""
        self.switch_step = name
        if self.switch_handled:
            raise StepError(f"troca ja tratada como falha (passo {name})")

    def _switch_entry(self):
        """Ao vivo: run_switch com tratamento de falha que separa antes/depois do finish."""
        try:
            self.run_switch()
        except StepError as e:
            self._switch_failed(str(e))
        except Exception as e:  # noqa: BLE001
            self._switch_failed(f"erro inesperado em run_switch: {type(e).__name__}: {e}")

    def cb_budget(self):
        t0 = self.switch_t0
        if t0 is None or time.monotonic() - t0 <= self.troca_max_s:
            return
        with self.switch_lock:
            if self.switch_handled or self.switch_completed:
                return
        msg = (f"troca passou do orcamento de {self.troca_max_s:.2f} s "
               f"(passo em andamento: {self.switch_step})")
        threading.Thread(target=self._switch_failed, args=(msg,), daemon=True).start()

    def _switch_failed(self, message):
        with self.switch_lock:
            if self.switch_handled:
                return
            self.switch_handled = True
            abort = self.ao_vivo and not self.finish_accepted and not self.switch_completed
        if not abort:
            self.fail(message)
            return
        try:
            self._abort(message)
        except Exception as e:  # noqa: BLE001
            self.fail(f"{message}; e o aborto falhou: {type(e).__name__}: {e}")

    def _abort(self, message):
        """Falha ANTES de o finish ser aceito: se a trajetoria 0 continua
        ACTIVE, reabre a porta e segue mapeando; confere por ABORT_CONFIRM_S
        que um finish atrasado nao foi processado depois."""
        resp = call_once(self.states_cli, GetTrajectoryStates.Request(), ABORT_POLL_TIMEOUT_S)
        st = self.traj0_state(resp)
        if st is not None and st != TrajectoryStates.ACTIVE:
            self.fail(f"{message}; trajetoria 0 ficou {STATE_NAMES.get(st, st)} "
                      "(o finish foi processado), sem como voltar a mapear")
            return
        lim = self.fwd_at_close_ns
        n_pub = self.drain_gate(0 if lim is None else lim + 1)
        with self.lock:
            self.phase = 'ABORTADA'
        self.event('troca_abortada_segue_mapeando', motivo=message,
                   estado_traj0=STATE_NAMES.get(st, st), publicadas_em_ordem=n_pub)
        self.sentinel('V2_ABORTADA', message + '\n')
        deadline = time.monotonic() + ABORT_CONFIRM_S
        n_ok = 0
        while time.monotonic() < deadline:
            resp = call_once(self.states_cli, GetTrajectoryStates.Request(), ABORT_POLL_TIMEOUT_S)
            st = self.traj0_state(resp)
            if st is not None and st != TrajectoryStates.ACTIVE:
                self.fail(f"{message}; depois do aborto a trajetoria 0 ficou "
                          f"{STATE_NAMES.get(st, st)} (finish atrasado processado)")
                return
            if st == TrajectoryStates.ACTIVE:
                n_ok += 1
            time.sleep(0.1)
        if n_ok == 0:
            self.fail(f"{message}; o Cartographer nao respondeu /get_trajectory_states "
                      f"em {ABORT_CONFIRM_S:.0f} s depois do aborto")
            return
        self.event('aborto_confirmado', consultas_active=n_ok)

    def run_switch(self):
        t0 = time.monotonic()
        self.event('porta_fechada')

        self._step('finish_trajectory')
        r = call(self.finish_cli, '/finish_trajectory', FinishTrajectory.Request(trajectory_id=0),
                 self.step_s)
        if r.status.code != StatusCode.OK:
            raise StepError(f"/finish_trajectory 0 falhou: {r.status.message}")
        with self.switch_lock:
            if self.switch_handled:     # o orcamento estourou antes: o aborto decide
                raise StepError("finish respondeu OK depois de a troca ser abortada")
            self.finish_accepted = True
        self.event('finish_ok')
        self._step('assinantes_zerados')
        wait_until(lambda: self.subs('/v2/points_level') == 0 and self.subs('/v2/odom_2d') == 0,
                   "assinantes de /v2/points_level e /v2/odom_2d cairem a 0 depois do finish",
                   self.step_s)
        self.event('assinantes_zerados')

        if self.modo == 'a':
            self.switch_a_save_and_restart()

        self._step('trajectory_query')
        traj = self.query_traj0(self.step_s)
        A_pos, A_quat = pose_msg_to_arrays(traj[0].pose)
        L = traj[-1]
        t_L = stamp_ns(L.header)
        L2 = (L.pose.position.x, L.pose.position.y, yaw_of(L.pose.orientation))
        self.ref_nodes = self.nodes_xy(traj)
        self.event('anchors', n_nos=len(traj), A=[float(v) for v in A_pos],
                   A_yaw=yaw_of(traj[0].pose.orientation), L=list(L2), t_L=t_L / 1e9)

        # C: a nuvem retida mais recente, e mais nova que tudo o que ja foi
        # repassado a trajetoria 0 (as nuvens chegam ~64 ms atrasadas em relacao
        # ao carimbo e a odometria ~5 ms, entao a 1a nuvem retida costuma ser
        # mais VELHA que a ultima odometria repassada -> CHECK_LE fatal no coletor).
        lim = self.fwd_at_close_ns
        self._step('nuvem_C')
        wait_until(lambda: self.pick_c() is not None,
                   "chegar na porta uma nuvem mais nova que o ultimo carimbo repassado a "
                   f"/v2/* ({'nenhum' if lim is None else f'{lim / 1e9:.3f}'})",
                   self.step_s)
        t_C = self.pick_c()
        with self.lock:
            n_old = sum(1 for h in self.held if h[1] == 'pts' and h[0] < t_C)
        self.event('nuvem_C', t_C=t_C / 1e9,
                   ultimo_repassado=None if lim is None else lim / 1e9,
                   t_C_menos_ultimo_repassado_ms=None if lim is None else (t_C - lim) / 1e6,
                   nuvens_anteriores_descartadas=n_old)
        wait_until(lambda: self.odom_hist and self.odom_hist[-1][0] > t_C,
                   f"chegar odometria depois de t_C={t_C / 1e9:.3f}", self.step_s)

        O_L, O_C = self.odom_at(t_L), self.odom_at(t_C)
        rel = comp2(inv2(O_L), O_C)
        D2 = comp2(L2, rel)
        with self.lock:
            rate_C = self._rate_at(t_C)
        info = dict(t_C=t_C / 1e9, dt_C_menos_L_s=(t_C - t_L) / 1e9,
                    taxa_giro_tC_deg_s=None if rate_C is None else math.degrees(rate_C),
                    O_L=list(O_L), O_C=list(O_C), rel_odom=list(rel), desejada=list(D2))
        try:
            rel_tf = comp2(inv2(self.tf_odom_at(t_L)), self.tf_odom_at(t_C))
            D2_tf = comp2(L2, rel_tf)
            dxy, dyaw = diff2(D2, D2_tf)
            rdxy, rdyaw = diff2(rel, rel_tf)
            info.update(desejada_tf=list(D2_tf), dif_fontes_desejada_m=dxy,
                        dif_fontes_desejada_deg=dyaw, dif_fontes_rel_m=rdxy,
                        dif_fontes_rel_deg=rdyaw)
        except TransformException as e:
            info.update(dif_fontes_erro=str(e))
        self.event('pose_propagada', **info)

        D_pos = np.array([D2[0], D2[1], L.pose.position.z])
        D_quat = np.array([0.0, 0.0, math.sin(D2[2] / 2), math.cos(D2[2] / 2)])
        Ai_pos, Ai_quat = pose_inverse(A_pos, A_quat)
        rel_pos, rel_quat = pose_compose(Ai_pos, Ai_quat, D_pos, D_quat)
        rel_quat = rel_quat / np.linalg.norm(rel_quat)
        pose_msg = Pose()
        pose_msg.position.x, pose_msg.position.y, pose_msg.position.z = (float(v) for v in rel_pos)
        (pose_msg.orientation.x, pose_msg.orientation.y,
         pose_msg.orientation.z, pose_msg.orientation.w) = (float(v) for v in rel_quat)
        self._step('start_trajectory')
        sr = call(self.start_cli, '/start_trajectory', StartTrajectory.Request(
            configuration_directory=self.loc_dir, configuration_basename=self.loc_base,
            use_initial_pose=True, initial_pose=pose_msg, relative_to_trajectory_id=0),
            self.step_s)
        if sr.status.code != StatusCode.OK:
            raise StepError(f"/start_trajectory falhou: {sr.status.message}")
        self.event('start_ok', trajectory_id=sr.trajectory_id,
                   relative_pose=[float(v) for v in rel_pos] + [float(v) for v in rel_quat])
        self._step('assinantes_de_volta')

        wait_until(lambda: self.subs('/v2/points_level') >= 1 and self.subs('/v2/odom_2d') >= 1,
                   "cartographer_node voltar a assinar /v2/points_level e /v2/odom_2d "
                   "depois do /start_trajectory", self.step_s)
        self.event('assinantes_de_volta')

        with self.switch_lock:
            if self.switch_handled:
                raise StepError("troca ja tratada como falha antes de reabrir a porta")
            self.switch_completed = True
        n_pub = self.drain_gate(t_C)
        self.event('porta_aberta', publicadas_em_ordem=n_pub,
                   troca_parede_s=time.monotonic() - t0,
                   descartadas_carimbo_repetido=dict(self.n_dropped_nonmono))
        with self.lock:
            self.phase = 'DONE'
        self.sentinel('V2_SWITCH_DONE')
        threading.Thread(target=self._guarded, args=(self.run_monitor,), daemon=True).start()

    def switch_a_save_and_restart(self):
        self.wait_traj0_state(TrajectoryStates.FINISHED,
                              "trajetoria 0 aparecer FINISHED (no antigo)", STEP_TIMEOUT_S)
        # A otimizacao enfileirada pelo finish e assincrona, o write_state nao
        # espera por ela e as poses so mudam quando ela TERMINA: FINISHED
        # visivel = otimizacao pendente ou rodando. Espera as poses mudarem e
        # depois ficarem iguais em OPT_STABLE_EQUAL consultas seguidas, por no
        # maximo OPT_WAIT_MAX_S; se nada mudar, segue sem erro.
        t0 = time.monotonic()
        deadline = t0 + OPT_WAIT_MAX_S
        first = prev = self.nodes_xy(self.query_traj0())
        n = 1
        changed = False
        t_change = None
        equal_run = 0
        resultado = None
        while time.monotonic() < deadline:
            time.sleep(OPT_POLL_S)
            cur = self.nodes_xy(self.query_traj0())
            n += 1
            if cur != prev:
                changed = True
                t_change = time.monotonic() - t0
                equal_run = 0
            elif changed:
                equal_run += 1
            prev = cur
            if changed and equal_run >= OPT_STABLE_EQUAL:
                resultado = 'estabilizou'
                break
        if resultado is None:
            resultado = 'nao_estabilizou_em_3s' if changed else 'otimizacao_nao_observada'
        last_key = max(first)
        moved = self.displacement(first, prev) or {}
        self.event('espera_otimizacao', resultado=resultado, consultas=n,
                   espera_s=time.monotonic() - t0, mudou_apos_s=t_change,
                   L_moveu_m=math.hypot(prev[last_key][0] - first[last_key][0],
                                        prev[last_key][1] - first[last_key][1]),
                   nos_moveram_media_m=moved.get('media_m'), nos_moveram_max_m=moved.get('max_m'))

        pbstream = os.path.join(self.out_dir, 'mapa_v2.pbstream')
        w = call(self.write_cli, '/write_state',
                 WriteState.Request(filename=pbstream, include_unfinished_submaps=True),
                 STEP_TIMEOUT_S)
        if w.status.code != StatusCode.OK:
            raise StepError(f"/write_state falhou: {w.status.message}")
        self.event('write_state_ok', arquivo=pbstream)

        self.sentinel('RESTART_REQUEST')
        wait_until(lambda: self.has_sentinel('RESTARTED'),
                   "rodar_replay_localizacao.sh reiniciar o cartographer_node (sentinela RESTARTED)",
                   STEP_TIMEOUT_S, period_s=0.05)
        self.event('reiniciado')
        n = self.wait_traj0_state(TrajectoryStates.FROZEN,
                                  "no novo responder /get_trajectory_states com a trajetoria 0 "
                                  "FROZEN", FROZEN_POLL_TIMEOUT_S)
        self.event('no_novo_pronto', consultas=n)

    def pick_c(self):
        """Carimbo da nuvem retida mais recente que seja mais nova que o ultimo
        carimbo repassado a /v2/* antes de a porta fechar; None se ainda nao ha."""
        lim = self.fwd_at_close_ns
        with self.lock:
            cand = [h[0] for h in self.held
                    if h[1] == 'pts' and (lim is None or h[0] > lim)]
        return max(cand) if cand else None

    def drain_gate(self, t_C):
        lim = self.fwd_at_close_ns
        with self.lock:
            # nuvens anteriores a C ficam de fora; nada <= ultimo repassado entra
            items = [h for h in self.held
                     if (lim is None or h[0] > lim)
                     and ((h[1] == 'odom' and h[0] >= t_C - int(ODOM_PRE_S * 1e9))
                          or (h[1] == 'pts' and h[0] >= t_C))]
            # ordem de carimbo; com carimbo igual, odometria antes da nuvem
            items.sort(key=lambda h: (h[0], 0 if h[1] == 'odom' else 1))
            self.drain = collections.deque(items)
            self.held = []
            self.gate = 'DRAIN'
        n = 0
        while True:
            with self.lock:
                if not self.drain:
                    self.gate = 'OPEN'
                    break
                _st, kind, msg = self.drain.popleft()
            self.pub[kind].publish(msg)
            n += 1
            time.sleep(PACE_S)
        return n

    # ------------------------------------------------------------ acompanhamento
    def run_monitor(self):
        if not self.ao_vivo:
            return self._run_monitor()
        try:
            self._run_monitor()
        except Exception as e:  # noqa: BLE001 -- ao vivo o acompanhamento e so medida
            self.warn(f"acompanhamento da trajetoria 0 parou: {type(e).__name__}: {e}")
            if self.has_sentinel('BAG_ENDED'):
                self.sentinel('FINAL_DONE')

    def _run_monitor(self):
        next_q = time.monotonic() + MONITOR_FIRST_S
        while not self.stop_event.is_set():
            if self.has_sentinel('BAG_ENDED'):
                disp = self.displacement(self.ref_nodes, self.nodes_xy(self.query_traj0()))
                self.event('deslocamento_traj0_final', **(disp or {}))
                self.sentinel('FINAL_DONE')
                return
            if time.monotonic() >= next_q:
                disp = self.displacement(self.ref_nodes, self.nodes_xy(self.query_traj0()))
                self.event('deslocamento_traj0', **(disp or {}))
                next_q = time.monotonic() + MONITOR_PERIOD_S
            time.sleep(0.2)

    def close(self):
        with self.events_lock:
            self.events_fh.close()


def main():
    rclpy.init()
    try:
        node = Troca()
    except RuntimeError as e:
        print(f"[troca_v2] ERRO: {e}", file=sys.stderr)
        rclpy.try_shutdown()
        sys.exit(1)
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    th = threading.Thread(target=ex.spin, daemon=True)
    th.start()
    try:
        while rclpy.ok() and not node.stop_event.wait(0.2):
            # rclpy.ok() falso = encerramento normal (SIGINT), nao e erro
            if node.ao_vivo and not th.is_alive() and rclpy.ok():
                # um callback levantou excecao e o executor parou: a porta
                # nao repassa mais nada -> erro claro (o rodar_simulacao.sh freia o carro)
                node.fail("o executor parou (excecao num callback; ver troca_v2.log)")
    except KeyboardInterrupt:
        pass
    finally:
        ex.shutdown(timeout_sec=2.0)
        node.close()
        node.destroy_node()
        rclpy.try_shutdown()
    sys.exit(1 if node.failed else 0)


if __name__ == '__main__':
    main()
