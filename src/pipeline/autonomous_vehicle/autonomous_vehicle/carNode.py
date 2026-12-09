"""CarNode (versao FSDS): casca ROS2 + FSDS em volta de core.Mission.

Fluxo por frame (disparado pela CHEGADA dos cones, como no carro real):
    /lidar_node/cones [lateral, frente, classe] (base_link)
      -> pose map (TF map->base_link, SLAM) e pose odom (TF odom->base_link)
      -> velocidade da INS (/imu/odometry do SBG Ellipse2-D)
      -> Mission.step(): mapa global, detector de volta, EXPLORE/TRACK,
         rota local ou janela da trajetoria global, pure pursuit + PID
      -> client.setCarControls (FSDS)

INS: este no NAO sabe se fala com o SBG real (sbg_device, no carro) ou com o
sbg_mock.py (simulacao) -- os dois publicam o mesmo /imu/odometry e a mesma TF
odom->base_link. O FSDS aqui so e usado para ATUAR (setCarControls) e para a
percepcao interna opcional.

Toda a logica fica em core.py (sem ROS), que o simulador 2D tambem roda.
Telemetria: <MAPPING_RUN_DIR>/carNode.jsonl (ver telemetry.py).

Parametros ROS principais:
    cones_topic              (/lidar_node/cones)  saida da Percepcao (FSDS: main.py)
    cones_msg                ('posearray') contrato com carimbo (abaixo);
                             'array' = contrato antigo Float32MultiArray, sem carimbo

Contrato /lidar_node/cones (Percepcao -> Mapeamento), geometry_msgs/PoseArray:
    header.stamp     horario da CAPTURA do LiDAR usado nos cones (nao o de envio)
    header.frame_id  frame em que os cones estao (base_link; outro frame e
                     convertido pela TF NAQUELE horario)
    poses[i].position.x  frente (m)
    poses[i].position.y  ESQUERDA (m)  (REP-103; = -lateral do contrato antigo)
    poses[i].position.z  classe: 0 azul, 1 amarelo, 2 laranja grande, 3 laranja
                         (3 = laranja pequeno; fora de 0..3 ou a mais de CONES_CLASS_TOL
                         de um inteiro -> cone descartado e contado)
    orientation          ignorada
    poses vazio          "nao ha cones" (mantem o watchdog vivo)
    QoS                  assinado com qos_profile_sensor_data (BEST_EFFORT): recebe
                         a Percepcao (best_effort) e o bridge do FSDS (reliable)
    No carro: cones_topic:=/lidar_node/final_array, SO depois que a Percepcao trocar
    o tipo desse topico para PoseArray (hoje e Float32MultiArray: com o tipo errado
    nada chega e o watchdog freia). Cone com NaN/inf e descartado.
    Telemetria 'cones_contrato' a cada 5 s: idade (chegada - carimbo), descartes.
    Ver docs/INTERFACES.md.
    use_internal_perception  (False) True = YOLO proprio (modo antigo)
    min_distance_traveled_m / position_threshold_m / heading_threshold_deg /
    rearm_distance_m         detector de volta
    cones_timeout_s          (0.5) sem cones novos por mais que isso -> freia
    ins_odom_topic           (/imu/odometry) odometria da INS (sbg_ros2_driver)
    ins_timeout_s            (0.2) sem INS por mais que isso -> freia
"""
import dataclasses
import os
import sys

import numpy as np
import math
import threading
import time
import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.duration import Duration
from rclpy.qos import qos_profile_sensor_data
from rcl_interfaces.msg import SetParametersResult
from std_msgs.msg import Bool, Float32MultiArray, MultiArrayDimension, String
from nav_msgs.msg import Path, Odometry
from geometry_msgs.msg import PoseStamped, PoseArray
from tf2_ros import Buffer, TransformListener, TransformException
from cartographer_ros_msgs.srv import TrajectoryQuery   # vem do apt (ros-humble-cartographer-ros)

from .core import Mission, TRACK
from . import globalPlanning
from .planner_params import PlannerParams
from .frames import yaw_from_quat, wrap_angle
from .telemetry import Telemetry
from .coneMapper import ConeMapper


def _raiz():
    """Raiz do mapping_cartographer: MAPPING_ROOT ou a pasta acima que tem .mapping_root."""
    if os.environ.get("MAPPING_ROOT"):
        return os.environ["MAPPING_ROOT"]
    d = os.path.dirname(os.path.abspath(__file__))
    while d != os.path.dirname(d):
        if os.path.exists(os.path.join(d, ".mapping_root")):
            return d
        d = os.path.dirname(d)
    raise RuntimeError("Raiz do mapping_cartographer nao encontrada: defina MAPPING_ROOT")


ROOT = _raiz()
ENGINE = os.environ.get("MAPPING_ENGINE_DIR") or os.path.join(os.path.dirname(ROOT), "mapping_engine")
fsds_lib_path = os.path.join(ENGINE, "fsds_python")
sys.path.insert(0, fsds_lib_path)
import fsds  # noqa: E402

INTERNAL_PERCEPTION_HZ = 20
TRACK_CONTROL_HZ = 20        # laco de controle do TRACK (nao espera os cones)
REPROJECT_MIN_MOVE = 0.3     # m: correcao do SLAM menor que isso nao refaz o mapa
REPROJECT_AFTER_FREEZE_S = 10.0  # s: reproject forcado depois do congelamento (cobre a
                                 # troca para localizacao e a otimizacao final do finish)
REPROJECT_FAIL_LOG_S = 10.0  # s: no maximo 1 evento/log de reproject_fail nesse intervalo
BUILD_WORKER_PERIOD_S = 0.1  # s: timer do _build_worker (cg_slam)
BUILD_MIN_AGE_S = 0.3        # s: idade minima do pedido de build (o pedido de reproject
                             # da volta e registrado logo depois, no _publish_events)
BUILD_WAIT_REPROJECT_S = 5.0 # s: espera maxima por um reproject devido antes de montar
BUILD_RETRY_S = 2.0          # s: espera depois de uma excecao no buildTrajectory
TRACK_STALE_S = 2.0          # s sem cones no TRACK antes do watchdog frear
DEBUG_MAP_PERIOD_S = 5.0     # DEBUG reproject: print periodico do mapa no terminal (0 = desliga)
CONES_VALID_CLASSES = (0, 1, 2, 3)  # 0 azul, 1 amarelo, 2 laranja grande, 3 laranja pequeno
CONES_STATS_PERIOD_S = 5.0   # s: janela da telemetria 'cones_contrato'
CONES_AGE_MAX_S = 0.5        # s: idade (chegada - carimbo) acima disso -> aviso
CONES_CLASS_TOL = 0.05       # |z - rint(z)| acima disso -> cor invalida (z nao e um codigo:
                             # no eixo optico z seria distancia, e 2,9 m viraria laranja)


def _env_bool(nome):
    """'1' -> True, '0' -> False, ausente/vazio/outro -> None (nao se sabe)."""
    return {'1': True, '0': False}.get(os.environ.get(nome, '').strip())


class CarNode(Node):
    def __init__(self):
        super().__init__("CarNode")
        p = self.declare_parameter
        p('cones_topic', '/lidar_node/cones')
        # 'posearray' = contrato com carimbo (PoseArray, classe em z, ver acima):
        # o mapa usa a TF map->base_link NO STAMP (sem erro de latencia).
        # 'array' = contrato antigo (Float32MultiArray, sem stamp).
        p('cones_msg', 'posearray')
        p('use_internal_perception', False)
        p('min_distance_traveled_m', 30.0)
        p('position_threshold_m', 6.0)
        p('heading_threshold_deg', 30.0)
        p('rearm_distance_m', 12.0)
        p('cones_timeout_s', 0.5)
        p('freeze_map_in_track', False)
        # regra de negocio (06/11): congela o mapa ao fechar a 3a volta; o
        # reproject segue corrigindo so com as deteccoes das voltas 1-3
        p('freeze_after_laps', 3)
        p('ins_odom_topic', '/imu/odometry')
        p('ins_timeout_s', 0.2)
        # memoria curta de cones (s) para a rota LOCAL (EXPLORE e fallback do
        # TRACK), no frame odom com a pose no carimbo; 0 = so o frame atual.
        # Desligar: local_memory_s:=0.0 (o Humble rejeita o inteiro 0 num
        # parametro DOUBLE e o no nao sobe). Replay: so com rodar_replay.sh --rate 1
        # (a janela e em segundos de parede, ver localMemory.py).
        p('local_memory_s', 5.0)
        # nome do mapa do FSDS (rodar_simulacao.sh --mapa); gravado a partir do PR 1C
        p('mapa', 'desconhecido')
        # planejador global: 'planner.<campo>' do PlannerParams (YAML em
        # config/planner_sim.yaml). Padrao = o do dataclass, entao sem YAML nada muda.
        for f in dataclasses.fields(PlannerParams):
            p('planner.' + f.name, f.default)
        g = lambda n: self.get_parameter(n).value

        # lidos UMA vez: o mesmo objeto (imutavel) vai ao Mission e ao build_planner
        planner_params = PlannerParams(**{
            f.name: float(g('planner.' + f.name)) for f in dataclasses.fields(PlannerParams)})
        self.get_logger().info(f"planejador: {planner_params}")
        # so DEPOIS de todas as declaracoes: o rclpy (Foxy e Humble) chama este
        # callback tambem no declare_parameter, que seria recusado
        self.add_on_set_parameters_callback(self._on_set_params)

        self.tele = Telemetry("carNode", logger=self.get_logger())
        self.mission = Mission(self.tele, lap_kwargs=dict(
            min_distance=g('min_distance_traveled_m'),
            pos_threshold=g('position_threshold_m'),
            heading_threshold_deg=g('heading_threshold_deg'),
            rearm_dist=g('rearm_distance_m')),
            freeze_map_in_track=g('freeze_map_in_track'),
            freeze_after_laps=g('freeze_after_laps'),
            # no TRACK o build da trajetoria sai do lock e da thread do controle
            # (_build_worker); o EXPLORE continua sincrono
            defer_track_builds=True,
            local_memory_s=g('local_memory_s'),
            planner_params=planner_params)
        self.cones_timeout = g('cones_timeout_s')
        self.ins_timeout = g('ins_timeout_s')

        try:
            self.client = fsds.FSDSClient()
            self.client.confirmConnection()
            self.client.enableApiControl(True)
        except Exception as e:
            raise RuntimeError(f"Unable to connect to simulator.\n{e}")

        self.tf_buffer = Buffer(cache_time=Duration(seconds=30.0))
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # Velocidade vem da INS. Grupo proprio: o callback e rapido e nao pode
        # ficar esperando o step() dos cones (senao a velocidade "envelhece").
        self.ins_speed = None
        self.ins_wall = None
        self.create_subscription(Odometry, g('ins_odom_topic'), self._cb_ins, 50,
                                 callback_group=MutuallyExclusiveCallbackGroup())

        self.controlEnabled = True
        self.create_subscription(Bool, '/enable_control', self.authorization, 10)
        self.lap_pub = self.create_publisher(Bool, '/mapping/lap_closed', 10)
        self.mode_pub = self.create_publisher(String, '/mapping/mode', 10)
        self.map_pub = self.create_publisher(Float32MultiArray, '/mapping/global_cones', 10)
        self.traj_pub = self.create_publisher(Path, '/mapping/global_path', 10)

        self.last_time = None
        self.last_cones_wall = None
        self.published_laps = 0
        self.published_traj = None

        if g('use_internal_perception'):
            from . import perception          # so importa YOLO se for usar
            self.perception = perception.Perception(self.client)
            self.create_timer(1.0 / INTERNAL_PERCEPTION_HZ, self._internal_perception)
        elif g('cones_msg') == 'posearray':
            # BEST_EFFORT casa com publicador best_effort (Percepcao) e reliable (FSDS)
            self._contrato_init()
            self.create_subscription(PoseArray, g('cones_topic'), self._cb_cones_pa,
                                     qos_profile_sensor_data)
        else:
            self.create_subscription(Float32MultiArray, g('cones_topic'), self._cb_cones, 10)

        self.create_timer(0.1, self._watchdog)
        # TRACK: rota = trajetoria global + pose (TF), nao depende da percepcao
        # (~4 Hz). Um timer proprio comanda o carro a TRACK_CONTROL_HZ.
        self.mission.track_timer = True
        self.last_ctl_time = None
        self.create_timer(1.0 / TRACK_CONTROL_HZ, self._track_control)
        self.create_timer(1.0, self._publish_map)
        self.tele.event("run_start", cones_topic=g('cones_topic'), cones_msg=g('cones_msg'),
                        internal_perception=g('use_internal_perception'),
                        min_distance=g('min_distance_traveled_m'),
                        pos_threshold=g('position_threshold_m'),
                        heading_threshold_deg=g('heading_threshold_deg'),
                        rearm_dist=g('rearm_distance_m'),
                        ins_odom_topic=g('ins_odom_topic'), ins_timeout=g('ins_timeout_s'),
                        local_memory_s=g('local_memory_s'),
                        # com que valores, que codigo e que mapa rodou (tabela de voltas):
                        # MAPPING_COMMIT/MAPPING_DIRTY vem do rodar_simulacao.sh;
                        # codigo_alterado = None quando nao se sabe (fora do script/git)
                        planner=dataclasses.asdict(planner_params),
                        commit=os.environ.get('MAPPING_COMMIT') or 'desconhecido',
                        codigo_alterado=_env_bool('MAPPING_DIRTY'),
                        mapa=g('mapa'))
        # Vamos usar este array para salvar as detecções de cones a fim de corrigir as posições quando tiver loop closure
        self.detections = []

        # consulta da trajetoria, reprojecao do mapa e build da trajetoria
        # rodam FORA da thread dos cones/controle: com milhares de nos, ler a
        # resposta e refazer o mapa leva centenas de ms e travava os cones e o
        # controle (cones_stale a cada 2-4 s no FSDS).
        # - timers _ask_trajectory e _build_worker: grupo cg_slam;
        # - _on_trajectory (+ _reproject): done_callback do future, que o
        #   executor roda como task SEM callback group (Foxy e Humble), em
        #   qualquer thread livre -- por isso o slam_lock abaixo.
        # Locks: slam_lock serializa _on_trajectory e _build_worker; ordem
        # SEMPRE slam_lock -> self.lock; a thread dos cones/controle nunca pega
        # o slam_lock. reproj_lock e folha (nao se pega outro lock com ele).
        self.lock = threading.RLock()
        self.slam_lock = threading.Lock()
        self.cg_slam = MutuallyExclusiveCallbackGroup()
        self.traj_cli = self.create_client(TrajectoryQuery, '/trajectory_query',
                                           callback_group=self.cg_slam)
        self.query_pending = False
        self.last_nodes = None
        # pedidos de reproject FORCADO (fechamento das voltas 1..N e apos o
        # congelamento): quem percebe so registra {motivo: valido_a_partir_ns};
        # quem atende e o _on_trajectory (sob o slam_lock). O pedido so sai depois de um
        # _reproject concluido: consulta que falha ou vem vazia nao o consome.
        self.reproj_lock = threading.Lock()
        self.reproj_req = {}
        self.freeze_seen = False
        self.force_laps = int(g('freeze_after_laps')) or 3
        self.reproj_fail_n = 0              # falhas do _reproject no run (total)
        self.reproj_fail_last = None        # monotonic do ultimo evento/log de falha
        self.create_timer(2.0, self._ask_trajectory, callback_group=self.cg_slam)
        # build da trajetoria no TRACK: instancia PROPRIA do GlobalPlanner (sem
        # estado), calculada sem lock; so a troca (apply_build) pega o self.lock.
        # Mesmo PlannerParams do Mission: os dois planejadores tem que concordar.
        self.build_planner = globalPlanning.GlobalPlanner(self.mission.global_planner.p)
        self.build_fail_n = 0
        self.build_fail_last = None
        self.build_retry_at = 0.0           # monotonic: nao tenta antes disso (apos excecao)
        self.create_timer(BUILD_WORKER_PERIOD_S, self._build_worker, callback_group=self.cg_slam)
        if DEBUG_MAP_PERIOD_S > 0:
            self.create_timer(DEBUG_MAP_PERIOD_S, lambda: self._debug_map("periodico"))

    # ------------------------------------------------------------------
    def _on_set_params(self, params):
        """Recusa mudar 'planner.*' com o no rodando: o PlannerParams e imutavel
        e lido por duas threads (controle/EXPLORE e build do TRACK); trocar no
        meio de um build daria trajetoria com valores misturados."""
        if any(q.name.startswith('planner.') for q in params):
            return SetParametersResult(
                successful=False,
                reason="parametros do planejador so mudam reiniciando o no")
        return SetParametersResult(successful=True)

    def authorization(self, msg):
        self.controlEnabled = msg.data
        self.tele.event("control_enabled", value=bool(msg.data))

    def _cb_ins(self, msg):
        # sbg_ros2_driver (createRosOdoMessage): twist.linear vem no frame de
        # NAVEGACAO (leste, norte, cima), NAO no corpo, apesar do child_frame_id.
        # O modulo horizontal nao depende do frame -> e a velocidade do carro.
        v = msg.twist.twist.linear
        self.ins_speed = math.hypot(v.x, v.y)
        self.ins_wall = self.get_clock().now()

    def get_speed(self):
        """Velocidade (m/s) da INS, ou None se a INS nao publicou ha mais de
        ins_timeout_s (ou ainda nao alinhou: sem NAV_POSITION nao ha odometria)."""
        if self.ins_wall is None:
            return None
        age = (self.get_clock().now() - self.ins_wall).nanoseconds * 1e-9
        return self.ins_speed if age <= self.ins_timeout else None

    def _ins_lost(self):
        """Sem velocidade nao ha controle seguro: freia (como o watchdog dos cones)."""
        age = None if self.ins_wall is None else (self.get_clock().now() - self.ins_wall).nanoseconds * 1e-9
        self.tele.periodic("ins_stale", 1.0, age_s=age, mode=self.mission.mode)
        if self.controlEnabled:
            self.client.setCarControls(fsds.CarControls(throttle=0.0, steering=0.0, brake=0.5))

    def _cb_cones(self, msg):
        flat = np.asarray(msg.data, dtype=float)
        cones = flat.reshape(-1, 3) if flat.size % 3 == 0 and flat.size else np.empty((0, 3))
        cones = cones[np.isfinite(cones).all(axis=1)]
        self.process(cones)

    def _contrato_init(self):
        """Estado da telemetria do contrato de cones (janela de CONES_STATS_PERIOD_S)."""
        self.cs_t0 = None                 # ns da chegada que abriu a janela
        self.cs_ages = []                 # idades (s) da janela
        self.cs = dict(n_msgs=0, n_vazias=0, n_nao_finito=0, n_cor_invalida=0)
        self.cs_total = dict(n_nao_finito=0, n_cor_invalida=0)

    def _contrato_stats(self, arrival_ns):
        """Fecha a janela se passou CONES_STATS_PERIOD_S."""
        if self.cs_t0 is None:
            self.cs_t0 = arrival_ns
            return
        if (arrival_ns - self.cs_t0) * 1e-9 < CONES_STATS_PERIOD_S:
            return
        self._contrato_emit(arrival_ns)

    def _contrato_emit(self, now_ns, final=False):
        """Evento 'cones_contrato' da janela [cs_t0, now_ns] + aviso de idade; zera a janela."""
        ev = dict(self.cs, janela_s=round((now_ns - self.cs_t0) * 1e-9, 2), final=final,
                  total_nao_finito=self.cs_total["n_nao_finito"],
                  total_cor_invalida=self.cs_total["n_cor_invalida"])
        if self.cs_ages:
            a = np.asarray(self.cs_ages)
            ev.update(idade_med_s=float(np.median(a)), idade_max_s=float(a.max()),
                      idade_min_s=float(a.min()), n_idade_neg=int((a < 0).sum()),
                      n_idade_gt_0_5=int((a > CONES_AGE_MAX_S).sum()))
            if ev["n_idade_neg"] or ev["n_idade_gt_0_5"]:
                self.get_logger().warning(
                    f"cones: idade do carimbo fora de [0, {CONES_AGE_MAX_S}] s em "
                    f"{ev['n_idade_neg'] + ev['n_idade_gt_0_5']}/{len(a)} msgs "
                    f"(min {ev['idade_min_s']:.3f}, mediana {ev['idade_med_s']:.3f}, "
                    f"max {ev['idade_max_s']:.3f} s): atraso no pipeline (Percepcao ou CarNode) "
                    f"ou relogios fora de sincronia")
        self.tele.event("cones_contrato", **ev)
        self.cs_t0, self.cs_ages = now_ns, []
        self.cs = dict.fromkeys(self.cs, 0)

    def _cb_cones_pa(self, msg):
        arrival = self.get_clock().now()
        self._contrato_stats(arrival.nanoseconds)
        raw = np.array([[p.position.x, p.position.y, p.position.z] for p in msg.poses],
                       dtype=float).reshape(-1, 3)
        # NaN/inf: descarta ANTES de arredondar (round(NaN) lancava excecao)
        fin = np.isfinite(raw).all(axis=1)
        raw = raw[fin]
        # classe = z arredondado (np.rint = round() do Python, empate para o par);
        # fora de 0..3 ou longe de um inteiro: descarta (o np.clip do ConeMapper
        # trocaria a cor)
        cls = np.rint(raw[:, 2]) + 0.0          # + 0.0: -0.0 -> 0.0, como o round()
        ok = np.isin(cls, CONES_VALID_CLASSES) & (np.abs(raw[:, 2] - cls) <= CONES_CLASS_TOL)
        xyc = np.c_[raw[ok, :2], cls[ok]] if ok.any() else np.empty((0, 3))
        n_nf, n_cls = int((~fin).sum()), int((~ok).sum())
        self.cs["n_msgs"] += 1
        self.cs["n_vazias"] += int(len(msg.poses) == 0)
        self.cs["n_nao_finito"] += n_nf
        self.cs["n_cor_invalida"] += n_cls
        self.cs_total["n_nao_finito"] += n_nf
        self.cs_total["n_cor_invalida"] += n_cls
        stamp = rclpy.time.Time.from_msg(msg.header.stamp)
        if stamp.nanoseconds == 0:
            # Percepcao sem carimbo: usa a chegada (com o erro de latencia de antes)
            self.tele.periodic("cones_no_stamp", 5.0)
            stamp = arrival
        else:
            self.cs_ages.append((arrival.nanoseconds - stamp.nanoseconds) * 1e-9)
        frame = msg.header.frame_id.lstrip('/')
        if frame and frame != 'base_link' and len(xyc):
            try:   # cones em outro frame (ex.: lidar_link) -> base_link no horario da captura
                tf = self.tf_buffer.lookup_transform('base_link', frame, stamp)
            except TransformException as e:
                self.tele.periodic("cones_tf_fail", 2.0, frame=frame, err=str(e))
                return
            t, q = tf.transform.translation, tf.transform.rotation
            yaw = yaw_from_quat(q.x, q.y, q.z, q.w)
            c, s = math.cos(yaw), math.sin(yaw)
            x, y = xyc[:, 0].copy(), xyc[:, 1].copy()
            xyc[:, 0], xyc[:, 1] = t.x + c * x - s * y, t.y + s * x + c * y
        # interno: [lateral (+ direita), frente, classe]
        cones = np.c_[-xyc[:, 1], xyc[:, 0], xyc[:, 2]] if len(xyc) else np.empty((0, 3))
        if len(cones):
            # (horario em segundos [float], cones (N,3) no frame do carro, volta)
            self.detections.append((stamp.nanoseconds * 1e-9, cones.copy(),
                                    self.mission.lap_count))
        self.process(cones, self.get_pose("map", stamp), self.get_pose("odom", stamp))

    def _internal_perception(self):
        [image] = self.client.simGetImages(
            [fsds.ImageRequest(camera_name='ZED_RGB', image_type=fsds.ImageType.Scene,
                               pixels_as_float=False, compress=True)], vehicle_name='FSCar')
        cones = self.perception.detectCones(image)
        self.process(np.asarray(cones, dtype=float).reshape(-1, 3) if np.size(cones) else np.empty((0, 3)))

    def process(self, cones, pose_meas=None, pose_odom_meas=None):
        now = self.get_clock().now()
        dt = 0.0 if self.last_time is None else (now - self.last_time).nanoseconds * 1e-9
        self.last_time = now
        self.last_cones_wall = now

        pose_map = self.get_pose("map")
        pose_odom = self.get_pose("odom")
        speed = self.get_speed()
        if speed is None:
            self._ins_lost()
            return
        with self.lock:
            steer, thr, brk = self.mission.step(cones, pose_map, pose_odom, speed, dt,
                                                self.tele.clock(), pose_meas=pose_meas,
                                                pose_odom_meas=pose_odom_meas)
        # no TRACK quem comanda e o _track_control; aqui so se caiu na rota local
        track_owned = self.mission.mode == 'TRACK' and self.mission.last_source == 'global'
        if self.controlEnabled and not track_owned:
            self.client.setCarControls(fsds.CarControls(throttle=thr, steering=steer, brake=brk))
        self._publish_events()

    def _track_control(self):
        """Controle a TRACK_CONTROL_HZ no TRACK: pose da TF + trajetoria global."""
        # no TRACK a rota nao depende dos cones: so pose (TF) + trajetoria
        if self.mission.mode != 'TRACK':
            self.last_ctl_time = None
            return
        now = self.get_clock().now()
        dt = 0.0 if self.last_ctl_time is None else (now - self.last_ctl_time).nanoseconds * 1e-9
        self.last_ctl_time = now
        pose_map = self.get_pose("map")
        speed = self.get_speed()
        if speed is None:
            self._ins_lost()
            return
        with self.lock:
            cmd = self.mission.control_step(pose_map, speed, dt, self.tele.clock())
        if cmd is None:
            return                      # fallback: o step() dos cones comanda
        steer, thr, brk = cmd
        if self.controlEnabled:
            self.client.setCarControls(fsds.CarControls(throttle=thr, steering=steer, brake=brk))
        self._publish_events()

    def _cones_stale(self):
        if self.last_cones_wall is None:
            return True
        age = (self.get_clock().now() - self.last_cones_wall).nanoseconds * 1e-9
        return age > self.cones_timeout

    def _watchdog(self):
        """Percepcao parou (bridge caiu / YOLO travou): freia em vez de seguir o ultimo comando."""
        if self.last_cones_wall is None:
            return
        age = (self.get_clock().now() - self.last_cones_wall).nanoseconds * 1e-9
        if age > self.cones_timeout:
            self.tele.periodic("cones_stale", 1.0, age_s=age, mode=self.mission.mode)
            # no TRACK o controle segue pela pose; so freia se a percepcao
            # sumiu de vez (bridge caiu -> a odometria/TF tambem para)
            if self.mission.mode == 'TRACK' and age < TRACK_STALE_S:
                return
            if self.controlEnabled:
                self.client.setCarControls(fsds.CarControls(throttle=0.0, steering=0.0, brake=0.5))

    def _publish_events(self):
        m = self.mission
        if m.lap_count != self.published_laps:
            for lap in range(self.published_laps + 1, m.lap_count + 1):
                if lap <= self.force_laps:
                    self._request_reproject(f"volta_{lap}")
            self.published_laps = m.lap_count
            self.lap_pub.publish(Bool(data=True))
        if not self.freeze_seen and m.frozen_at_lap is not None:
            self.freeze_seen = True
            self._request_reproject("pos_congelamento", delay_s=REPROJECT_AFTER_FREEZE_S)
        if m.trajectory is not None and m.trajectory is not self.published_traj:
            self.published_traj = m.trajectory
            path = Path()
            path.header.frame_id = 'map'
            path.header.stamp = self.get_clock().now().to_msg()
            for x, y in m.trajectory.points:
                ps = PoseStamped()
                ps.header = path.header
                ps.pose.position.x, ps.pose.position.y = float(x), float(y)
                ps.pose.orientation.w = 1.0
                path.poses.append(ps)
            self.traj_pub.publish(path)

    def _publish_map(self):
        self.mode_pub.publish(String(data=self.mission.mode))
        cones = self.mission.mapper.confirmed()
        msg = Float32MultiArray()
        msg.layout.dim = [MultiArrayDimension(label="cones", size=len(cones), stride=3 * len(cones)),
                          MultiArrayDimension(label="cone", size=3, stride=3)]
        msg.data = cones.astype(np.float32).flatten().tolist()
        self.map_pub.publish(msg)

    def get_pose(self, reference_frame, stamp=None):
        """(x, y, yaw) de base_link em reference_frame (no stamp, ou a mais
        recente), ou None. Nao bloqueia."""
        try:
            tf = self.tf_buffer.lookup_transform(reference_frame, 'base_link',
                                                 stamp if stamp is not None else rclpy.time.Time())
        except TransformException:
            return None
        q = tf.transform.rotation
        return (tf.transform.translation.x, tf.transform.translation.y,
                yaw_from_quat(q.x, q.y, q.z, q.w))

    def _debug_map(self, tag):
        """DEBUG reproject: de que volta vem cada cone CONFIRMADO.

        lap_count comeca em 0 -> first_lap 0 = nasceu na volta 1 (exploratoria);
        first_lap >= 1 = nasceu DEPOIS da 1a volta. Com o mapa congelado/correto
        esse numero deveria ficar ~0; se cresce a cada volta, o reproject esta
        reaplicando as deteccoes das voltas 2+ e criando duplicatas/fantasmas.
        """
        m = self.mission.mapper
        conf = m.hits >= m.confirm_hits
        fl = m.first_lap[conf]
        por_volta = {int(v) + 1: int((fl == v).sum()) for v in np.unique(fl)}
        dup = int((fl >= 1).sum())
        self.get_logger().info(
            f"[DEBUG mapa/{tag}] modo={self.mission.mode} volta_atual={self.mission.lap_count + 1} "
            f"total={len(m.pos)} confirmados={int(conf.sum())} "
            f"nascidos_apos_volta1={dup} por_volta_de_nascimento={por_volta} "
            f"frozen={m.frozen} ASSOC_DIST={m.assoc_dist} n_frames_detections={len(self.detections)}")
        self.tele.event("debug_map", tag=tag, mode=self.mission.mode, lap=self.mission.lap_count,
                        total=int(len(m.pos)), confirmed=int(conf.sum()), born_after_lap1=dup,
                        by_birth_lap=por_volta, frozen=bool(m.frozen))

    def destroy_node(self):
        try:
            self._debug_map("fim_do_run")
        except Exception:
            pass
        try:   # resumo final dos cones (so existe com cones_msg:=posearray)
            if getattr(self, "cs_t0", None) is not None:
                self._contrato_emit(self.get_clock().now().nanoseconds, final=True)
        except Exception:
            pass
        self.tele.event("run_end", laps=self.mission.lap_count, mode=self.mission.mode)
        self.tele.close()
        super().destroy_node()

    def _request_reproject(self, motivo, delay_s=0.0):
        """So registra o pedido (barato; chamado da thread dos cones/controle)."""
        due = self.get_clock().now().nanoseconds + int(delay_s * 1e9)
        with self.reproj_lock:
            self.reproj_req.setdefault(motivo, due)

    def _due_requests(self):
        """Copia dos pedidos que ja valem {motivo: valido_a_partir_ns}; nao remove."""
        now = self.get_clock().now().nanoseconds
        with self.reproj_lock:
            return {k: v for k, v in self.reproj_req.items() if v <= now}

    def _clear_requests(self, served):
        """Remove so os pedidos atendidos (mesmo motivo e mesmo prazo)."""
        with self.reproj_lock:
            for k, v in served.items():
                if self.reproj_req.get(k) == v:
                    del self.reproj_req[k]

    def _ask_trajectory(self):
        if self.query_pending or not self.traj_cli.service_is_ready():
            return
        self.query_pending = True
        fut = self.traj_cli.call_async(TrajectoryQuery.Request(trajectory_id=0))
        fut.add_done_callback(self._on_trajectory)

    def _on_trajectory(self, fut):
        # done_callback: roda como task do executor, fora do cg_slam (ver
        # __init__). O slam_lock serializa com o _build_worker, da leitura da
        # resposta ao fim do _reproject.
        try:
            with self.slam_lock:
                self._handle_trajectory(fut)
        finally:
            self.query_pending = False      # so libera a proxima consulta no fim

    def _handle_trajectory(self, fut):
        try:
            poses = fut.result().trajectory          # lista de PoseStamped, frame map
        except Exception as e:
            self.tele.periodic("traj_query_fail", 5.0, err=str(e))
            return
        if len(poses) < 2:
            return
        t   = np.array([p.header.stamp.sec + p.header.stamp.nanosec * 1e-9 for p in poses])
        x   = np.array([p.pose.position.x for p in poses])
        y   = np.array([p.pose.position.y for p in poses])
        yaw = np.array([yaw_from_quat(p.pose.orientation.x, p.pose.orientation.y,
                                      p.pose.orientation.z, p.pose.orientation.w) for p in poses])

        # quanto os nos ANTIGOS (presentes nas duas consultas) se moveram.
        # Casa pelo horario: o mesmo no volta sempre com o mesmo stamp.
        moved = 0.0
        if self.last_nodes is not None:
            t0, x0, y0 = self.last_nodes
            _, i_new, i_old = np.intersect1d(np.round(t, 6), np.round(t0, 6),
                                             return_indices=True)
            if len(i_new):
                moved = float(np.max(np.hypot(x[i_new] - x0[i_old], y[i_new] - y0[i_old])))
        self.last_nodes = (t, x, y)

        forced = self._due_requests()
        if moved <= REPROJECT_MIN_MOVE and not forced:   # UMA correcao, nao uma por no
            return
        if not self.detections:
            return              # o mapa refeito ficaria vazio; o pedido fica para a proxima
        mov = moved > REPROJECT_MIN_MOVE or "movimento" in forced
        motivo = "+".join((["movimento"] if mov else []) +
                          sorted(k for k in forced if k != "movimento"))
        try:
            self._reproject(t, x, y, yaw, moved, motivo)
        except Exception as e:  # o CarNode nao pode cair por isso; o pedido fica
            if moved > REPROJECT_MIN_MOVE:
                # o last_nodes ja foi atualizado: sem isso a correcao se perderia
                self._request_reproject("movimento")
            self._reproject_failed(motivo, e)
            return
        self._clear_requests(forced)

    def _reproject_failed(self, motivo, e):
        """Evento + log de falha no maximo 1 vez a cada REPROJECT_FAIL_LOG_S."""
        self.reproj_fail_n += 1
        now = time.monotonic()
        if self.reproj_fail_last is not None and now - self.reproj_fail_last < REPROJECT_FAIL_LOG_S:
            return
        self.reproj_fail_last = now
        err = f"{type(e).__name__}: {e}"
        self.tele.event("reproject_fail", motivo=motivo, err=err, n_falhas=self.reproj_fail_n)
        self.get_logger().error(f"_reproject falhou ({motivo}), {self.reproj_fail_n} falha(s) no run: {err}")

    def _pose_for(self, td, t, x, y, yaw, cnt):
        """Pose da deteccao no horario td: nos do Cartographer em [t_0, t_N];
        depois do ultimo no, a TF map->base_link no td; antes do primeiro no
        (ou sem TF), None = deteccao ignorada. cnt: contadores {tf, ignoradas}."""
        if td < t[0]:
            cnt["ignoradas"] += 1
            return None
        if td <= t[-1]:
            return self.pose_at(td, t, x, y, yaw)
        pose = self.get_pose("map", rclpy.time.Time(nanoseconds=int(round(td * 1e9))))
        if pose is None:
            cnt["ignoradas"] += 1
        else:
            cnt["tf"] += 1
        return pose

    def _build_worker(self):
        """Timer do cg_slam: atende o build adiado do TRACK (Mission.build_pending).
        Nao bloqueia: se o _on_trajectory estiver com o slam_lock, tenta no
        proximo tick."""
        if not self.slam_lock.acquire(blocking=False):
            return
        try:
            self._build_step()
        finally:
            self.slam_lock.release()

    def _build_step(self):
        m = self.mission
        if time.monotonic() < self.build_retry_at:
            return
        now = self.tele.clock()                     # mesmo relogio do Mission
        with self.lock:
            reason, t_req = m.build_pending, m.build_pending_t
        if reason is None or now - t_req < BUILD_MIN_AGE_S:
            return
        if self._due_requests():                    # reproject devido: monta uma vez so, depois dele
            if now - t_req < BUILD_WAIT_REPROJECT_S:
                return
            self.tele.periodic("traj_build_sem_reproject", 5.0, reason=reason,
                               espera_s=round(now - t_req, 2))
        with self.lock:
            if m.build_pending is None:
                return
            inp = m.prepare_build(now, m.build_pending)
        try:                                        # parte pesada: sem lock
            traj, debug, build_ms = m.compute_build(self.build_planner, inp)
        except Exception as e:                      # o CarNode nao pode cair; o pedido fica
            self.build_retry_at = time.monotonic() + BUILD_RETRY_S
            self._build_failed(inp["reason"], e)
            return
        with self.lock:
            if m.mapper is not inp["mapper_ref"] or m.lap_count != inp["lap_ref"]:
                # mapa ou volta mudaram durante o calculo: descarta; o proximo tick refaz
                self.tele.event("traj_build_descartado", reason=inp["reason"],
                                motivo="mapa" if m.mapper is not inp["mapper_ref"] else "volta",
                                build_ms=build_ms)
                return
            m.apply_build(inp, traj, debug, build_ms)
            if m.build_pending_t == inp["pending_t"]:
                m.build_pending = m.build_pending_t = None

    def _build_failed(self, reason, e):
        """Evento + log no maximo 1 vez a cada REPROJECT_FAIL_LOG_S."""
        self.build_fail_n += 1
        now = time.monotonic()
        if self.build_fail_last is not None and now - self.build_fail_last < REPROJECT_FAIL_LOG_S:
            return
        self.build_fail_last = now
        err = f"{type(e).__name__}: {e}"
        self.tele.event("traj_build_erro", reason=reason, err=err, n_falhas=self.build_fail_n)
        self.get_logger().error(f"buildTrajectory falhou ({reason}), {self.build_fail_n} falha(s) no run: {err}")

    def _reproject(self, t, x, y, yaw, moved, motivo="movimento"):
        # parte pesada FORA do self.lock (roda sob o slam_lock, numa thread do
        # executor, enquanto os cones e o controle seguem): refaz o mapa com as
        # deteccoes ate agora
        t_start = time.monotonic()
        cnt = {"tf": 0, "ignoradas": 0}
        snap = list(self.detections)
        # mapa congelado: so entram as deteccoes de ANTES do congelamento
        # (lap < frozen_at_lap). O reproject continua corrigindo a posicao
        # desses cones com as poses otimizadas, mas nada das voltas seguintes
        # entra -- e o custo do replay para de crescer.
        lim = lim0 = self.mission.frozen_at_lap
        keep = (lambda lap: True) if lim is None else (lambda lap: lap < lim)
        new_map = ConeMapper()
        for (td, cones, lap) in snap:
            if keep(lap):
                pose = self._pose_for(td, t, x, y, yaw, cnt)
                if pose is not None:
                    new_map.update(cones, pose, td, lap)
        with self.lock:
            # deteccoes que chegaram durante o replay
            lim = self.mission.frozen_at_lap        # pode ter congelado durante o replay
            keep = (lambda lap: True) if lim is None else (lambda lap: lap < lim)
            for (td, cones, lap) in self.detections[len(snap):]:
                if keep(lap):
                    pose = self._pose_for(td, t, x, y, yaw, cnt)
                    if pose is not None:
                        new_map.update(cones, pose, td, lap)
            if lim0 is None and lim is not None:
                # congelou DURANTE o replay sem filtro: refaz so com as voltas validas
                new_map = ConeMapper()
                cnt = {"tf": 0, "ignoradas": 0}         # contagem so deste mapa refeito
                for (td, cones, lap) in self.detections:
                    if lap < lim:
                        pose = self._pose_for(td, t, x, y, yaw, cnt)
                        if pose is not None:
                            new_map.update(cones, pose, td, lap)
            new_map.frozen = self.mission.mapper.frozen   # bloqueia o process() ate o proximo reproject
            # cor geometrica com a trajetoria OTIMIZADA (mesmas poses do mapa novo)
            new_map.apply_side(np.c_[x, y, yaw])
            new_map.side_from_slam = True
            self.mission.mapper = new_map
            now = self.tele.clock()                       # mesmo relogio que o Mission usa
            self.tele.event("map_reprojected", motivo=motivo, max_move_m=moved, n_nodes=len(t),
                            n_frames=len(self.detections), frozen_at_lap=lim,
                            duracao_ms=round((time.monotonic() - t_start) * 1e3, 1),
                            n_tf=cnt["tf"], n_ignoradas=cnt["ignoradas"], **new_map.counts())
            self._debug_map(f"reproject move={moved:.2f}m")
            if self.mission.mode == TRACK:
                # so o pedido: o _build_worker monta fora do lock, ja com este mapa
                self.mission.request_build(now, "loop_closure")

    @staticmethod
    def pose_at(tq, t, x, y, yaw):
        i = np.clip(np.searchsorted(t, tq), 1, len(t) - 1)   # t[i-1] <= tq <= t[i]
        a = np.clip((tq - t[i-1]) / (t[i] - t[i-1]), 0.0, 1.0)
        dyaw = wrap_angle(yaw[i] - yaw[i-1])
        return (x[i-1] + a * (x[i] - x[i-1]),
                y[i-1] + a * (y[i] - y[i-1]),
                wrap_angle(yaw[i-1] + a * dyaw))


def main():
    rclpy.init()
    node = CarNode()
    # varias threads: o cg_slam (consulta, build), o _on_trajectory (task do
    # future, + reprojecao), a INS e o grupo padrao (cones, controle a 20 Hz,
    # watchdog, publicacoes) nao se travam
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.client.setCarControls(fsds.CarControls(throttle=0.0, steering=0.0, brake=1.0))
        except Exception:
            pass
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()