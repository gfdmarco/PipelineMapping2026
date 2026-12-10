"""Ponte FSDS -> ROS2 (simulacao) + percepcao + ground truth.

Publica:
  fsdsLidar3D  (sensor_msgs/PointCloud2, frame lidar_link) [10 Hz]
  /lidar_node/cones (geometry_msgs/PoseArray, base_link, carimbo = CAPTURA do
                LiDAR, x=frente y=esquerda, position.z = classe) -- MESMO
                contrato combinado com a Percepcao do carro (ver carNode.py)
  fsdsCones    a mesma mensagem (nome antigo, para viz_node e bags antigos)
  fsdsLandmarks (so se publish_landmarks=True; ver aviso abaixo)
  /gt/odom     (nav_msgs/Odometry) pose REAL do carro (simGetGroundTruthKinematics)

Convencao: o FSDS JA E ENU (x frente, y esquerda, z cima; docs/
coordinate-frames.md, e o fsds_ros2_bridge oficial nao troca sinal).
Versoes antigas deste arquivo negavam y como se fosse NED -> o mundo ROS
inteiro ficava espelhado. NAO negar y aqui.

Odometria / IMU / TF odom->base_link: NAO saem mais daqui. Quem faz o papel da
INS (SBG Ellipse2-D) e o sbg_mock.py, com o mesmo contrato do driver real
(/imu/odometry, /imu/data, /imu/velocity, TF odom->base_link). Assim o
pipeline consome a mesma coisa no FSDS e no carro. (Ate 23/10 este arquivo
publicava fsdsOdometry/fsdsImu: ver main.py.bak_20261023.)

Telemetria: <MAPPING_RUN_DIR>/fsdsBridge.jsonl
Parametros: config/fsds_bridge.yaml (carregado pelo sim.launch.py; o padrao no
codigo, o dicionario defaults do fsdsNode, e o mesmo valor).
"""
import math
import os
import sys
import threading
import time

import numpy as np
import rclpy
import rclpy.duration
from rclpy.node import Node
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseArray, Pose
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Float32MultiArray

# telemetry e ground_filter: a copia unica fica no autonomous_vehicle (o pacote do
# carro); a simulacao depende dele, nunca o contrario
from autonomous_vehicle.telemetry import Telemetry
from autonomous_vehicle.ground_filter import level_cloud
from mapping_simulacao.lap_summary import LapSummarizer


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

MODEL_PATH = os.path.join(ENGINE, "modelos", "best.pt")

# FSDS ConeColor (CarApiBase): 0 Yellow, 1 Blue, 2 OrangeLarge, 3 OrangeSmall, 4 Unknown
# -> ids do pipeline (0 azul, 1 amarelo, 2 laranja grande, 3 laranja). O
# analisador confere esse mapeamento contra o mapa e avisa se estiver trocado.
REFEREE_COLOR_TO_ID = {0: 1, 1: 0, 2: 2, 3: 3, 4: -1}


def yaw_to_quat(yaw):
    return 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)


def quat_to_yaw(q):
    return math.atan2(2.0 * (q.w_val * q.z_val + q.x_val * q.y_val),
                      1.0 - 2.0 * (q.y_val ** 2 + q.z_val ** 2))


# ==========================================
# PERCEPCAO (YOLO na camera + distancia pelo LiDAR)
# ==========================================
class Perception:
    def __init__(self, client, p):
        from ultralytics import YOLO
        if not os.path.isfile(MODEL_PATH):
            raise FileNotFoundError(
                f"Modelo YOLO nao encontrado: {MODEL_PATH} (rode o instalar.sh do "
                "mapping_engine ou defina MAPPING_ENGINE_DIR)")
        self.model = YOLO(MODEL_PATH)
        self.client = client
        self.p = p
        self.fx = (p['image_width'] / 2.0) / math.tan(math.radians(p['camera_fov_deg'] / 2.0))
        self.cx = p['image_width'] / 2.0
        self.stats = {"boxes": 0, "matched": 0, "no_lidar": 0, "out_of_range": 0}

    def lidarMatch(self, pts_xy, pts_norm, u):
        """Ponto de LiDAR (sem chao) mais proximo na direcao do pixel u.

        Frame do LiDAR em ENU/FLU: y POSITIVO = ESQUERDA. Pixel a direita
        do centro (u > cx) -> raio com y NEGATIVO.
        """
        ray = np.array([1.0, -(u - self.cx) / self.fx])
        ray /= np.linalg.norm(ray)
        cosang = (pts_xy @ ray) / pts_norm
        cand = np.flatnonzero(cosang > math.cos(math.radians(self.p['match_angle_deg'])))
        if cand.size == 0:
            return None
        k = cand[np.argmin(pts_norm[cand])]
        # centro do aglomerado: media dos pontos ate cluster_m do mais proximo
        near = cand[np.linalg.norm(pts_xy[cand] - pts_xy[k], axis=1) < self.p['cluster_m']]
        return pts_xy[near].mean(axis=0)

    def detectCones(self, image, points):
        """image: BGR (H, W, 3) ja decodificada; points: nuvem do Lidar1 (N, 3)."""
        if image is None or points.size == 0:
            return np.empty((0, 3))

        # tira o chao: z do LiDAR e relativo ao sensor (altura lidar_z)
        above = points[:, 2] > (-self.p['lidar_z'] + self.p['ground_clearance'])
        pts = points[above]
        pts_xy = pts[:, :2].astype(float)
        pts_norm = np.linalg.norm(pts_xy, axis=1)
        ok = pts_norm > self.p['min_point_range_m']
        pts_xy, pts_norm = pts_xy[ok], pts_norm[ok]

        results = self.model(image, verbose=False, conf=self.p['conf_threshold'])
        raw = []
        for box in results[0].boxes:
            self.stats["boxes"] += 1
            u = float(box.xywh[0][0])
            cls = int(box.cls[0])
            hit = None if pts_xy.size == 0 else self.lidarMatch(pts_xy, pts_norm, u)
            if hit is None:
                self.stats["no_lidar"] += 1
                continue
            fwd = float(hit[0]) + self.p['lidar_x']     # frame lidar -> base_link
            lat = -float(hit[1])                         # +esquerda -> +direita
            if self.p['cone_min_range_m'] < fwd < self.p['cone_max_range_m']:
                raw.append([lat, fwd, cls])
                self.stats["matched"] += 1
            else:
                self.stats["out_of_range"] += 1
        final = []
        for c in raw:   # mesmo ponto de LiDAR casado com 2 boxes -> 1 cone
            if not any(math.hypot(c[0] - f[0], c[1] - f[1]) < self.p['dedup_m'] for f in final):
                final.append(c)
        return np.array(final) if final else np.empty((0, 3))


# ==========================================
# NO PRINCIPAL ROS 2
# ==========================================
class fsdsNode(Node):
    def __init__(self):
        super().__init__('fsdsNode')
        defaults = {
            'camera_fov_deg': 110.0,         # ZED_RGB no settings.json em uso (1280x720, FOV 110)
            'image_width': 1280.0,            # -> FX ~ 448 px (o FX = 640 antigo era de FOV 90)
            'lidar_name': 'Lidar1',
            'lidar_x': 0.45,                 # posicao do Lidar1 no settings.json
            'lidar_z': 0.55,
            'ground_clearance': 0.05,        # m acima do chao para nao ser "chao"
            'match_angle_deg': 3.0,
            'conf_threshold': 0.5,
            # casamento YOLO + LiDAR (Perception.detectCones / lidarMatch)
            'cluster_m': 0.3,                # m: pontos ate isso do mais proximo formam o cone
            'min_point_range_m': 0.3,        # m: pontos mais perto que isso do LiDAR sao ignorados
            'cone_min_range_m': 0.5,         # m: cone (frente, base_link) fora de
            'cone_max_range_m': 35.0,        #    (min, max) e descartado
            'dedup_m': 1.0,                  # m: dois cones mais perto que isso viram um
            'perception_hz': 10.0,           # timer da percepcao (camera + YOLO)
            'gt_hz': 10.0,                   # timer do ground truth e do referee
            'publish_landmarks': False,
            'reset_on_start': True,          # poe o carro na largada: frames map/odom/GT com a mesma origem
            'image_compress': True,          # False = imagem crua (sem PNG): mais rapido
            'lidar_hz': 10.0,                # LiDAR publicado no seu proprio timer
            # Sinal do y da nuvem. MEDIDO no FSDS (lidar_mirror_check, carro
            # parado na largada e em (26,88) com yaw 2.1 rad): a nuvem crua JA
            # vem em FLU (y para a esquerda): erro 0.06 m com +1 contra 0.6-2.4 m
            # com -1. Deixe +1; o evento lidar_mirror_check confere a cada run.
            'lidar_y_sign': 1.0,
            # Nivelamento da nuvem pelo plano do chao (ground_filter.py). SEM ele,
            # a arfagem do carro (acelerar/frear) levanta o chao a ~19 m para
            # dentro da faixa min_z/max_z do Cartographer: no FSDS a faixa tinha
            # ~100 pts/scan andando contra ~25 parado. Offline, com o Cartographer
            # real, isso reproduz a explosao do SLAM (erro de dezenas de metros).
            'level_ground': True,            # nivela SO para a percepcao interna (YOLO+LiDAR)
            # Nuvem PUBLICADA em fsdsLidar3D: crua (como um LiDAR real) por padrao.
            # Quem nivela para o Cartographer e o cloud_leveler do autonomous_vehicle,
            # igual no carro. True = comportamento antigo (publica ja nivelada).
            'publish_leveled': False,
            # Horario da nuvem = horario da CAPTURA no FSDS (lidar.time_stamp),
            # nao o da chegada. Offline, 80 ms de atraso no horario ja degradam o SLAM.
            'lidar_use_sim_stamp': True,
        }
        for k, v in defaults.items():
            self.declare_parameter(k, v)
        self.p = {k: self.get_parameter(k).value for k in defaults}

        self.tele = Telemetry("fsdsBridge", logger=self.get_logger())
        # cones derrubados e tempo de CADA volta (evento lap_summary), lido do referee
        self.lap_summary = LapSummarizer(fonte="fsds_referee")
        self.ref_doo = None                 # ultima leitura do referee (para o run_end)
        self.ref_laps = None
        self.client_reset = fsds.FSDSClient(); self.client_reset.confirmConnection()
        if self.p['reset_on_start']:
            # sem isso, se o carro nao estiver na largada, o frame map nasce
            # longe da origem do ground truth e todo "erro SLAM" fica inflado.
            # (o rodar_simulacao.sh sobe o sbg_mock DEPOIS: o 1o fix da INS = largada)
            self.client_reset.reset()
            time.sleep(1.0)
        self.client_perc = fsds.FSDSClient(); self.client_perc.confirmConnection()
        self.client_gt = fsds.FSDSClient(); self.client_gt.confirmConnection()
        self.client_lidar = fsds.FSDSClient(); self.client_lidar.confirmConnection()
        self.lidar_lock = threading.Lock()
        self.latest_lidar = None
        self.perception = Perception(self.client_perc, self.p)

        self.gt_publisher = self.create_publisher(Odometry, '/gt/odom', 10)
        self.gt_cones_pub = self.create_publisher(Float32MultiArray, '/gt/cones', 10)
        self.gt_cones = None
        self.lidar_publisher = self.create_publisher(PointCloud2, 'fsdsLidar3D', 10)
        self.cones_publisher = self.create_publisher(PoseArray, 'fsdsCones', 10)
        self.cones_contract_pub = self.create_publisher(PoseArray, '/lidar_node/cones', 10)
        self.landmark_publisher = None
        if self.p['publish_landmarks']:
            # AVISO: sem ID persistente por cone (associacao de dados), o
            # Cartographer junta cones diferentes com o mesmo id -> restricoes
            # erradas no grafo. Deixe False ate existir ID persistente.
            from cartographer_ros_msgs.msg import LandmarkList  # noqa: F401
            self.landmark_publisher = self.create_publisher(LandmarkList, 'fsdsLandmarks', 10)
            self.tele.event("warn", msg="publish_landmarks=True sem ID persistente")

        g2, g3, g4 = (MutuallyExclusiveCallbackGroup() for _ in range(3))
        self.create_timer(1.0 / self.p['perception_hz'], self.perception_process, callback_group=g2)
        self.create_timer(1.0 / self.p['gt_hz'], self.gt_process, callback_group=g3)
        self.create_timer(1.0 / self.p['lidar_hz'], self.lidar_process, callback_group=g4)

        self.lidar_checked = 0
        self.last_lidar_ts = None        # time_stamp do FSDS da ultima nuvem publicada
        self.last_lidar_stamp = None     # horario ROS da ultima nuvem publicada
        self.lidar_dupes = 0
        self.lstats = []                 # (idade, faixa crua, faixa nivelada, pitch) por nuvem
        self.gt_pose_now = None          # (x, y, yaw) real mais recente, para o lidar_mirror_check
        self.mirror_checks = 0
        self.last_mirror_check = 0.0
        self.gt_track_sent = False
        self.perc_frames = 0
        self.tele.event("run_start", **self.p)

    # ---------------------------------------------------------
    def gt_process(self):
        try:
            k = self.client_gt.simGetGroundTruthKinematics()
        except Exception:
            return
        yaw = quat_to_yaw(k.orientation)
        self.gt_pose_now = (k.position.x_val, k.position.y_val, yaw)
        msg = Odometry()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'odom'
        msg.child_frame_id = 'gt_base_link'
        msg.pose.pose.position.x, msg.pose.pose.position.y = k.position.x_val, k.position.y_val
        _, _, qz, qw = yaw_to_quat(yaw)
        msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = qz, qw
        self.gt_publisher.publish(msg)

        try:
            ref = self.client_gt.getRefereeState()
        except Exception:
            return
        # ground truth e so para medir: um erro aqui nunca derruba a ponte
        try:
            if not self.gt_track_sent:
                self.gt_track_sent = True
                self._send_gt_track(ref)
        except Exception as e:
            self.tele.event("warn", msg=f"gt_track falhou: {e}")
        if self.gt_cones is not None and self.perc_frames % 20 == 0:
            m = Float32MultiArray()
            m.data = self.gt_cones.astype(np.float32).flatten().tolist()
            self.gt_cones_pub.publish(m)
        try:
            # ref.laps = LISTA com o tempo de cada volta completada (nao um numero)
            lap_list = list(ref.laps) if isinstance(ref.laps, (list, tuple)) else []
            n_laps = len(lap_list) if lap_list or isinstance(ref.laps, (list, tuple)) else float(ref.laps)
            self.tele.periodic("referee", 1.0, doo=int(ref.doo_counter), laps=n_laps,
                               lap_times=lap_list)
            # a CADA leitura (gt_hz, 10 Hz), nao so no evento de 1 s acima:
            # um cone perto da linha de chegada ainda pode cair na volta vizinha
            for ev in self.lap_summary.update(ref.doo_counter, lap_list):
                self.tele.event("lap_summary", **ev)
            self.ref_doo, self.ref_laps = int(ref.doo_counter), len(lap_list)
        except Exception as e:
            self.tele.periodic("warn", 5.0, msg=f"referee falhou: {e}")

    def _send_gt_track(self, ref):
        init = ref.initial_position
        ix = init['x'] if isinstance(init, dict) else init.x
        iy = init['y'] if isinstance(init, dict) else init.y
        cones = []
        for c in ref.cones:
            cx = c['x'] if isinstance(c, dict) else c.x
            cy = c['y'] if isinstance(c, dict) else c.y
            col = c['color'] if isinstance(c, dict) else c.color
            # Unreal: cm, y para a direita -> m, ENU (igual ao bridge oficial)
            cones.append([(cx - ix) * 0.01, -(cy - iy) * 0.01,
                          REFEREE_COLOR_TO_ID.get(int(col), -1), int(col)])
        self.gt_cones = np.array([c[:3] for c in cones], dtype=float).reshape(-1, 3)
        self.tele.event("gt_track", cones=cones, n=len(cones),
                        raw_first=str(ref.cones[0]) if ref.cones else None)

    # ---------------------------------------------------------
    def lidar_process(self):
        """LiDAR no seu proprio timer/cliente: o Cartographer recebe 10 Hz
        mesmo quando a imagem demora (no 1o teste, 211 ms por imagem
        derrubavam o LiDAR para 3.8 Hz porque os dois iam juntos)."""
        try:
            t0 = time.perf_counter()
            lidar = self.client_lidar.getLidarData(lidar_name=self.p['lidar_name'])
            stamp = self.get_clock().now()
            # idade da nuvem: FSDS carimba a captura em ns (relogio de parede, ClockSpeed 1)
            age_ms = None
            try:
                age_ms = (time.time_ns() - int(lidar.time_stamp)) * 1e-6
            except Exception:
                pass
            if (self.p['lidar_use_sim_stamp'] and age_ms is not None and 0.0 <= age_ms < 300.0):
                stamp = stamp - rclpy.duration.Duration(nanoseconds=int(age_ms * 1e6))
            # mesma varredura devolvida 2x (polling ~ taxa do LiDAR) ou horario
            # andando para tras: NAO publicar -- o Cartographer aborta (CHECK) com
            # dado fora de ordem e duplicata so atrapalha o casamento de scans
            ts = getattr(lidar, 'time_stamp', None)
            if (ts is not None and ts == self.last_lidar_ts) or (
                    self.last_lidar_stamp is not None and stamp <= self.last_lidar_stamp):
                self.lidar_dupes += 1
                self.tele.periodic("lidar_dupe", 5.0, n=self.lidar_dupes)
                return
            self.last_lidar_ts, self.last_lidar_stamp = ts, stamp
            points = np.array(lidar.point_cloud, dtype=np.float32).reshape((-1, 3))
            lv = None
            if points.size:
                points[:, 1] *= self.p['lidar_y_sign']
                raw_band = self._band_count(points)
                raw_points = points
                if self.p['level_ground']:
                    points, lv = level_cloud(points, self.p['lidar_z'])
                self._lidar_mirror_check(points)
                self.publish_pc2(points if self.p['publish_leveled'] else raw_points, stamp.to_msg())
                self._lidar_check(points)
                with self.lidar_lock:
                    self.latest_lidar = (points, stamp)
            if points.size:
                self.lstats.append((age_ms if age_ms is not None else np.nan, raw_band,
                                    self._band_count(points), lv['pitch_deg'] if lv else np.nan))
                if len(self.lstats) >= 100:      # ~10 s: resumo no terminal
                    a = np.array(self.lstats, float); self.lstats = []
                    self.tele.event("lidar_stats", age_ms_med=np.nanmedian(a[:, 0]),
                                    age_ms_max=np.nanmax(a[:, 0]), dupes=self.lidar_dupes,
                                    faixa_crua_med=np.median(a[:, 1]), faixa_crua_max=a[:, 1].max(),
                                    faixa_nivelada_med=np.median(a[:, 2]), faixa_nivelada_max=a[:, 2].max(),
                                    pitch_min=np.nanmin(a[:, 3]), pitch_max=np.nanmax(a[:, 3]))
            self.tele.periodic("lidar", 1.0, n_pts=len(points), rpc_ms=(time.perf_counter() - t0) * 1e3,
                               age_ms=age_ms, band_raw=raw_band if points.size else None,
                               band=self._band_count(points) if points.size else None,
                               pitch_deg=lv['pitch_deg'] if lv else None,
                               roll_deg=lv['roll_deg'] if lv else None,
                               level_ok=lv['ok'] if lv else None)
        except Exception as e:
            self.tele.periodic("warn", 2.0, msg=f"LiDAR: {e}")

    def _decode(self, resp):
        if self.p['image_compress']:
            import cv2
            return cv2.imdecode(np.frombuffer(resp.image_data_uint8, dtype=np.uint8), cv2.IMREAD_COLOR)
        raw = np.frombuffer(resp.image_data_uint8, dtype=np.uint8)
        h, w = int(resp.height), int(resp.width)
        if h <= 0 or w <= 0 or raw.size % (h * w):
            return None
        # imagem crua do AirSim/FSDS: (H, W, 3 ou 4). Conferir as cores com o
        # diag_check ("cor detectada = cor real") ao ligar esta opcao.
        return raw.reshape(h, w, -1)[:, :, :3].copy()

    def perception_process(self):
        try:
            t0 = time.perf_counter()
            responses = self.client_perc.simGetImages([
                fsds.ImageRequest("ZED_RGB", fsds.ImageType.Scene, False, self.p['image_compress'])])
            t_img = time.perf_counter()
            if not responses:
                self.tele.periodic("warn", 2.0, msg="simGetImages vazio")
                return
            image = self._decode(responses[0])
            with self.lidar_lock:
                cloud = self.latest_lidar
            if cloud is None:
                return
            points, lstamp = cloud
            lidar_age = (self.get_clock().now() - lstamp).nanoseconds * 1e-6
            cones = self.perception.detectCones(image, points)
            t_end = time.perf_counter()
            self.perc_frames += 1
            # o cone sai da GEOMETRIA do LiDAR -> horario do LiDAR
            self.publish_cones(cones, lstamp.to_msg())
            self.tele.event("perception", n=len(cones), n_pts=len(points),
                            img_ms=(t_img - t0) * 1e3, yolo_ms=(t_end - t_img) * 1e3,
                            lidar_age_ms=lidar_age, cones=np.round(cones, 2))
            if self.perc_frames % 50 == 0:
                self.tele.event("perception_stats", **self.perception.stats)
        except Exception as e:
            self.tele.periodic("warn", 2.0, msg=f"percepcao: {e}")

    def _band_count(self, points):
        z = points[:, 2] + self.p['lidar_z']
        return int(((z > 0.05) & (z < 0.6)).sum())

    def _lidar_mirror_check(self, points):
        """Prova com dados (sem supor convencao): projeta os pontos de cone da
        nuvem com a pose REAL e compara com os cones reais, com o y como esta e
        com o y invertido. O lado certo tem erro de centimetros; o espelhado,
        de metros. Roda a cada 5 s, ate 24 vezes."""
        now = time.time()
        if (self.mirror_checks >= 24 or now - self.last_mirror_check < 5.0
                or self.gt_cones is None or self.gt_pose_now is None):
            return
        self.last_mirror_check = now
        z_base = points[:, 2] + self.p['lidar_z']
        pts = points[(z_base > 0.05) & (z_base < 0.6)]
        pts = pts[np.hypot(pts[:, 0], pts[:, 1]) < 20.0]
        if len(pts) < 10:
            return
        self.mirror_checks += 1
        x, y, yaw = self.gt_pose_now
        c, s = math.cos(yaw), math.sin(yaw)
        res = {}
        for name, sign in (("como_publicado", 1.0), ("y_invertido", -1.0)):
            fx = pts[:, 0] + self.p['lidar_x']
            fy = pts[:, 1] * sign
            wx, wy = x + fx * c - fy * s, y + fx * s + fy * c
            d = np.hypot(wx[:, None] - self.gt_cones[None, :, 0], wy[:, None] - self.gt_cones[None, :, 1])
            res[name] = float(np.median(d.min(axis=1)))
        # numa reta simetrica o espelho de um cone azul cai em cima de um amarelo:
        # so conta quando a diferenca e clara (curva ou cenario assimetrico)
        diff = res["y_invertido"] - res["como_publicado"]
        verdict = ("ok" if diff > 0.3 else
                   "ESPELHADO: troque lidar_y_sign" if diff < -0.3 else "inconclusivo (reta simetrica)")
        self.tele.event("lidar_mirror_check", n_pts=len(pts), verdict=verdict,
                        err_publicado_m=res["como_publicado"], err_y_invertido_m=res["y_invertido"],
                        lidar_y_sign=self.p['lidar_y_sign'])

    def _lidar_check(self, points):
        """Primeiras nuvens: o Cartographer vai receber pontos? (bug do min_z)"""
        if self.lidar_checked >= 3 or points.size == 0:
            return
        self.lidar_checked += 1
        z_base = points[:, 2] + self.p['lidar_z']      # z em base_link (chao = 0)
        self.tele.event("lidar_check", n=len(points),
                        z_lidar_pct=np.percentile(points[:, 2], [1, 25, 50, 75, 99]).round(3),
                        frac_cone_band=float(((z_base > 0.05) & (z_base < 0.6)).mean()),
                        frac_ground=float((z_base <= 0.05).mean()))

    def publish_cones(self, cones, stamp):
        pa = PoseArray()
        pa.header.stamp = stamp
        pa.header.frame_id = 'base_link'
        for lat, fwd, cls in cones:
            pose = Pose()
            pose.position.x, pose.position.y = float(fwd), float(-lat)
            pose.position.z = float(cls)          # classe
            pose.orientation.w = 1.0
            pa.poses.append(pose)
        self.cones_contract_pub.publish(pa)
        self.cones_publisher.publish(pa)

    def publish_pc2(self, points, stamp):
        """Nuvem crua no frame lidar_link (FLU). TF base_link->lidar_link no rodar_simulacao.sh."""
        msg = PointCloud2()
        msg.header.stamp = stamp
        msg.header.frame_id = 'lidar_link'
        msg.height, msg.width = 1, len(points)
        msg.fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                      for i, n in enumerate('xyz')]
        msg.is_bigendian = False
        msg.point_step = 12
        msg.row_step = 12 * len(points)
        msg.is_dense = True
        msg.data = points.astype(np.float32).tobytes()
        self.lidar_publisher.publish(msg)

    def destroy_node(self):
        # doo final (ultima leitura do referee, ate 0,1 s antes) e os cones da volta
        # incompleta, que nao tem lap_summary: soma dos doo_lap + doo_apos_ultima_volta = doo
        apos = (self.lap_summary.apos_ultima_volta(self.ref_doo)
                if self.ref_doo is not None else None)
        self.tele.event("run_end", perception_stats=self.perception.stats,
                        doo=self.ref_doo, laps=self.ref_laps, doo_apos_ultima_volta=apos)
        self.tele.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = fsdsNode()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
