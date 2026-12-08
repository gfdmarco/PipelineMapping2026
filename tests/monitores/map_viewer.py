#!/usr/bin/env python3
"""map_viewer.py -- validacao visual do SLAM + mapa de cones + troca de modo.

Mostra, tudo no frame `map`:
  * trajetoria pelo SLAM (map->base_link)         vermelho
  * trajetoria pela odometria (odom->base_link)   cinza tracejado (deriva)
  * trajetoria REAL (/gt/odom)                     verde fino
  * cones reais do FSDS (/gt/cones)                circulos vazados
  * mapa global de cones do CarNode (/mapping/global_cones), por cor
  * trajetoria global (/mapping/global_path)       roxo (aparece no TRACK)
  * LiDAR atual (sem chao), rotacionado pela pose do SLAM
Painel de texto: modo, volta, erros map/odom vs GT, n de cones no mapa.

Leitura rapida:
  - vermelho colado no verde e cinza se afastando = SLAM corrigindo a deriva
  - cones do mapa em cima dos circulos vazados = mapa global correto
  - azul a ESQUERDA do sentido de percurso = convencao de eixos correta
"""
import math
import threading
from collections import deque

import numpy as np
import rclpy
import tf2_ros
from rclpy.node import Node
from tf2_ros import TransformException
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Float32MultiArray, String

import matplotlib.pyplot as plt
import matplotlib.animation as animation

MAX_PATH = 20000
LIDAR_SUBSAMPLE = 3
LIDAR_Z = 0.55          # altura do Lidar1 (settings.json)
UPDATE_MS = 100
COLORS = {0: '#2979ff', 1: '#ffd600', 2: '#ff6d00', 3: '#ff9e40'}


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def rigid_align_2d(A, B):
    """R (2x2), t que minimizam |R A + t - B| -- erro 'alinhado' do SLAM.

    O frame map do Cartographer pode nascer girado alguns graus em relacao ao
    GT (o primeiro trecho define a orientacao). Para o pipeline isso e
    inofensivo: cones e carro estao no MESMO frame. O que importa e a FORMA do
    mapa, que e o erro depois deste alinhamento.
    """
    A, B = np.asarray(A, float), np.asarray(B, float)
    ma, mb = A.mean(0), B.mean(0)
    U, _, Vt = np.linalg.svd((A - ma).T @ (B - mb))
    D = np.diag([1.0, np.sign(np.linalg.det(Vt.T @ U.T))])
    R = Vt.T @ D @ U.T
    return R, mb - R @ ma


class MapNode(Node):
    def __init__(self):
        super().__init__('map_viewer')
        self.lock = threading.Lock()
        self.tr_map = deque(maxlen=MAX_PATH)
        self.tr_odom = deque(maxlen=MAX_PATH)
        self.tr_gt = deque(maxlen=MAX_PATH)
        self.pairs = deque(maxlen=4000)   # (pose map, pose GT) para o erro alinhado
        self.gt = None
        self.gt_cones = np.empty((0, 3))
        self.map_cones = np.empty((0, 3))
        self.global_path = np.empty((0, 2))
        self.lidar = np.empty((0, 2))
        self.mode = '?'
        self.laps = 0
        self.pm = None
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.create_subscription(Odometry, '/gt/odom', self.cb_gt, 10)
        # INS no frame do GT (o frame odom da INS e geografico: rumo e origem
        # do 1o fix, nao o mundo do FSDS)
        self.od_world = None
        self.create_subscription(Odometry, '/sbg_mock/odom_in_world', self.cb_od_world, 10)
        self.create_subscription(Float32MultiArray, '/gt/cones', self.cb_gt_cones, 10)
        self.create_subscription(Float32MultiArray, '/mapping/global_cones', self.cb_map, 10)
        self.create_subscription(Path, '/mapping/global_path', self.cb_path, 10)
        self.create_subscription(String, '/mapping/mode', self.cb_mode, 10)
        self.create_subscription(PointCloud2, '/fsdsLidar3D', self.cb_lidar, 10)
        from std_msgs.msg import Bool
        self.create_subscription(Bool, '/mapping/lap_closed', self.cb_lap, 10)
        self.create_timer(0.05, self.poll_tf)

    def pose(self, frame):
        try:
            t = self.tf_buffer.lookup_transform(frame, 'base_link', rclpy.time.Time()).transform
        except TransformException:
            return None
        return (t.translation.x, t.translation.y, yaw_of(t.rotation))

    def cb_od_world(self, msg):
        p = msg.pose.pose
        self.od_world = (p.position.x, p.position.y, yaw_of(p.orientation))

    def poll_tf(self):
        pm = self.pose('map')
        po = self.od_world if self.od_world is not None else self.pose('odom')
        with self.lock:
            for tr, p in ((self.tr_map, pm), (self.tr_odom, po)):
                if p and (not tr or math.hypot(p[0] - tr[-1][0], p[1] - tr[-1][1]) > 0.05):
                    tr.append(p[:2])
            self.pm, self.po = pm, po
            if pm and self.gt and (not self.pairs or math.hypot(pm[0] - self.pairs[-1][0][0],
                                                               pm[1] - self.pairs[-1][0][1]) > 0.5):
                self.pairs.append((pm[:2], self.gt[:2]))

    def cb_gt(self, msg):
        p = msg.pose.pose
        g = (p.position.x, p.position.y, yaw_of(p.orientation))
        with self.lock:
            self.gt = g
            if not self.tr_gt or math.hypot(g[0] - self.tr_gt[-1][0], g[1] - self.tr_gt[-1][1]) > 0.05:
                self.tr_gt.append(g[:2])

    def cb_gt_cones(self, msg):
        a = np.asarray(msg.data, dtype=float)
        with self.lock:
            self.gt_cones = a.reshape(-1, 3) if a.size % 3 == 0 else self.gt_cones

    def cb_map(self, msg):
        a = np.asarray(msg.data, dtype=float)
        with self.lock:
            self.map_cones = a.reshape(-1, 3) if a.size % 3 == 0 else self.map_cones

    def cb_path(self, msg):
        with self.lock:
            self.global_path = np.array([[p.pose.position.x, p.pose.position.y] for p in msg.poses])

    def cb_mode(self, msg):
        self.mode = msg.data

    def cb_lap(self, msg):
        self.laps += 1

    def cb_lidar(self, msg):
        pts = np.frombuffer(msg.data, dtype=np.float32).reshape(-1, 3)
        z = pts[:, 2] + LIDAR_Z
        pts = pts[(z > 0.05) & (z < 0.6)][::LIDAR_SUBSAMPLE]
        pm = self.pm
        if pm is None:
            return
        c, s = math.cos(pm[2]), math.sin(pm[2])
        x = pts[:, 0] + 0.45
        y = pts[:, 1]
        w = np.column_stack([pm[0] + c * x - s * y, pm[1] + s * x + c * y])
        with self.lock:
            self.lidar = w


def main():
    rclpy.init()
    node = MapNode()
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()

    fig, ax = plt.subplots(figsize=(11, 10))
    ax.set_facecolor('#111827')
    l_gt, = ax.plot([], [], '-', color='#22c55e', lw=1.0, label='real (GT)')
    l_od, = ax.plot([], [], '--', color='#9ca3af', lw=1.0, label='odom (deriva)')
    l_map, = ax.plot([], [], '-', color='#ef4444', lw=2.0, label='SLAM (map)')
    l_gp, = ax.plot([], [], '-', color='#a855f7', lw=2.0, label='trajetoria global')
    s_gtc = ax.scatter([], [], s=70, facecolors='none', edgecolors='#e5e7eb', lw=0.8, label='cones reais')
    s_map = ax.scatter([], [], s=28, marker='^', label='mapa CarNode')
    s_lid = ax.scatter([], [], s=1, c='#38bdf8', alpha=0.5)
    car, = ax.plot([], [], 'o', color='white', ms=7)
    txt = ax.text(0.01, 0.99, '', transform=ax.transAxes, va='top', color='white',
                  family='monospace', fontsize=9)
    ax.legend(loc='lower right', facecolor='#1f2937', labelcolor='white', fontsize=8)
    ax.set_aspect('equal')
    ax.grid(True, color='#374151', lw=0.4)
    ax.set_title('FSDS - SLAM / mapa de cones / modo', color='black')

    def update(_):
        with node.lock:
            tm, to, tg = np.array(node.tr_map), np.array(node.tr_odom), np.array(node.tr_gt)
            gtc, mc, gp, lid = node.gt_cones.copy(), node.map_cones.copy(), node.global_path.copy(), node.lidar.copy()
            pm, gt, po = node.pm, node.gt, getattr(node, 'po', None)
            pairs = list(node.pairs)
        for line, arr in ((l_map, tm), (l_od, to), (l_gt, tg), (l_gp, gp)):
            line.set_data(arr[:, 0], arr[:, 1]) if len(arr) else line.set_data([], [])
        s_gtc.set_offsets(gtc[:, :2] if len(gtc) else np.empty((0, 2)))
        if len(mc):
            s_map.set_offsets(mc[:, :2])
            s_map.set_color([COLORS.get(int(c), 'w') for c in mc[:, 2]])
        s_lid.set_offsets(lid if len(lid) else np.empty((0, 2)))
        if pm:
            car.set_data([pm[0]], [pm[1]])
        lines = [f"modo: {node.mode}   voltas: {node.laps}",
                 f"cones no mapa: {len(mc)}   reais: {len(gtc)}"]
        if gt and pm:
            lines.append(f"erro SLAM: {math.hypot(pm[0]-gt[0], pm[1]-gt[1]):5.2f} m")
        if len(pairs) >= 10:
            A = np.array([p[0] for p in pairs]); B = np.array([p[1] for p in pairs])
            if np.ptp(B, axis=0).max() > 5.0:
                R, t = rigid_align_2d(A, B)
                e = np.hypot(*((A @ R.T + t) - B).T)
                lines.append(f"erro SLAM alinhado: {e[-1]:5.2f} m (mediana {np.median(e):4.2f}, "
                             f"giro do frame map {np.degrees(np.arctan2(R[1, 0], R[0, 0])):+.1f} graus)")
        if gt and po:
            lines.append(f"erro odom: {math.hypot(po[0]-gt[0], po[1]-gt[1]):5.2f} m")
        if pm is None:
            lines.append("SEM TF map->base_link (Cartographer nao publicou)")
        txt.set_text("\n".join(lines))
        pts = [a for a in (tm, tg, gtc[:, :2] if len(gtc) else np.empty((0, 2))) if len(a)]
        if pts:
            allp = np.vstack(pts)
            ax.set_xlim(allp[:, 0].min() - 5, allp[:, 0].max() + 5)
            ax.set_ylim(allp[:, 1].min() - 5, allp[:, 1].max() + 5)

    _ani = animation.FuncAnimation(fig, update, interval=UPDATE_MS, cache_frame_data=False)
    plt.tight_layout()
    try:
        plt.show()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
