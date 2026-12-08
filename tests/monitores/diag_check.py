#!/usr/bin/env python3
"""diag_check.py -- diagnostico de 30 s do pipeline no FSDS (rode ANTES das voltas).

Com o FSDS aberto e o ./rodar_simulacao.sh --no-car rodando (carro parado ou andando
devagar no manual), em outro terminal:
    python3 diag_check.py            (escuta 30 s e imprime PASS/FAIL)

Verifica:
  1. Frequencia de cada topico (INS /imu/*, LiDAR, cones, GT)
  2. LiDAR: quantos pontos caem na faixa de altura do Cartographer
     (min_z/max_z do .lua, em base_link) -- o bug antigo zerava isso
  3. TF map->odom existe (Cartographer esta publicando = esta recebendo pontos)
  4. IMU (/imu/data do sbg_mock / SBG): aceleracao z ~ +9.8, giro e acel x/y
     no sentido certo contra o movimento REAL (GT)
  5. CONVENCAO DE EIXOS: projeta os cones detectados (base_link) com a pose
     REAL do carro e compara com os cones reais do FSDS. Se o mundo estiver
     espelhado (o bug do y negado), o erro fica grande e a cor fica trocada.
  6. Cores: azul detectado cai perto de azul real? (confere tambem o
     mapeamento de cores do referee no main.py)
  7. ESPELHO DO LIDAR: projeta os pontos de cone da NUVEM (a mesma que o
     Cartographer recebe) com a pose real e compara com os cones reais, com o
     y como publicado e com o y invertido. O item 5 NAO pega isso: a camera
     decide o lado do cone, entao a deteccao sai certa mesmo com a nuvem
     espelhada -- mas o Cartographer gira para o lado errado nas curvas.
"""
import math
import time
from collections import defaultdict

import numpy as np
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2, Imu
from geometry_msgs.msg import PoseArray, TwistStamped
from std_msgs.msg import Float32MultiArray
from tf2_ros import Buffer, TransformListener, TransformException

DURATION = 30.0
LIDAR_Z = 0.55
LIDAR_X = 0.45
MIN_Z, MAX_Z = 0.05, 0.6        # iguais ao fsds_cartographer.lua


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Diag(Node):
    def __init__(self):
        super().__init__('diag_check')
        self.count = defaultdict(int)
        self.t0 = time.time()
        self.lidar_band = []
        self.lidar_n = []
        self.acc_z = []
        self.gt = None
        self.gt_hist = []           # (t, x, y, yaw) da pose real, para achar a pose no instante da captura
        self.gt_cones = None
        self.odom_wz = 0.0
        self.gt_wz = 0.0            # yaw-rate real, pelo /gt/odom
        self.odom_child = None
        self.odom_v = None          # (t, v) anterior, para dv/dt
        self.odom_dv = 0.0
        self.acc_x, self.acc_y = [], []   # (acc da IMU, valor esperado)
        self.gyro = []              # (wz da IMU, wz da odometria) em curva
        self.latency = []
        self.errs, self.color_ok = [], []
        self.mirror = []            # (erro y como publicado, erro y invertido) por nuvem
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.has_map = False
        self.odom_tf_ok = False
        sub = self.create_subscription
        sub(Odometry, '/imu/odometry', self.cb_odom, 10)
        sub(TwistStamped, '/imu/velocity', self.cb_vel, 10)
        sub(PoseArray, 'fsdsCones', self.cb_cones_pa, 10)
        sub(Imu, '/imu/data', self.cb_imu, 10)
        sub(PointCloud2, '/mapping/points_level', self.cb_lidar, 10)
        sub(PoseArray, '/lidar_node/cones', self.cb_cones, 10)
        sub(Odometry, '/gt/odom', self.cb_gt, 10)
        sub(Float32MultiArray, '/gt/cones', self.cb_gt_cones, 10)
        self.create_timer(0.5, self.cb_tf)

    def _c(self, k):
        self.count[k] += 1

    def cb_odom(self, m):
        # SBG: twist.linear do /imu/odometry e no frame de NAVEGACAO; a
        # velocidade no corpo vem do /imu/velocity (cb_vel)
        self._c('/imu/odometry')
        self.odom_child = m.child_frame_id

    def cb_vel(self, m):
        self._c('/imu/velocity')
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        v = m.twist.linear.x                         # frente, no corpo
        if self.odom_v is not None and t - self.odom_v[0] > 0.05:
            self.odom_dv = (v - self.odom_v[1]) / (t - self.odom_v[0])
            self.odom_v = (t, v)
        elif self.odom_v is None:
            self.odom_v = (t, v)
        self.v_now = v

    def cb_imu(self, m):
        self._c('/imu/data')
        self.odom_wz = self.gt_wz                    # referencia = yaw-rate REAL (GT)
        self.acc_z.append(m.linear_acceleration.z)
        if abs(self.odom_wz) > 0.15:
            self.gyro.append((m.angular_velocity.z, self.odom_wz))
        if abs(self.odom_dv) > 1.0:                       # acelerando/freando
            self.acc_x.append((m.linear_acceleration.x, self.odom_dv))
        v = getattr(self, 'v_now', 0.0)
        if abs(v * self.odom_wz) > 1.5:                   # curva: centripeta = v * wz (FLU: esquerda +)
            self.acc_y.append((m.linear_acceleration.y, v * self.odom_wz))

    def cb_lidar(self, m):
        self._c('/mapping/points_level')
        p = np.frombuffer(m.data, dtype=np.float32).reshape(-1, 3)
        z = p[:, 2] + LIDAR_Z
        self.lidar_n.append(len(p))
        self.lidar_band.append(int(((z > MIN_Z) & (z < MAX_Z)).sum()))
        if self.gt_cones is None or self.count['/mapping/points_level'] % 5:
            return
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        pose = self.gt_at(t)
        pts = p[(z > MIN_Z) & (z < MAX_Z)]
        pts = pts[np.hypot(pts[:, 0], pts[:, 1]) < 20.0]
        if pose is None or len(pts) < 10:
            return
        x, y, yaw = pose
        c, s = math.cos(yaw), math.sin(yaw)
        res = []
        for sign in (1.0, -1.0):
            fx, fy = pts[:, 0] + LIDAR_X, pts[:, 1] * sign
            wx, wy = x + fx * c - fy * s, y + fx * s + fy * c
            d = np.hypot(wx[:, None] - self.gt_cones[None, :, 0], wy[:, None] - self.gt_cones[None, :, 1])
            res.append(float(np.median(d.min(axis=1))))
        self.mirror.append(res)

    def cb_gt(self, m):
        self._c('/gt/odom')
        p = m.pose.pose
        self.gt = (p.position.x, p.position.y, yaw_of(p.orientation))
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if self.gt_hist and t - self.gt_hist[-1][0] > 0.02:
            a = self.gt_hist[-1]
            self.gt_wz = math.atan2(math.sin(self.gt[2] - a[3]), math.cos(self.gt[2] - a[3])) / (t - a[0])
        self.gt_hist.append((t,) + self.gt)
        self.gt_hist = self.gt_hist[-200:]

    def gt_at(self, t):
        """Pose real interpolada no instante t (None se fora do historico)."""
        h = self.gt_hist
        if len(h) < 2 or t < h[0][0] or t > h[-1][0] + 0.15:
            return None
        for a, b in zip(h, h[1:]):
            if a[0] <= t <= b[0]:
                f = (t - a[0]) / max(b[0] - a[0], 1e-6)
                dyaw = math.atan2(math.sin(b[3] - a[3]), math.cos(b[3] - a[3]))
                return (a[1] + f * (b[1] - a[1]), a[2] + f * (b[2] - a[2]), a[3] + f * dyaw)
        return h[-1][1:]

    def cb_cones_pa(self, m):
        """fsdsCones tem o horario da captura: compara com a pose real DAQUELE instante."""
        if self.gt_cones is None:
            return
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        pose = self.gt_at(t)
        if pose is None:
            return
        if self.gt_hist:
            self.latency.append(self.gt_hist[-1][0] - t)
        x, y, yaw = pose
        c, s = math.cos(yaw), math.sin(yaw)
        for p in m.poses:
            fwd, left, cls = p.position.x, p.position.y, int(round(p.position.z))
            if fwd > 12:
                continue
            wx = x + fwd * c - left * s
            wy = y + fwd * s + left * c
            d = np.hypot(self.gt_cones[:, 0] - wx, self.gt_cones[:, 1] - wy)
            j = int(np.argmin(d))
            self.errs.append(float(d[j]))
            if cls in (0, 1) and int(self.gt_cones[j, 2]) in (0, 1):
                self.color_ok.append(cls == int(self.gt_cones[j, 2]))

    def cb_gt_cones(self, m):
        self._c('/gt/cones')
        a = np.asarray(m.data, float)
        if a.size and a.size % 3 == 0:
            self.gt_cones = a.reshape(-1, 3)

    def cb_cones(self, m):
        self._c('/lidar_node/cones')      # contrato com a Percepcao (com carimbo)
        if m.header.stamp.sec == 0 and m.header.stamp.nanosec == 0:
            self.cones_no_stamp = getattr(self, 'cones_no_stamp', 0) + 1

    def cb_tf(self):
        try:
            self.tf_buffer.lookup_transform('map', 'odom', rclpy.time.Time())
            self.has_map = True
        except TransformException:
            pass
        if self.odom_child is not None and not self.odom_tf_ok:
            try:
                self.tf_buffer.lookup_transform('base_link', self.odom_child, rclpy.time.Time())
                self.odom_tf_ok = True
            except TransformException:
                pass

    def report(self):
        T = time.time() - self.t0
        print("\n================ diag_check ================")
        # INS: o FSDS so tem estado novo a ~35 Hz (o SBG real sai a 25-200 Hz)
        for k, exp in (('/imu/odometry', 25), ('/imu/data', 25), ('/imu/velocity', 25),
                       ('/mapping/points_level', 8),
                       ('/lidar_node/cones', 8), ('/gt/odom', 8), ('/gt/cones', 0.2)):
            hz = self.count[k] / T
            print(f"[{'PASS' if hz >= exp * 0.6 else 'FAIL'}] {k:<20} {hz:6.1f} Hz (esperado ~{exp})")
        if self.lidar_n:
            frac = np.sum(self.lidar_band) / max(1, np.sum(self.lidar_n))
            band = np.array(self.lidar_band)
            print(f"[{'PASS' if np.median(band) > 10 else 'FAIL'}] LiDAR na faixa do Cartographer: "
                  f"mediana {np.median(band):.0f} pts/scan ({100*frac:.1f}% da nuvem) -- so cones: ~15-50")
            p95 = float(np.percentile(band, 95))
            print(f"[{'PASS' if p95 < 120 else 'FAIL'}] sem chao fantasma na faixa: p95 = {p95:.0f} pts/scan"
                  + ("" if p95 < 120 else "  -> chao entrando na faixa (arfagem): level_ground da bridge ligado?"))
        print(f"[{'PASS' if self.has_map else 'FAIL'}] TF map->odom (Cartographer publicando)")
        if self.odom_child is not None:
            ok = self.odom_tf_ok
            print(f"[{'PASS' if ok else 'FAIL'}] TF base_link -> {self.odom_child} (child_frame_id do "
                  f"/imu/odometry; o Cartographer precisa dela)")
        if self.acc_z:
            mz = float(np.mean(self.acc_z))
            print(f"[{'PASS' if 8.5 < mz < 11 else 'FAIL'}] IMU acc z media = {mz:.2f} m/s2 (esperado ~ +9.8)" + ("" if 8.5 < mz < 11 else "  -> convencao errada: o SBG com use_enu=true da +9.8"))
        if self.gyro:
            a = np.array(self.gyro)
            agree = float(np.mean(np.sign(a[:, 0]) == np.sign(a[:, 1])))
            print(f"[{'PASS' if agree > 0.9 else 'FAIL'}] giro da IMU no mesmo sentido do carro em {100*agree:.0f}% "
                  f"das amostras em curva (FAIL = convencao do giro errada no sbg_mock / use_enu)")
        else:
            print("[----] giro da IMU: faca uma curva durante o teste para conferir")
        for name, arr, fix in (("acc x (acelerar/frear)", self.acc_x, "x"),
                               ("acc y (curva)", self.acc_y, "y")):
            if arr:
                a = np.array(arr)
                ag = float(np.mean(np.sign(a[:, 0]) == np.sign(a[:, 1])))
                print(f"[{'PASS' if ag > 0.8 else 'FAIL'}] IMU {name} no sentido certo em {100*ag:.0f}% "
                      f"({len(a)} amostras)" + ("" if ag > 0.8 else f"  -> eixo {fix} da IMU com sinal errado (sbg_mock / use_enu)"))
            else:
                print(f"[----] IMU {name}: acelere/freie forte e faca curvas para conferir")
        n_ns = getattr(self, 'cones_no_stamp', 0)
        if self.count['/lidar_node/cones']:
            print(f"[{'PASS' if n_ns == 0 else 'FAIL'}] /lidar_node/cones com carimbo de captura "
                  f"({n_ns} mensagens sem carimbo)")
        if self.latency:
            print(f"[info] cones chegam {1e3*float(np.median(self.latency)):.0f} ms depois da captura do LiDAR")
        if self.errs:
            med = float(np.median(self.errs))
            print(f"[{'PASS' if med < 0.6 else 'FAIL'}] cones detectados vs reais: erro mediano {med:.2f} m "
                  f"({len(self.errs)} deteccoes ate 12 m)  -> > 1 m sugere eixo espelhado/offset errado")
        else:
            print("[----] sem cones + GT simultaneos (ande com o carro alguns metros)")
        if self.color_ok:
            acc = float(np.mean(self.color_ok))
            tag = 'PASS' if acc > 0.85 else ('FAIL' if acc > 0.15 else 'FAIL (cores INVERTIDAS: '
                                             'troque REFEREE_COLOR_TO_ID no main.py ou eixo espelhado)')
            print(f"[{tag}] cor detectada = cor real em {100*acc:.0f}%")
        if self.mirror:
            a = np.array(self.mirror)
            diff = a[:, 1] - a[:, 0]            # > 0: a nuvem publicada e a certa
            good, bad = int((diff > 0.3).sum()), int((diff < -0.3).sum())
            med = np.median(a, axis=0)
            if good + bad == 0:
                print(f"[----] espelho do LiDAR inconclusivo ({len(a)} nuvens, so reta simetrica): faca uma curva")
            else:
                ok = good > bad
                print(f"[{'PASS' if ok else 'FAIL'}] nuvem do LiDAR vs cones reais: certa em {good} de {good + bad} "
                      f"nuvens decisivas (mediana {med[0]:.2f} m publicada x {med[1]:.2f} m com y invertido)"
                      + ("" if ok else "  -> nuvem ESPELHADA: troque lidar_y_sign no main.py"))
        else:
            print("[----] espelho do LiDAR: sem nuvem + pose real + cones reais ao mesmo tempo")
        print("=============================================\n")


def main():
    rclpy.init()
    n = Diag()
    print(f"escutando {DURATION:.0f} s ... (ande devagar com o carro para testar os cones)")
    end = time.time() + DURATION
    while time.time() < end and rclpy.ok():
        rclpy.spin_once(n, timeout_sec=0.1)
    n.report()
    n.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
