#!/usr/bin/env python3
"""loop_monitor.py -- observabilidade do Cartographer (SLAM) em tempo real.

Escuta:
  /constraint_list      (MarkerArray) restricoes do pose graph
  /trajectory_node_list (MarkerArray) nos da trajetoria
  /tf                   map->odom (correcao do SLAM) e odom->base_link
  /gt/odom              pose REAL (fsdsBridge, ground truth do FSDS)
  /sbg_mock/odom_in_world estimativa da INS no frame do GT (erro odom = erro da INS;
                        a TF odom da INS e geografica e nao bate com o mundo do FSDS)

Gera em <MAPPING_RUN_DIR>/loopMonitor.jsonl:
  loop_closure   cada vez que aumenta o n de restricoes INTER (same
                 trajectory) = o Cartographer reconheceu um trecho ja visto
  map_odom_jump  salto da TF map->odom maior que JUMP_M / JUMP_DEG entre
                 duas leituras (= efeito de uma otimizacao do grafo)
  slam_status    1 Hz: n de nos, n de restricoes intra/inter, map->odom,
                 erro da pose map e da pose odom contra o GT (m e graus) e o
                 erro ALINHADO (forma do mapa, sem o giro global do frame map)

Os mesmos numeros aparecem no terminal como [EV ...].
"""
import math
import os
import sys

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.duration import Duration
from nav_msgs.msg import Odometry
from visualization_msgs.msg import MarkerArray
from tf2_ros import Buffer, TransformListener, TransformException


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
sys.path.insert(0, os.path.join(ROOT, 'src', 'pipeline', 'autonomous_vehicle'))
from autonomous_vehicle.telemetry import Telemetry  # noqa: E402

JUMP_M = 0.05
JUMP_DEG = 0.5


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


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


class LoopMonitor(Node):
    def __init__(self):
        super().__init__('loop_monitor')
        self.tele = Telemetry("loopMonitor", logger=self.get_logger())
        self.tf_buffer = Buffer(cache_time=Duration(seconds=10.0))
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_subscription(MarkerArray, '/constraint_list', self.cb_constraints, 10)
        self.create_subscription(MarkerArray, '/trajectory_node_list', self.cb_nodes, 10)
        self.create_subscription(Odometry, '/gt/odom', self.cb_gt, 10)
        self.od_world = None
        self.create_subscription(Odometry, '/sbg_mock/odom_in_world', self.cb_od_world, 10)
        self.create_timer(0.1, self.check_map_odom)
        self.create_timer(1.0, self.status)
        self.n_inter = 0
        self.n_intra = 0
        self.n_inter_other = 0
        self.n_nodes = 0
        self.last_mo = None
        self.gt = None
        self.n_loops = 0
        self.max_jump = 0.0
        self.pairs = []        # (pose map, pose GT) a cada 1 s, para o erro alinhado
        self.tele.event("run_start", jump_m=JUMP_M, jump_deg=JUMP_DEG)

    def cb_constraints(self, msg):
        intra = inter = inter_other = 0
        for m in msg.markers:
            n = len(m.points) // 2
            ns = m.ns.lower()
            if 'residual' in ns:
                continue
            if 'intra' in ns:
                intra += n
            elif 'inter' in ns and 'same' in ns:
                inter += n
            elif 'inter' in ns:
                inter_other += n
        if inter > self.n_inter:
            self.n_loops += 1
            pose = self.pose('map')
            self.tele.event("loop_closure", new=inter - self.n_inter, total_inter=inter,
                            n_intra=intra, n_nodes=self.n_nodes,
                            pose_map=list(pose) if pose else None, gt=self.gt)
        self.n_inter, self.n_intra, self.n_inter_other = inter, intra, inter_other

    def cb_nodes(self, msg):
        self.n_nodes = sum(len(m.points) for m in msg.markers if m.type in (4, 7, 8))  # LINE_STRIP/SPHERE_LIST/POINTS

    def cb_gt(self, msg):
        p = msg.pose.pose
        self.gt = [p.position.x, p.position.y, yaw_of(p.orientation)]

    def cb_od_world(self, msg):
        p = msg.pose.pose
        self.od_world = (p.position.x, p.position.y, yaw_of(p.orientation))

    def pose(self, frame, child='base_link'):
        try:
            tf = self.tf_buffer.lookup_transform(frame, child, rclpy.time.Time())
        except TransformException:
            return None
        t = tf.transform
        return (t.translation.x, t.translation.y, yaw_of(t.rotation))

    def check_map_odom(self):
        mo = self.pose('map', 'odom')
        if mo is None:
            return
        if self.last_mo is not None:
            dx = math.hypot(mo[0] - self.last_mo[0], mo[1] - self.last_mo[1])
            dyaw = math.degrees(abs(wrap(mo[2] - self.last_mo[2])))
            if dx > JUMP_M or dyaw > JUMP_DEG:
                self.max_jump = max(self.max_jump, dx)
                self.tele.event("map_odom_jump", dxy=dx, dyaw_deg=dyaw, map_odom=list(mo),
                                n_inter=self.n_inter)
        self.last_mo = mo

    def status(self):
        pm, po, mo = self.pose('map'), self.pose('odom'), self.pose('map', 'odom')
        err = {}
        po_err = self.od_world if self.od_world is not None else po
        for name, p in (("map", pm), ("odom", po_err)):
            if p is not None and self.gt is not None:
                err[f"err_{name}_m"] = math.hypot(p[0] - self.gt[0], p[1] - self.gt[1])
                err[f"err_{name}_deg"] = math.degrees(abs(wrap(p[2] - self.gt[2])))
        if pm is not None and self.gt is not None:
            self.pairs.append((pm[:2], self.gt[:2]))
        if len(self.pairs) >= 10:
            A = np.array([p[0] for p in self.pairs]); B = np.array([p[1] for p in self.pairs])
            if np.ptp(B, axis=0).max() > 5.0:          # precisa de trajeto para o alinhamento valer
                R, t = rigid_align_2d(A, B)
                e = np.hypot(*((A @ R.T + t) - B).T)
                err["err_map_alinhado_m"] = float(e[-1])
                err["ate_alinhado_mediana_m"] = float(np.median(e))
                err["giro_global_deg"] = float(np.degrees(np.arctan2(R[1, 0], R[0, 0])))
        self.tele.event("slam_status", n_nodes=self.n_nodes, n_intra=self.n_intra,
                        n_inter=self.n_inter, n_inter_other=self.n_inter_other,
                        n_loop_events=self.n_loops, map_odom=list(mo) if mo else None,
                        has_map_tf=pm is not None, gt=self.gt,
                        pm=list(pm) if pm else None, po=list(po) if po else None, **err)

    def destroy_node(self):
        self.tele.event("run_end", n_loop_events=self.n_loops, n_inter=self.n_inter,
                        max_jump_m=self.max_jump)
        self.tele.close()
        super().destroy_node()


def main():
    rclpy.init()
    node = LoopMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
