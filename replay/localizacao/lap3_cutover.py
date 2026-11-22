#!/usr/bin/env python3
"""lap3_cutover.py -- Fase A do A10 v1: para o mapeamento no fim da volta 3.

Roda junto do pipeline de mapeamento normal (odom_tf_replay, odom2d,
cloud_leveler, cartographer_node com o lua ORIGINAL, loop_monitor), tocando o
bag inteiro. Detecta o fim da volta 3 pela pose de ground truth (/gt/odom, mesmo
criterio geometrico do compare_runs.py: afastou mais de FAR_M da largada, voltou
a menos de NEAR_M). No 3o cruzamento, nesta ordem:

  1. pausa o ros2 bag play (/rosbag2_player/pause) e guarda o /clock desse
     instante (congelado, nao muda mais).
  2. /finish_trajectory (trajectory_id 0).
  3. pose do fim da volta 3 = ULTIMO no de /trajectory_query{trajectory_id: 0}
     (mesmo grafo otimizado que vai pro .pbstream) -- grava em
     pose_fim_volta3.yaml como pose_trajectory_query; grava tambem o lookup TF
     map->base_link como pose_tf_lookup, so para comparacao/registro.
  4. /write_state -> mapa_fase_a.pbstream.
  5. T3 (p/ a Fase B) = clock_at_pause - starting_time do bag (metadata.yaml,
     passado como parametro) -> t3_offset.txt. Usa /clock (tempo de gravacao do
     bag, o que --start-offset conta), nao o header.stamp do /gt/odom.
  6. escreve o sentinela FASE_A_DONE (ou FASE_A_ERROR com a mensagem, se algo
     der timeout) para o fase_a.sh saber que pode encerrar tudo.

Cada espera de servico/condicao tem timeout de SERVICE_TIMEOUT_S; se expirar,
grava FASE_A_ERROR com uma mensagem dizendo qual passo falhou e sai.
"""
import math
import os
import sys

import rclpy
from rclpy.node import Node
from rclpy.time import Time as RclpyTime
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from tf2_ros import Buffer, TransformListener, TransformException

from cartographer_ros_msgs.msg import StatusCode
from cartographer_ros_msgs.srv import FinishTrajectory, TrajectoryQuery, WriteState
from rosbag2_interfaces.srv import Pause

from rcl_timeout_util import TimeoutError_, call_service, wait_condition

FAR_M = 50.0
NEAR_M = 5.0
SERVICE_TIMEOUT_S = 20.0


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class Lap3Cutover(Node):
    def __init__(self):
        super().__init__('lap3_cutover')
        self.declare_parameter('out_dir', '')
        self.declare_parameter('bag_starting_time_ns', 0)
        self.out_dir = self.get_parameter('out_dir').value
        self.bag_starting_time_ns = int(self.get_parameter('bag_starting_time_ns').value)
        if not self.out_dir or not self.bag_starting_time_ns:
            raise RuntimeError("parametros out_dir/bag_starting_time_ns obrigatorios")

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.x0 = self.y0 = None
        self.away = False
        self.n_crossings = 0
        self.crossed = False
        self.last_clock_s = None

        self.create_subscription(Odometry, '/gt/odom', self.cb_gt, 10)
        self.create_subscription(Clock, '/clock', self.cb_clock, 10)

        self.pause_cli = self.create_client(Pause, '/rosbag2_player/pause')
        self.finish_cli = self.create_client(FinishTrajectory, '/finish_trajectory')
        self.query_cli = self.create_client(TrajectoryQuery, '/trajectory_query')
        self.write_cli = self.create_client(WriteState, '/write_state')

    def cb_clock(self, msg):
        self.last_clock_s = msg.clock.sec + msg.clock.nanosec * 1e-9

    def cb_gt(self, msg):
        if self.crossed:
            return
        p = msg.pose.pose.position
        if self.x0 is None:
            self.x0, self.y0 = p.x, p.y
            return
        d = math.hypot(p.x - self.x0, p.y - self.y0)
        if not self.away and d > FAR_M:
            self.away = True
        elif self.away and d < NEAR_M:
            self.away = False
            self.n_crossings += 1
            if self.n_crossings == 3:
                self.crossed = True

    # ------------------------------------------------------------------ util
    def _call(self, client, name, request):
        try:
            return call_service(self, client, name, request, SERVICE_TIMEOUT_S)
        except TimeoutError_ as e:
            self._fail(str(e))

    def _fail(self, message):
        self.get_logger().error(f"[lap3_cutover] {message}")
        path = os.path.join(self.out_dir, 'FASE_A_ERROR')
        with open(path, 'w') as fh:
            fh.write(message + '\n')
        sys.exit(1)

    # ------------------------------------------------------------------ cutover
    def do_cutover(self):
        self.get_logger().info('[lap3_cutover] 3o cruzamento da largada: iniciando cutover')

        # 1) pausa o bag e guarda o /clock (congelado a partir daqui)
        self._call(self.pause_cli, '/rosbag2_player/pause', Pause.Request())
        try:
            wait_condition(self, lambda: self.last_clock_s is not None,
                            "mensagem em /clock", SERVICE_TIMEOUT_S)
        except TimeoutError_ as e:
            self._fail(str(e))
        clock_at_pause = self.last_clock_s

        # 2) finish_trajectory
        self._call(self.finish_cli, '/finish_trajectory',
                    FinishTrajectory.Request(trajectory_id=0))

        # 3) pose do fim da volta 3: ultimo no de /trajectory_query (mesmo grafo
        #    que vai pro .pbstream) + lookup TF map->base_link so p/ registro
        resp = self._call(self.query_cli, '/trajectory_query',
                           TrajectoryQuery.Request(trajectory_id=0))
        if not resp.trajectory:
            self._fail("/trajectory_query devolveu 0 nos para trajectory_id=0")
        last_node = resp.trajectory[-1]
        pq = last_node.pose
        last_stamp_s = last_node.header.stamp.sec + last_node.header.stamp.nanosec * 1e-9

        tf_pose = None
        try:
            tf = self.tf_buffer.lookup_transform('map', 'base_link', RclpyTime())
            t = tf.transform
            tf_pose = (t.translation.x, t.translation.y, t.translation.z,
                       t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w)
        except TransformException as e:
            self.get_logger().warn(f"[lap3_cutover] lookup TF map->base_link falhou (so registro): {e}")

        self._write_pose_yaml(pq, tf_pose, last_stamp_s, clock_at_pause)

        # 4) write_state
        pbstream = os.path.join(self.out_dir, 'mapa_fase_a.pbstream')
        wresp = self._call(self.write_cli, '/write_state',
                            WriteState.Request(filename=pbstream, include_unfinished_submaps=True))
        if wresp.status.code != StatusCode.OK:
            self._fail(f"/write_state falhou: {wresp.status.message}")

        # 5) T3 = clock no instante da pausa - starting_time do bag
        t3 = clock_at_pause - self.bag_starting_time_ns / 1e9
        with open(os.path.join(self.out_dir, 't3_offset.txt'), 'w') as fh:
            fh.write(f"{t3:.6f}\n")
        self.get_logger().info(f"[lap3_cutover] T3 = {t3:.3f} s (clock_at_pause={clock_at_pause:.3f})")

        # 6) sentinela
        open(os.path.join(self.out_dir, 'FASE_A_DONE'), 'w').close()
        self.get_logger().info('[lap3_cutover] FASE_A_DONE escrito; cutover completo')

    def _write_pose_yaml(self, pq, tf_pose, last_stamp_s, clock_at_pause):
        path = os.path.join(self.out_dir, 'pose_fim_volta3.yaml')
        lines = [
            "# Pose (frame map) no fim da volta 3 -- Fase A do A10 v1.",
            "# pose_trajectory_query: ultimo no de /trajectory_query{trajectory_id:0},",
            "#   do MESMO grafo que foi salvo em mapa_fase_a.pbstream -- e esta que a",
            "#   Fase B usa.",
            "# pose_tf_lookup: lookup map->base_link no mesmo instante, so para",
            "#   comparacao/registro (NAO e usada pela Fase B).",
            "# last_node_stamp_s: header.stamp do ultimo no (/trajectory_query), em",
            "#   segundos (epoch, tempo de gravacao do bag).",
            "# clock_at_pause_s: /clock no instante em que o /rosbag2_player/pause",
            "#   foi confirmado (mesmo relogio, tempo de gravacao do bag).",
            "# clock_minus_node_stamp_s: clock_at_pause_s - last_node_stamp_s -- quanto",
            "#   o Cartographer ainda nao tinha processado do bag quando pausou (deve",
            "#   ser pequeno; se nao for, a pausa demorou ou chegou tarde).",
            "pose_trajectory_query:",
            f"  position: {{x: {pq.position.x!r}, y: {pq.position.y!r}, z: {pq.position.z!r}}}",
            f"  orientation: {{x: {pq.orientation.x!r}, y: {pq.orientation.y!r}, "
            f"z: {pq.orientation.z!r}, w: {pq.orientation.w!r}}}",
            f"last_node_stamp_s: {last_stamp_s!r}",
            f"clock_at_pause_s: {clock_at_pause!r}",
            f"clock_minus_node_stamp_s: {(clock_at_pause - last_stamp_s)!r}",
        ]
        if tf_pose is not None:
            x, y, z, qx, qy, qz, qw = tf_pose
            lines += [
                "pose_tf_lookup:",
                f"  position: {{x: {x!r}, y: {y!r}, z: {z!r}}}",
                f"  orientation: {{x: {qx!r}, y: {qy!r}, z: {qz!r}, w: {qw!r}}}",
            ]
            dxy = math.hypot(pq.position.x - x, pq.position.y - y)
            lines.append(f"# diferenca trajectory_query vs tf_lookup: {dxy:.4f} m")
        with open(path, 'w') as fh:
            fh.write("\n".join(lines) + "\n")


def main():
    rclpy.init()
    node = Lap3Cutover()
    try:
        while rclpy.ok() and not node.crossed:
            rclpy.spin_once(node, timeout_sec=0.1)
        if node.crossed:
            node.do_cutover()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
