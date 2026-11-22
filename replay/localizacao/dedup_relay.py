#!/usr/bin/env python3
"""dedup_relay.py -- descarta mensagens com header.stamp <= ao ultimo
republicado, entre um topico cru e o Cartographer (Fase B, A10 v1).

Motivo: na transicao --start-offset (pausado) -> /rosbag2_player/resume, o
`ros2 bag play` pode publicar duas vezes a mensagem mais proxima do ponto de
corte (confirmado no bag 20261122_100543, lendo o bag inteiro direto do
arquivo via rosbag2_py: NAO ha duplicata nenhuma gravada; a duplicata nasce em
tempo real no replay). Este relay fica entre a fonte (bag ou odom2d/
cloud_leveler) e o Cartographer remapeado, e so deixa passar mensagens com
stamp estritamente maior que o ultimo repassado.

QoS: assina BEST_EFFORT (compativel com publicador reliable OU best_effort --
foi exatamente uma incompatibilidade reliable/best_effort que quebrou o
/clock antes desta correcao) e republica RELIABLE, mesma politica dos
publicadores de origem (odom2d, cloud_leveler, e o /imu/data gravado, todos
reliability=1 no metadata.yaml) -- a mesma que o Cartographer ja espera por
padrao ao assinar.
"""
import sys

import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, PointCloud2

MSG_TYPES = {'Odometry': Odometry, 'Imu': Imu, 'PointCloud2': PointCloud2}


class DedupRelay(Node):
    def __init__(self):
        super().__init__('dedup_relay')
        self.declare_parameter('in_topic', '')
        self.declare_parameter('out_topic', '')
        self.declare_parameter('msg_type', '')
        self.declare_parameter('depth', 10)
        self.declare_parameter('log_period_s', 5.0)

        in_topic = self.get_parameter('in_topic').value
        out_topic = self.get_parameter('out_topic').value
        msg_type_name = self.get_parameter('msg_type').value
        depth = int(self.get_parameter('depth').value)
        log_period_s = float(self.get_parameter('log_period_s').value)
        if not in_topic or not out_topic or msg_type_name not in MSG_TYPES:
            raise RuntimeError(
                "parametros in_topic/out_topic obrigatorios; msg_type deve ser "
                f"um de {sorted(MSG_TYPES)}")
        self.tag = f"{in_topic}->{out_topic}"

        sub_qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                              history=HistoryPolicy.KEEP_LAST, depth=depth)
        pub_qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                              history=HistoryPolicy.KEEP_LAST, depth=depth)

        msg_type = MSG_TYPES[msg_type_name]
        self.last_stamp_ns = None
        self.n_passed = 0
        self.n_dropped = 0
        self.pub = self.create_publisher(msg_type, out_topic, pub_qos)
        self.create_subscription(msg_type, in_topic, self.cb, sub_qos)
        self.create_timer(log_period_s, self._log_progress)
        self.get_logger().info(f"[dedup_relay] {self.tag} no ar (depth={depth})")

    def cb(self, msg):
        stamp_ns = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        if self.last_stamp_ns is not None and stamp_ns <= self.last_stamp_ns:
            self.n_dropped += 1
            self.get_logger().warn(
                f"[dedup_relay] {self.tag}: descartada stamp={stamp_ns} "
                f"(ultimo repassado={self.last_stamp_ns}, total descartadas={self.n_dropped})")
            return
        self.last_stamp_ns = stamp_ns
        self.n_passed += 1
        self.pub.publish(msg)

    def _log_progress(self):
        self.get_logger().info(
            f"[dedup_relay] {self.tag}: repassadas={self.n_passed} descartadas={self.n_dropped}")

    def log_final(self):
        self.get_logger().info(
            f"[dedup_relay] {self.tag}: total: repassadas={self.n_passed} descartadas={self.n_dropped}")


def main():
    rclpy.init()
    try:
        node = DedupRelay()
    except RuntimeError as e:
        print(f"[dedup_relay] ERRO: {e}", file=sys.stderr)
        rclpy.shutdown()
        sys.exit(1)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.log_final()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
