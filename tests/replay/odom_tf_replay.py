#!/usr/bin/env python3
"""odom_tf_replay.py -- publica a TF odom->base_link a partir de /imu/odometry do bag.

No run ao vivo essa TF era publicada pelo sbg_mock.py direto da API do FSDS (ele nao
le nenhum topico ROS como entrada). O bag nao tem /tf, entao aqui ela e reconstruida:
a pose publicada em /imu/odometry E a mesma pose que o sbg_mock usava para montar a
TF (mesma position/orientation; so o timestamp exato de "chegada" da medida se perde,
~5 ms de diferenca, o device_latency_ms do sbg_mock.yaml).
"""
import rclpy
from rclpy.node import Node
from tf2_ros import TransformBroadcaster
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry


class OdomTfReplay(Node):
    def __init__(self):
        super().__init__('odom_tf_replay')
        self.declare_parameter('in_topic', '/imu/odometry')
        self.declare_parameter('parent_frame', 'odom')
        self.declare_parameter('child_frame', 'base_link')
        self.br = TransformBroadcaster(self)
        self.create_subscription(
            Odometry, self.get_parameter('in_topic').value, self.cb, 50)

    def cb(self, msg):
        t = TransformStamped()
        t.header.stamp = msg.header.stamp
        t.header.frame_id = self.get_parameter('parent_frame').value
        t.child_frame_id = self.get_parameter('child_frame').value
        t.transform.translation.x = msg.pose.pose.position.x
        t.transform.translation.y = msg.pose.pose.position.y
        t.transform.translation.z = msg.pose.pose.position.z
        t.transform.rotation = msg.pose.pose.orientation
        self.br.sendTransform(t)


def main():
    rclpy.init()
    try:
        rclpy.spin(OdomTfReplay())
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.shutdown()


if __name__ == '__main__':
    main()
