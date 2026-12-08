#!/usr/bin/env python3
"""static_tf_replay.py -- republica as TFs estaticas do bag INTEIRO (Fase B,
A10 v1).

O `ros2 bag play --start-offset T3` pula tudo antes de T3 -- inclusive
/tf_static, que o bag so tem gravado UMA vez, no comeco (transient_local,
latched). Sem isso o Cartographer nunca recebe base_link->lidar_link/imu_link e
descarta a trajetoria inteira ("imu_link passed to lookupTransform does not
exist"). Este no le /tf_static do arquivo do bag direto (rosbag2_py, sem
depender do `ros2 bag play` nem do seu --start-offset) e republica com um
StaticTransformBroadcaster (transient_local) -- o processo fica vivo (rclpy.spin)
durante toda a Fase B para o publisher continuar servindo late subscribers.
"""
import sys

import rclpy
import rosbag2_py
from rclpy.node import Node
from rclpy.serialization import deserialize_message
from tf2_msgs.msg import TFMessage
from tf2_ros import StaticTransformBroadcaster


def read_tf_static(bag_dir):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=bag_dir, storage_id='sqlite3'),
                rosbag2_py.ConverterOptions('', ''))
    reader.set_filter(rosbag2_py.StorageFilter(topics=['/tf_static']))

    transforms = []
    while reader.has_next():
        _topic, data, _t = reader.read_next()
        msg = deserialize_message(data, TFMessage)
        transforms.extend(msg.transforms)
    return transforms


class StaticTfReplay(Node):
    def __init__(self):
        super().__init__('static_tf_replay')
        self.declare_parameter('bag_dir', '')
        bag_dir = self.get_parameter('bag_dir').value
        if not bag_dir:
            raise RuntimeError("parametro bag_dir obrigatorio")

        transforms = read_tf_static(bag_dir)
        if not transforms:
            raise RuntimeError(f"nenhuma mensagem /tf_static em {bag_dir}")

        self.broadcaster = StaticTransformBroadcaster(self)
        self.broadcaster.sendTransform(transforms)
        names = ", ".join(f"{t.header.frame_id}->{t.child_frame_id}" for t in transforms)
        self.get_logger().info(
            f"[static_tf_replay] republicando {len(transforms)} TFs estaticas do bag inteiro: {names}")


def main():
    rclpy.init()
    try:
        node = StaticTfReplay()
    except RuntimeError as e:
        print(f"[static_tf_replay] ERRO: {e}", file=sys.stderr)
        rclpy.shutdown()
        sys.exit(1)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
