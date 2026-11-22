#!/usr/bin/env python3
"""fase_b_start.py -- A10 v1, Fase B: orquestra o start_trajectory com pose
inicial exata, depois de o cartographer_node (lua de localizacao) ter
carregado o mapa_fase_a.pbstream e o bag estar pausado em T3.

Ordem (cada espera com timeout, mensagem clara se falhar):
  1. espera self.get_clock().now() (clock sim, precisa de use_sim_time:=true)
     reportar tempo >= starting_time_ns + T3 (confirma que --start-offset +
     --start-paused pousaram no lugar certo). NAO assina /clock diretamente: o
     ros2 bag play publica /clock best-effort, e uma assinatura RELIABLE (o
     default) nunca recebe nada -- get_clock() ja usa a QoS certa por dentro.
  2. confirma por TF que base_link->lidar_link e base_link->imu_link existem
     (publicadas por static_tf_replay.py, que le /tf_static do bag INTEIRO --
     com --start-offset o `ros2 bag play` pula essas TFs, gravadas so uma vez
     no comeco do bag). Sem isso o Cartographer descarta a trajetoria inteira.
  3. confirma que os tres dedup_relay.py estao prontos: cada um assinando o
     seu topico de origem (/mapping/odom_2d, /imu/data, /mapping/points_level)
     E publicando o seu /localizacao/* (ver dedup_relay.py). NAO confirma o
     cartographer_node assinando ainda -- com
     -start_trajectory_with_default_topics=false ele so cria essas assinaturas
     DENTRO do /start_trajectory (AddTrajectory), ou seja, so depois do passo 7;
     exigir isso antes travava sempre (visto ao rodar: timeout em
     "/localizacao/odom_2d ter publicador e assinante").
  4. /trajectory_query{trajectory_id: 0} -> pose do PRIMEIRO no (pose-ancora A;
     trajectory_id 0 esta congelada por -load_frozen_state=true, entao A e fixa).
  5. le pose_trajectory_query de pose_fim_volta3.yaml (pose desejada, frame map,
     fim da volta 3 -- escrita pela Fase A) -> "desejado".
  6. relative_pose = inverse(A) * desejado (ver node.cpp/pose_graph_2d.cc: o
     initial_pose do /start_trajectory e relativo ao PRIMEIRO no da trajetoria
     relative_to_trajectory_id, nao ao frame map direto).
  7. /start_trajectory com esse relative_pose, relative_to_trajectory_id=0.
  8. SO DEPOIS do start_trajectory: confirma que o cartographer_node assinou
     os tres /localizacao/* (agora sim ele tem assinante -- a trajetoria 1 foi
     criada no passo 7).
  9. so agora, com tudo confirmado, /rosbag2_player/resume.
"""
import os
import re
import sys

import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import Pose
from rclpy.node import Node
from rclpy.time import Time as RclpyTime
from tf2_ros import Buffer, TransformListener

from cartographer_ros_msgs.msg import StatusCode
from cartographer_ros_msgs.srv import StartTrajectory, TrajectoryQuery
from rosbag2_interfaces.srv import Resume

from rcl_timeout_util import TimeoutError_, call_service, wait_condition

SERVICE_TIMEOUT_S = 20.0
CLOCK_TOLERANCE_S = 0.5   # mensagens do bag sao discretas; nao da pra bater T3 exato

# (topico de origem, topico que o dedup_relay.py publica e o cartographer_node
# assina) -- mesmos tres pares que o fase_b.sh sobe.
DEDUP_TOPICS = (
    ('/mapping/odom_2d', '/localizacao/odom_2d'),
    ('/imu/data', '/localizacao/imu'),
    ('/mapping/points_level', '/localizacao/points_level'),
)


def quat_mul(q1, q2):
    x1, y1, z1, w1 = q1
    x2, y2, z2, w2 = q2
    return np.array([
        w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
        w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
        w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
        w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
    ])


def quat_conj(q):
    x, y, z, w = q
    return np.array([-x, -y, -z, w])


def quat_rotate(q, v):
    x, y, z, w = q
    qv = np.array([x, y, z])
    t = 2.0 * np.cross(qv, v)
    return v + w * t + np.cross(qv, t)


def pose_inverse(pos, quat):
    qi = quat_conj(quat) / np.dot(quat, quat)
    return -quat_rotate(qi, pos), qi


def pose_compose(pos1, quat1, pos2, quat2):
    """retorna pose1 * pose2 (aplica pose2, depois pose1)."""
    return quat_rotate(quat1, pos2) + pos1, quat_mul(quat1, quat2)


def pose_msg_to_arrays(p):
    pos = np.array([p.position.x, p.position.y, p.position.z])
    quat = np.array([p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w])
    return pos, quat


def yaml_pose_to_arrays(d):
    pos = np.array([d['position']['x'], d['position']['y'], d['position']['z']])
    o = d['orientation']
    quat = np.array([o['x'], o['y'], o['z'], o['w']])
    return pos, quat


def lua_use_imu_data(lua_path):
    """TRAJECTORY_BUILDER_2D.use_imu_data do lua (ultima atribuicao, como o lua
    faz) -- default True (igual ao default do proprio cartographer,
    trajectory_builder_2d.lua) se o arquivo nao sobrescrever."""
    with open(lua_path) as fh:
        text = fh.read()
    matches = re.findall(
        r'TRAJECTORY_BUILDER_2D\.use_imu_data\s*=\s*(true|false)', text)
    if not matches:
        return True
    return matches[-1] == 'true'


class FaseBStart(Node):
    def __init__(self):
        super().__init__('fase_b_start')
        self.declare_parameter('pose_yaml', '')
        self.declare_parameter('bag_starting_time_ns', 0)
        self.declare_parameter('t3', 0.0)
        self.declare_parameter('configuration_directory', '')
        self.declare_parameter('configuration_basename',
                                'fsds_cartographer_localization.lua')

        self.pose_yaml = self.get_parameter('pose_yaml').value
        self.bag_starting_time_ns = int(self.get_parameter('bag_starting_time_ns').value)
        self.t3 = float(self.get_parameter('t3').value)
        self.config_dir = self.get_parameter('configuration_directory').value
        self.config_basename = self.get_parameter('configuration_basename').value
        if not self.pose_yaml or not self.bag_starting_time_ns or not self.config_dir:
            raise RuntimeError(
                "parametros pose_yaml/bag_starting_time_ns/configuration_directory obrigatorios")

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.query_cli = self.create_client(TrajectoryQuery, '/trajectory_query')
        self.start_cli = self.create_client(StartTrajectory, '/start_trajectory')
        self.resume_cli = self.create_client(Resume, '/rosbag2_player/resume')

    def _sim_now_s(self):
        return self.get_clock().now().nanoseconds / 1e9

    def _call(self, client, name, request):
        return call_service(self, client, name, request, SERVICE_TIMEOUT_S)

    def run(self):
        target_s = self.bag_starting_time_ns / 1e9 + self.t3
        self.get_logger().info(
            f"[fase_b_start] esperando o clock sim chegar em ~{target_s:.3f} s "
            f"(starting_time + T3={self.t3:.3f})")
        wait_condition(
            self,
            lambda: self._sim_now_s() >= target_s - CLOCK_TOLERANCE_S,
            f"clock sim chegar em {target_s:.3f} s (visto por ultimo: {self._sim_now_s():.3f})",
            SERVICE_TIMEOUT_S,
        )
        self.get_logger().info(f"[fase_b_start] clock sim = {self._sim_now_s():.3f} s -- ok")

        for parent, child in (('base_link', 'lidar_link'), ('base_link', 'imu_link')):
            wait_condition(
                self,
                lambda p=parent, c=child: self.tf_buffer.can_transform(p, c, RclpyTime()),
                f"TF {parent}->{child} existir (static_tf_replay.py subiu e publicou?)",
                SERVICE_TIMEOUT_S,
            )
            self.get_logger().info(f"[fase_b_start] TF {parent}->{child} confirmada")

        for in_topic, out_topic in DEDUP_TOPICS:
            wait_condition(
                self,
                lambda i=in_topic, o=out_topic: (self.count_subscribers(i) >= 1
                                                   and self.count_publishers(o) >= 1),
                f"dedup_relay.py pronto ({in_topic} -> {out_topic}: assinando a "
                f"origem e publicando o destino)",
                SERVICE_TIMEOUT_S,
            )
            self.get_logger().info(f"[fase_b_start] dedup_relay {in_topic} -> {out_topic} pronto")

        qresp = self._call(self.query_cli, '/trajectory_query',
                            TrajectoryQuery.Request(trajectory_id=0))
        if not qresp.trajectory:
            raise TimeoutError_("/trajectory_query devolveu 0 nos para trajectory_id=0")
        A_pos, A_quat = pose_msg_to_arrays(qresp.trajectory[0].pose)
        self.get_logger().info(
            f"[fase_b_start] pose-ancora A (1o no da trajectory 0): pos={A_pos}")

        with open(self.pose_yaml) as fh:
            doc = yaml.safe_load(fh)
        desired_pos, desired_quat = yaml_pose_to_arrays(doc['pose_trajectory_query'])

        Ainv_pos, Ainv_quat = pose_inverse(A_pos, A_quat)
        rel_pos, rel_quat = pose_compose(Ainv_pos, Ainv_quat, desired_pos, desired_quat)
        rel_quat = rel_quat / np.linalg.norm(rel_quat)
        self.get_logger().info(f"[fase_b_start] relative_pose: pos={rel_pos} quat={rel_quat}")

        pose_msg = Pose()
        pose_msg.position.x, pose_msg.position.y, pose_msg.position.z = (float(v) for v in rel_pos)
        (pose_msg.orientation.x, pose_msg.orientation.y,
         pose_msg.orientation.z, pose_msg.orientation.w) = (float(v) for v in rel_quat)

        sresp = self._call(self.start_cli, '/start_trajectory', StartTrajectory.Request(
            configuration_directory=self.config_dir,
            configuration_basename=self.config_basename,
            use_initial_pose=True,
            initial_pose=pose_msg,
            relative_to_trajectory_id=0,
        ))
        if sresp.status.code != StatusCode.OK:
            raise TimeoutError_(f"/start_trajectory falhou: {sresp.status.message}")
        self.get_logger().info(
            f"[fase_b_start] /start_trajectory ok -- nova trajectory_id={sresp.trajectory_id}")

        # So agora o cartographer_node tem assinante nos /localizacao/* --
        # com -start_trajectory_with_default_topics=false ele cria essas
        # assinaturas dentro do AddTrajectory() do /start_trajectory, nao antes.
        # So exige /localizacao/imu se o lua realmente usa IMU
        # (TRAJECTORY_BUILDER_2D.use_imu_data); com use_imu_data=false (o caso
        # do fsds_cartographer_localization.lua) o cartographer_node nunca
        # assina "imu", e esperar por isso travava sempre.
        lua_path = os.path.join(self.config_dir, self.config_basename)
        uses_imu = lua_use_imu_data(lua_path)
        self.get_logger().info(
            f"[fase_b_start] {lua_path}: use_imu_data={uses_imu}")
        for _in_topic, out_topic in DEDUP_TOPICS:
            if out_topic == '/localizacao/imu' and not uses_imu:
                self.get_logger().info(
                    f"[fase_b_start] use_imu_data=false -- nao espero assinante em {out_topic}")
                continue
            wait_condition(
                self,
                lambda o=out_topic: self.count_subscribers(o) >= 1,
                f"cartographer_node assinar {out_topic} (depois do /start_trajectory)",
                SERVICE_TIMEOUT_S,
            )
            self.get_logger().info(f"[fase_b_start] cartographer_node assinando {out_topic}")

        self._call(self.resume_cli, '/rosbag2_player/resume', Resume.Request())
        self.get_logger().info("[fase_b_start] /rosbag2_player/resume ok -- Fase B tocando")


def main():
    rclpy.init()
    node = FaseBStart()
    status = 0
    try:
        node.run()
    except TimeoutError_ as e:
        node.get_logger().error(f"[fase_b_start] FALHOU: {e}")
        print(f"FASE_B_START_FALHOU: {e}", file=sys.stderr)
        status = 1
    finally:
        node.destroy_node()
        rclpy.shutdown()
    sys.exit(status)


if __name__ == '__main__':
    main()
