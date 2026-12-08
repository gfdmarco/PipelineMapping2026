#!/usr/bin/env python3
"""salva_nos.py -- salva os nos da trajetoria 0 depois da troca do rodar_replay_localizacao.sh.

Espera o V2_SWITCH_DONE na pasta do run, aguarda 30 s de tempo do BAG (/clock,
use_sim_time ligado aqui mesmo), chama /trajectory_query (trajectory_id=0) e
grava <run>/nos_traj0.json com t, x, y, yaw (t = header.stamp, yaw como no
CarNode._on_trajectory). Para com erro se aparecer V2_ERROR ou BAG_ENDED antes.

Uso (num 2o terminal, logo depois de iniciar o rodar_replay_localizacao.sh):
  python3 salva_nos.py [pasta_do_run]
Sem argumento: espera aparecer uma pasta <raiz>/runs/v2_b_20261207_222014_*
sem BAG_ENDED e sem nos_traj0.json, criada ha menos de 2 min (a mais nova).
Precisa do ROS (humble) carregado (cartographer_ros_msgs vem do apt).
"""
import glob
import json
import os
import sys
import threading
import time

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from cartographer_ros_msgs.srv import TrajectoryQuery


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
from autonomous_vehicle.frames import yaw_from_quat  # noqa: E402

PATTERN = os.path.join(ROOT, 'runs', 'v2_b_20261207_222014_*')
MAX_AGE_S = 120.0
WAIT_BAG_S = 30.0
CALL_TIMEOUT_S = 10.0
POLL_S = 0.5


def find_run():
    """Pasta nova do replay; espera aparecer."""
    print(f"esperando pasta {PATTERN} (sem BAG_ENDED/nos_traj0.json, < {MAX_AGE_S:.0f} s)...", flush=True)
    while True:
        now = time.time()
        cands = [d for d in glob.glob(PATTERN)
                 if os.path.isdir(d)
                 and not os.path.exists(os.path.join(d, 'BAG_ENDED'))
                 and not os.path.exists(os.path.join(d, 'nos_traj0.json'))
                 and now - os.stat(d).st_ctime < MAX_AGE_S]
        if cands:
            return max(cands, key=lambda d: os.stat(d).st_ctime)
        time.sleep(POLL_S)


def stopped(run):
    for s in ('V2_ERROR', 'BAG_ENDED'):
        if os.path.exists(os.path.join(run, s)):
            return s
    return None


class Saver(Node):
    def __init__(self):
        super().__init__('salva_nos_traj0',
                         parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.cli = self.create_client(TrajectoryQuery, '/trajectory_query',
                                      callback_group=ReentrantCallbackGroup())

    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9


def main():
    run = os.path.abspath(sys.argv[1]) if len(sys.argv) > 1 and not sys.argv[1].startswith('-') else find_run()
    print(f"run: {run}", flush=True)
    rclpy.init()
    node = Saver()
    ex = MultiThreadedExecutor(num_threads=2)
    ex.add_node(node)
    threading.Thread(target=ex.spin, daemon=True).start()
    try:
        print("esperando V2_SWITCH_DONE...", flush=True)
        while not os.path.exists(os.path.join(run, 'V2_SWITCH_DONE')):
            s = stopped(run)
            if s:
                sys.exit(f"ERRO: {s} antes do V2_SWITCH_DONE")
            time.sleep(POLL_S)
        while node.now_s() == 0.0:                  # /clock ainda nao chegou
            time.sleep(0.1)
        t_sw = node.now_s()
        print(f"V2_SWITCH_DONE em t_bag={t_sw:.2f}; aguardando {WAIT_BAG_S:.0f} s do bag...", flush=True)
        while node.now_s() < t_sw + WAIT_BAG_S:
            s = stopped(run)
            if s:
                sys.exit(f"ERRO: {s} antes da consulta (t_bag={node.now_s():.2f})")
            time.sleep(0.1)
        if not node.cli.wait_for_service(timeout_sec=CALL_TIMEOUT_S):
            sys.exit(f"ERRO: /trajectory_query nao apareceu em {CALL_TIMEOUT_S:.0f} s")
        t_q = node.now_s()
        fut = node.cli.call_async(TrajectoryQuery.Request(trajectory_id=0))
        done = threading.Event()
        fut.add_done_callback(lambda _f: done.set())
        if not done.wait(CALL_TIMEOUT_S):
            sys.exit(f"ERRO: /trajectory_query sem resposta em {CALL_TIMEOUT_S:.0f} s")
        poses = fut.result().trajectory
        if len(poses) < 2:
            sys.exit(f"ERRO: /trajectory_query devolveu {len(poses)} nos para trajectory_id=0")
        out = {
            'run': run, 't_clock_troca': t_sw, 't_clock_consulta': t_q, 'n': len(poses),
            't': [p.header.stamp.sec + p.header.stamp.nanosec * 1e-9 for p in poses],
            'x': [p.pose.position.x for p in poses],
            'y': [p.pose.position.y for p in poses],
            'yaw': [yaw_from_quat(p.pose.orientation.x, p.pose.orientation.y,
                                  p.pose.orientation.z, p.pose.orientation.w) for p in poses],
        }
        path = os.path.join(run, 'nos_traj0.json')
        tmp = path + '.tmp'
        with open(tmp, 'w') as fh:
            json.dump(out, fh)
        os.replace(tmp, path)
        print(f"OK: {len(poses)} nos (t {out['t'][0]:.2f} .. {out['t'][-1]:.2f}) -> {path}", flush=True)
    finally:
        ex.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
