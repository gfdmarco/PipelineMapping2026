#!/usr/bin/env python3
"""test_contrato_offline.py -- testes do contrato de cones (Etapa 5) no CarNode.

Uso (com o ROS e o SLAM carregados por source):
    source /opt/ros/humble/setup.bash
    source ~/Mapping2026/SLAM/SLAM/install/setup.bash   # cartographer_ros_msgs (teste de QoS)
    python3 test_contrato_offline.py --alvo orig   # carNode_orig.py (codigo atual do Pipeline)
    python3 test_contrato_offline.py --alvo novo   # carNode.py (com o patch)

Os testes chamam CarNode._cb_cones_pa num objeto falso (relogio controlado),
exceto o de QoS, que sobe o CarNode de verdade (fsds com stub) e publica com
best_effort e com reliable.
"""
import argparse
import math
import os
import sys
import time
import traceback

sys.dont_write_bytecode = True
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import numpy as np

import _harness as H

S = 1_000_000_000
RESULTS = []
TESTS = []


def case(fn):
    TESTS.append(fn)
    return fn


def flush(s, cb, now_ns):
    """Fecha a janela de telemetria: mensagem vazia 6 s depois, carimbo = chegada."""
    s.clock.ns = now_ns + 6 * S
    cb(s, H.pose_array([], s.clock.ns))
    ev = s.tele.of('cones_contrato')
    assert ev, "nenhum evento 'cones_contrato' na telemetria"
    return ev[-1]


@case
def nan_inf(mod):
    """Cone com NaN/inf e descartado antes do round; os bons seguem; contados."""
    s = H.fake_self(mod, 10 * S)
    cb = mod.CarNode._cb_cones_pa
    cb(s, H.pose_array([(5, 1, 0), (6.5, 0, math.nan), (math.nan, 1, 0), (6, -1, 1), (7, 1, math.inf),
                        (8, -math.inf, 1)], 10 * S))
    assert len(s.calls) == 1, f"process chamado {len(s.calls)} vezes"
    cones = s.calls[0][0]
    exp = np.array([[-1.0, 5.0, 0.0], [1.0, 6.0, 1.0]])
    assert np.array_equal(cones, exp), f"cones {cones.tolist()} != {exp.tolist()}"
    assert np.isfinite(s.detections[0][1]).all()
    ev = flush(s, cb, 10 * S)
    assert ev.get('n_nao_finito') == 4, f"n_nao_finito={ev.get('n_nao_finito')}"


@case
def cor_desconhecida(mod):
    """Codigo fora de 0..3 e descartado e contado; 3 (laranja pequeno) continua."""
    s = H.fake_self(mod, 10 * S)
    cb = mod.CarNode._cb_cones_pa
    cb(s, H.pose_array([(5, 1, 0), (5, -1, 1), (6, 0, 2), (7, 0, 3),
                        (8, 0, 7), (9, 0, -1), (10, 0, 3.6)], 10 * S))
    cones = s.calls[0][0]
    assert cones[:, 2].tolist() == [0, 1, 2, 3], f"classes {cones[:, 2].tolist()}"
    assert cones[:, 1].tolist() == [5, 5, 6, 7], f"frente {cones[:, 1].tolist()}"
    ev = flush(s, cb, 10 * S)
    assert ev.get('n_cor_invalida') == 3, f"n_cor_invalida={ev.get('n_cor_invalida')}"


@case
def cor_fracionaria(mod):
    """z a mais de 0,05 de um inteiro e descartado e contado: 0,9, 2,9 (distancia viraria
    laranja) e 0,49 saem; 1,0 e 0,98 ficam (como amarelo)."""
    s = H.fake_self(mod, 10 * S)
    cb = mod.CarNode._cb_cones_pa
    cb(s, H.pose_array([(4, 1, 0.9), (5, 1, 2.9), (6, 1, 0.49), (7, -1, 1.0), (8, -1, 0.98)],
                       10 * S))
    cones = s.calls[0][0]
    assert cones[:, 1].tolist() == [7, 8], f"frente {cones[:, 1].tolist()} (esperado [7, 8])"
    assert cones[:, 2].tolist() == [1, 1], f"classes {cones[:, 2].tolist()}"
    ev = flush(s, cb, 10 * S)
    assert ev.get('n_cor_invalida') == 3, f"n_cor_invalida={ev.get('n_cor_invalida')}"


class _TfStub:
    """tf_buffer falso: base_link -> zed_link com translacao (tx, ty), sem rotacao."""
    def __init__(self, tx=None, ty=None):
        self.t, self.calls = (tx, ty), []

    def lookup_transform(self, target, source, stamp):
        from geometry_msgs.msg import TransformStamped
        from tf2_ros import TransformException
        self.calls.append((target, source, stamp.nanoseconds))
        if self.t[0] is None:
            raise TransformException("sem TF base_link -> zed_link")
        tf = TransformStamped()
        tf.header.frame_id, tf.child_frame_id = target, source
        tf.transform.translation.x, tf.transform.translation.y = self.t
        tf.transform.rotation.w = 1.0
        return tf


@case
def zed_link_para_base_link(mod):
    """Carro: cone em (5, 0) no zed_link, TF de 1,0 m a frente e 0,1 m a esquerda ->
    (6, 0,1) no base_link, com a TF consultada no carimbo. Sem a TF: cones ignorados +
    cones_tf_fail."""
    s = H.fake_self(mod, 10 * S)
    s.tf_buffer = _TfStub(1.0, 0.1)
    mod.CarNode._cb_cones_pa(s, H.pose_array([(5, 0, 1)], 9_900_000_000, frame='zed_link'))
    assert s.tf_buffer.calls == [('base_link', 'zed_link', 9_900_000_000)], \
        f"lookup {s.tf_buffer.calls}"
    cones = s.calls[0][0]           # interno: [lateral (+direita), frente, classe]
    x_base, y_base = cones[0, 1], -cones[0, 0]
    assert abs(x_base - 6.0) < 1e-9 and abs(y_base - 0.1) < 1e-9, \
        f"base_link ({x_base}, {y_base}) != (6, 0.1)"
    assert cones[0, 2] == 1
    s2 = H.fake_self(mod, 10 * S)
    s2.tf_buffer = _TfStub()
    mod.CarNode._cb_cones_pa(s2, H.pose_array([(5, 0, 1)], 10 * S, frame='zed_link'))
    assert s2.calls == [] and s2.detections == [], "sem TF os cones nao foram ignorados"
    assert s2.tele.of('cones_tf_fail'), "sem evento cones_tf_fail"


@case
def vetor_vazio(mod):
    """Vetor vazio = 'nao ha cones': process recebe (0,3), nenhuma deteccao gravada."""
    s = H.fake_self(mod, 10 * S)
    mod.CarNode._cb_cones_pa(s, H.pose_array([], 10 * S))
    assert len(s.calls) == 1, "process nao foi chamado (o watchdog frearia)"
    assert s.calls[0][0].shape == (0, 3), f"shape {s.calls[0][0].shape}"
    assert s.detections == [], "vetor vazio virou deteccao"


@case
def carimbo_no_futuro(mod):
    """Carimbo 1 s a frente da chegada: cones processados, idade negativa + aviso."""
    s = H.fake_self(mod, 10 * S)
    cb = mod.CarNode._cb_cones_pa
    cb(s, H.pose_array([(5, 1, 0)], 11 * S))
    assert len(s.calls) == 1 and len(s.calls[0][0]) == 1, "cones nao processados"
    assert s.calls[0][1][2] == 11 * S, "pose_meas nao usou o carimbo"
    ev = flush(s, cb, 10 * S)
    assert ev.get('n_idade_neg') == 1, f"n_idade_neg={ev.get('n_idade_neg')}"
    assert abs(ev.get('idade_min_s') + 1.0) < 1e-6, f"idade_min_s={ev.get('idade_min_s')}"
    assert s.logger.warnings, "sem aviso no log"


@case
def carimbo_atrasado(mod):
    """Carimbo 0,8 s antes da chegada: mediana/maximo na telemetria + aviso."""
    s = H.fake_self(mod, 10 * S)
    cb = mod.CarNode._cb_cones_pa
    for k, age in enumerate((0.1, 0.1, 0.8)):
        s.clock.ns = 10 * S + k * S // 10
        cb(s, H.pose_array([(5, 1, 0)], s.clock.ns - int(age * S)))
    ev = flush(s, cb, 10 * S)
    assert abs(ev.get('idade_med_s') - 0.1) < 1e-6, f"idade_med_s={ev.get('idade_med_s')}"
    assert abs(ev.get('idade_max_s') - 0.8) < 1e-6, f"idade_max_s={ev.get('idade_max_s')}"
    assert ev.get('n_idade_gt_0_5') == 1
    assert s.logger.warnings, "sem aviso no log"


@case
def qos_best_effort_e_reliable(mod):
    """CarNode real: publicador best_effort (Percepcao) e reliable (bridge FSDS) chegam."""
    import rclpy
    from rclpy.node import Node
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy

    topic = f'/teste_contrato/cones_{os.getpid()}'
    os.environ.setdefault('MAPPING_RUN_DIR', os.path.join(
        os.environ.get('TMPDIR', '/tmp'), f'contrato_cones_{os.getpid()}'))
    os.makedirs(os.environ['MAPPING_RUN_DIR'], exist_ok=True)
    rclpy.init(args=['--ros-args', '-p', f'cones_topic:={topic}'])
    try:
        car = mod.CarNode()
        got = []
        car.process = lambda cones, *a, **k: got.append(np.array(cones))
        pub_node = Node('teste_contrato_pub')

        def qos(rel):
            return QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=10,
                              reliability=rel, durability=DurabilityPolicy.VOLATILE)
        p_be = pub_node.create_publisher(type(H.pose_array([], 0)), topic,
                                         qos(ReliabilityPolicy.BEST_EFFORT))
        p_rel = pub_node.create_publisher(type(H.pose_array([], 0)), topic,
                                          qos(ReliabilityPolicy.RELIABLE))
        ex = SingleThreadedExecutor()
        ex.add_node(car)
        ex.add_node(pub_node)
        t_end = time.monotonic() + 4.0
        while time.monotonic() < t_end:
            stamp = car.get_clock().now().nanoseconds
            p_be.publish(H.pose_array([(1.0, 0.0, 0)], stamp))       # frente = 1 -> best_effort
            p_rel.publish(H.pose_array([(2.0, 0.0, 1)], stamp))      # frente = 2 -> reliable
            ex.spin_once(timeout_sec=0.05)
        frente = [float(c[0, 1]) for c in got if len(c)]
        n_be, n_rel = frente.count(1.0), frente.count(2.0)
        ex.remove_node(car)
        ex.remove_node(pub_node)
        car.destroy_node()
        pub_node.destroy_node()
        assert n_rel > 0, f"reliable: 0 mensagens (best_effort: {n_be})"
        assert n_be > 0, f"best_effort: 0 mensagens (reliable: {n_rel})"
    finally:
        rclpy.shutdown()


def _carnode_real(mod, cones_msg):
    """CarNode de verdade (fsds com stub) com a telemetria do harness."""
    import rclpy
    run_dir = os.path.join(os.environ.get('TMPDIR', '/tmp'), f'contrato_cones_{os.getpid()}')
    os.environ.setdefault('MAPPING_RUN_DIR', run_dir)
    os.makedirs(os.environ['MAPPING_RUN_DIR'], exist_ok=True)
    rclpy.init(args=['--ros-args', '-p', f'cones_msg:={cones_msg}',
                     '-p', f'cones_topic:=/teste_contrato/final_{os.getpid()}'])
    car = mod.CarNode()
    car.tele.close()
    car.tele = H.Tele(H.FakeClock())
    car.process = lambda *a, **k: None
    return car


@case
def resumo_final_destroy_node(mod):
    """destroy_node emite o ultimo 'cones_contrato' (final=True) com posearray, e nao
    quebra nem emite nada com cones_msg:=array."""
    import rclpy
    for modo in ('posearray', 'array'):
        car = _carnode_real(mod, modo)
        try:
            if modo == 'posearray':
                stamp = car.get_clock().now().nanoseconds
                for _ in range(2):          # 2 msgs na mesma janela (< 5 s): sem evento ainda
                    car._cb_cones_pa(H.pose_array([(5, 1, 0), (6, 1, 7)], stamp))
                assert not car.tele.of('cones_contrato'), "evento antes do fim da janela"
            car.destroy_node()              # nao pode lancar
            ev = car.tele.of('cones_contrato')
            if modo == 'posearray':
                assert ev, "posearray: destroy_node nao emitiu o resumo final"
                assert ev[-1].get('final') is True and ev[-1].get('n_msgs') == 2 \
                    and ev[-1].get('n_cor_invalida') == 2, f"posearray: resumo {ev[-1]}"
            else:
                assert not ev, f"array: emitiu cones_contrato {ev}"
            assert car.tele.of('run_end'), f"{modo}: run_end nao emitido"
        finally:
            rclpy.shutdown()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--alvo', choices=('orig', 'novo'), required=True)
    ap.add_argument('-v', action='store_true', help='traceback das falhas')
    a = ap.parse_args()
    mod = H.load_carnode(a.alvo)
    print(f"alvo: {a.alvo} ({mod.__file__})")
    for fn in TESTS:
        try:
            fn(mod)
            RESULTS.append((fn.__name__, "OK", ""))
        except AssertionError as e:
            RESULTS.append((fn.__name__, "FALHOU", str(e)))
        except Exception as e:
            RESULTS.append((fn.__name__, "ERRO", f"{type(e).__name__}: {e}"))
            if a.v:
                traceback.print_exc()
    for n, st, msg in RESULTS:
        print(f"  {st:7s} {n}" + (f"  -- {msg}" if msg else ""))
    bad = sum(st != "OK" for _, st, _ in RESULTS)
    print(f"{len(RESULTS) - bad}/{len(RESULTS)} ok")
    sys.exit(1 if bad else 0)


if __name__ == '__main__':
    main()
