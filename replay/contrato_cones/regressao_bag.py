#!/usr/bin/env python3
"""regressao_bag.py -- os cones de um bag pelo callback atual e pelo novo: saida identica?

Le /lidar_node/cones (PoseArray) do bag e entrega cada mensagem a:
  orig  CarNode._cb_cones_pa de carNode_orig.py (codigo atual do Pipeline)
  novo  CarNode._cb_cones_pa de carNode.py      (com o patch)
  array CarNode._cb_cones (Float32MultiArray, contrato antigo) com a mensagem
        convertida para [lateral = -y, frente = x, round(z)]
com a chegada = horario de gravacao no bag. Compara bit a bit os cones
entregues ao process(), o carimbo usado nas poses de medicao e as deteccoes.

Uso: python3 regressao_bag.py [pasta_do_bag]   (default: runs/20261208_142237/bag)
"""
import os
import sys

sys.dont_write_bytecode = True
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import numpy as np

import _harness as H

BAG = os.path.expanduser('~/Mapping2026/runs/20261208_142237/bag')
TOPIC = '/lidar_node/cones'


def read_bag(uri):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from geometry_msgs.msg import PoseArray
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=uri, storage_id='sqlite3'),
           rosbag2_py.ConverterOptions('', ''))
    r.set_filter(rosbag2_py.StorageFilter(topics=[TOPIC]))
    while r.has_next():
        _, data, t = r.read_next()
        yield t, deserialize_message(data, PoseArray)


def bitwise_equal(a, b):
    a, b = np.asarray(a, dtype=float), np.asarray(b, dtype=float)
    return a.shape == b.shape and a.tobytes() == b.tobytes()


def main():
    from std_msgs.msg import Float32MultiArray
    uri = sys.argv[1] if len(sys.argv) > 1 else BAG
    orig, novo = H.load_carnode('orig'), H.load_carnode('novo')
    so, sn, sa = H.fake_self(orig), H.fake_self(novo), H.fake_self(orig)
    n = n_cones = n_vazias = 0
    diffs, diffs_array = [], []
    frames, z_vals, ages = set(), set(), []
    n_nonfinite = n_badcls = 0
    for t, msg in read_bag(uri):
        n += 1
        frames.add(msg.header.frame_id)
        raw = np.array([[p.position.x, p.position.y, p.position.z] for p in msg.poses],
                       dtype=float).reshape(-1, 3)
        n_cones += len(raw)
        n_vazias += int(len(raw) == 0)
        fin = np.isfinite(raw).all(axis=1)
        n_nonfinite += int((~fin).sum())
        z_vals.update(np.unique(raw[fin, 2]).tolist())
        n_badcls += int((~np.isin(np.rint(raw[fin, 2]), (0, 1, 2, 3))).sum())
        stamp_ns = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        if stamp_ns:
            ages.append((t - stamp_ns) * 1e-9)
        for s in (so, sn, sa):
            s.clock.ns = t
        orig.CarNode._cb_cones_pa(so, msg)
        novo.CarNode._cb_cones_pa(sn, msg)
        a, b = so.calls[-1], sn.calls[-1]
        if not (bitwise_equal(a[0], b[0]) and a[1] == b[1] and a[2] == b[2]):
            diffs.append((n, a, b))
        # contrato antigo: mesma mensagem como Float32MultiArray
        if fin.all():
            fa = Float32MultiArray()
            fa.data = np.c_[-raw[:, 1], raw[:, 0], [round(z) for z in raw[:, 2]]] \
                .astype(np.float32).flatten().tolist() if len(raw) else []
            orig.CarNode._cb_cones(sa, fa)
            # Float32 no fio: compara com os cones do PoseArray arredondados a float32
            ref = np.asarray(a[0], dtype=np.float32).astype(float)
            if not bitwise_equal(sa.calls[-1][0], ref):
                diffs_array.append(n)
    det_eq = len(so.detections) == len(sn.detections) and all(
        da[0] == db[0] and da[2] == db[2] and bitwise_equal(da[1], db[1])
        for da, db in zip(so.detections, sn.detections))
    ages = np.asarray(ages)
    print(f"bag: {uri}  topico {TOPIC}")
    print(f"mensagens: {n}  cones: {n_cones}  vazias: {n_vazias}  frame_id: {sorted(frames)}")
    print(f"valores de z: {sorted(z_vals)}  nao finitos: {n_nonfinite}  cor fora de 0..3: {n_badcls}")
    if len(ages):
        print(f"idade (gravacao - carimbo) s: mediana {np.median(ages):.4f}  min {ages.min():.4f}  "
              f"max {ages.max():.4f}  <0: {(ages < 0).sum()}  >0.5: {(ages > 0.5).sum()}")
    print(f"orig x novo  process(): {n - len(diffs)}/{n} identicas  "
          f"deteccoes: {len(so.detections)} x {len(sn.detections)} {'identicas' if det_eq else 'DIFERENTES'}")
    print(f"orig PoseArray x _cb_cones (Float32MultiArray): {n - len(diffs_array)}/{n} identicas")
    ev = sn.tele.of('cones_contrato')
    print(f"novo: {len(ev)} eventos cones_contrato, avisos de idade: {len(sn.logger.warnings)}, "
          f"descartes: nao finito {sn.cs_total['n_nao_finito']}, cor {sn.cs_total['n_cor_invalida']}")
    for k, a, b in diffs[:5]:
        print(f"  DIFF msg {k}: orig {a[0].tolist()} {a[1]}  novo {b[0].tolist()} {b[1]}")
    ok = not diffs and not diffs_array and det_eq
    print("REGRESSAO OK" if ok else "REGRESSAO FALHOU")
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
