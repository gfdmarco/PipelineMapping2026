#!/usr/bin/env python3
"""avalia_rota_bag.py -- rota local com e sem memoria de cones, contra o centro
da pista do GT, na volta 1 de um run gravado (malha aberta).

Entradas (do run):
  bag/  /lidar_node/cones (PoseArray, carimbo da captura, base_link)
        /imu/odometry     pose odom (a mesma da TF odom->base_link, como o
                          odom_tf_replay.py; o bag nao grava /tf)
        /gt/odom          pose verdadeira (so para pôr a rota no mundo)
  fsdsBridge.jsonl  gt_track (cones do GT)
  carNode.jsonl     lap_closed 1 (fim da volta 1, mesmo relogio do bag)

Por mensagem de cones (inclusive vazias), como o Mission.step:
  pose_meas = odom interpolada no carimbo; pose atual = ultima odom recebida
  ate a chegada da mensagem; sem memoria -> planPath(frame);
  com memoria -> LocalConeMemory.update + plan_cones -> planPath.
A rota (frame do carro na pose atual) vai para o mundo com o /gt/odom no
mesmo instante da pose atual.

Metricas (volta 1):
  desvio      media da distancia ao centro do GT dos pontos da rota de 3 a 6 m
              (comprimento de arco a partir do carro); mediana e p95 por frame
  sem rota    % de frames cuja rota nao chega a 3 m, medida a partir da pose
              ATUAL: a rota (sem memoria: no frame da captura) e levada da pose
              odom da captura para a atual, os pontos que ficaram atras saem e
              o comprimento conta a partir do carro (com memoria a rota ja esta
              na pose atual)
  vazia       % de frames em que o planPath devolve rota vazia
  fora        % de frames com algum ponto de 3-6 m a mais de 1,75 m do centro
  recuo       % de rotas em que a frente recua > 1 m entre waypoints seguidos

Uso: python3 avalia_rota_bag.py <run_dir> [--mem 5.0]
"""
import sys
sys.dont_write_bytecode = True

import argparse
import importlib
import json
import os
import types

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))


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
PKG_DIR = os.path.join(ROOT, 'src', 'pipeline', 'autonomous_vehicle', 'autonomous_vehicle')
pkg = types.ModuleType('autonomous_vehicle')
pkg.__path__ = [PKG_DIR]
sys.modules['autonomous_vehicle'] = pkg
lm = importlib.import_module('autonomous_vehicle.localMemory')
pp = importlib.import_module('autonomous_vehicle.pathPlanning')
frames = importlib.import_module('autonomous_vehicle.frames')

HALF_W = 1.75
S_MIN, S_MAX, S_STEP = 3.0, 6.0, 0.25


def open_reader(bag, topics):
    import rosbag2_py
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=bag, storage_id='sqlite3'),
           rosbag2_py.ConverterOptions('', ''))
    r.set_filter(rosbag2_py.StorageFilter(topics=topics))
    return r


def read_bag(bag):
    from rclpy.serialization import deserialize_message
    from geometry_msgs.msg import PoseArray
    from nav_msgs.msg import Odometry
    r = open_reader(bag, ['/lidar_node/cones', '/imu/odometry', '/gt/odom'])
    cones, odo, gt = [], [], []
    while r.has_next():
        topic, data, t_rec = r.read_next()
        t_rec *= 1e-9
        if topic == '/lidar_node/cones':
            m = deserialize_message(data, PoseArray)
            fr = m.header.frame_id.lstrip('/')
            if fr and fr != 'base_link':
                sys.exit(f"ERRO: cones em '{fr}' (so base_link)")
            xyc = np.array([[p.position.x, p.position.y, round(p.position.z)] for p in m.poses],
                           dtype=float).reshape(-1, 3)
            st = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            c = np.c_[-xyc[:, 1], xyc[:, 0], xyc[:, 2]] if len(xyc) else np.empty((0, 3))
            cones.append((t_rec, st if st > 0 else t_rec, c))
        else:
            m = deserialize_message(data, Odometry)
            p, q = m.pose.pose.position, m.pose.pose.orientation
            st = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            v = m.twist.twist.linear
            row = (st, p.x, p.y, frames.yaw_from_quat(q.x, q.y, q.z, q.w), t_rec, float(np.hypot(v.x, v.y)))
            (odo if topic == '/imu/odometry' else gt).append(row)
    return cones, _arr(odo), _arr(gt)


def _arr(rows):
    a = np.array(sorted(rows))
    _, u = np.unique(a[:, 0], return_index=True)
    a = a[u]
    a[:, 3] = np.unwrap(a[:, 3])
    return a


def interp(a, t):
    """(x, y, yaw) interpolado no instante t (None fora do intervalo)."""
    if t < a[0, 0] or t > a[-1, 0]:
        return None
    return tuple(float(np.interp(t, a[:, 0], a[:, k])) for k in (1, 2, 3))


def center_line(gt_cones, gt_traj):
    """Centro da pista: medios azul<->amarelo, ordenados pelo arco da volta e densificados."""
    b = gt_cones[gt_cones[:, 2] == 0, :2]
    y = gt_cones[gt_cones[:, 2] == 1, :2]
    mids = []
    for A, B in ((b, y), (y, b)):
        for p in A:
            d = np.hypot(B[:, 0] - p[0], B[:, 1] - p[1])
            k = int(np.argmin(d))
            if d[k] < 7.0:
                mids.append((p + B[k]) / 2)
    mids = np.array(mids)
    seg = np.hypot(*np.diff(gt_traj[:, 1:3], axis=0).T)
    s_traj = np.r_[0, np.cumsum(seg)]
    d = np.hypot(mids[:, None, 0] - gt_traj[None, :, 1], mids[:, None, 1] - gt_traj[None, :, 2])
    s_mid = s_traj[np.argmin(d, axis=1)]
    o = np.argsort(s_mid)
    mids, s_mid = mids[o], s_mid[o]
    pts, ss = [], []
    for i in range(len(mids) - 1):
        n = max(1, int(np.ceil(np.hypot(*(mids[i + 1] - mids[i])) / 0.2)))
        for a in np.arange(n) / n:
            pts.append(mids[i] * (1 - a) + mids[i + 1] * a)
            ss.append(s_mid[i] * (1 - a) + s_mid[i + 1] * a)
    return np.array(pts), np.array(ss), s_traj


def sample_route(path):
    """Pontos [lateral, frente] da rota de S_MIN a S_MAX de arco (None se nao chega a S_MIN)."""
    if len(path) < 2:
        return None
    seg = np.hypot(*np.diff(path, axis=0).T)
    s = np.r_[0, np.cumsum(seg)]
    if s[-1] < S_MIN:
        return None
    q = np.arange(S_MIN, min(S_MAX, s[-1]) + 1e-9, S_STEP)
    return np.column_stack([np.interp(q, s, path[:, 0]), np.interp(q, s, path[:, 1])])


def reach_now(path, meas, now):
    """Comprimento da rota a partir do carro na pose ATUAL (odom)."""
    if len(path) < 2:
        return 0.0
    pts = np.asarray(path[1:], float)                    # sem o (0, 0) da captura
    if meas is not None and meas != now:
        pts = frames.world_to_car(frames.car_to_world(pts, meas), now)
    pts = pts[pts[:, 1] > 0.0]                           # ficou atras do carro -> sai
    if not len(pts):
        return 0.0
    pts = np.vstack([[0.0, 0.0], pts])
    return float(np.hypot(*np.diff(pts, axis=0).T).sum())


def evaluate(run, mem_s):
    cones, odo, gt = read_bag(os.path.join(run, 'bag'))
    lap1 = None
    for l in open(os.path.join(run, 'carNode.jsonl')):
        e = json.loads(l)
        if e.get('ev') == 'lap_closed' and e.get('lap') == 1:
            lap1 = e['t']; break
    gtc = None
    for l in open(os.path.join(run, 'fsdsBridge.jsonl')):
        e = json.loads(l)
        if e.get('ev') == 'gt_track':
            gtc = np.asarray(e['cones'], float); break
    t0 = odo[0, 4]
    lap_traj = gt[(gt[:, 4] >= t0) & (gt[:, 4] <= lap1)]
    C, Cs, s_traj = center_line(gtc, lap_traj)

    odo_rec = odo[np.argsort(odo[:, 4])]
    res = {}
    for name, ms in (("sem", 0.0), ("com", mem_s)):
        planner = pp.PathPlanner()
        mem = lm.LocalConeMemory(ms) if ms > 0 else None
        rows = []
        for t_rec, st, c in cones:
            if t_rec > lap1:
                break
            k = np.searchsorted(odo_rec[:, 4], t_rec, side='right') - 1
            if k < 0:
                continue                                     # antes da 1a odom (como o CarNode sem TF)
            now = tuple(odo_rec[k, 1:4]); t_now = odo_rec[k, 0]; v = odo_rec[k, 5]
            meas = interp(odo, st)
            g_now = interp(gt, t_now)
            if g_now is None:
                continue
            c12 = int((np.hypot(c[:, 0], c[:, 1]) < 12.0).sum()) if len(c) else 0
            inp, n_mem = c, 0
            if mem is not None:
                mem.update(c, meas if meas is not None else now, t_rec, v)
                inp, n_mem, _ = mem.plan_cones(c, meas if meas is not None else now, now, t_rec)
            path = planner.planPath(inp)
            smp = sample_route(path)
            # rota sem memoria esta no frame da captura; com memoria, no atual
            reach = reach_now(path, (meas if meas is not None else now) if mem is None else now, now)
            # arco do carro na volta (GT) -> trecho do centro valido
            dtr = np.hypot(lap_traj[:, 1] - g_now[0], lap_traj[:, 2] - g_now[1])
            s_car = s_traj[int(np.argmin(dtr))]
            win = (Cs > s_car - 5.0) & (Cs < s_car + 25.0)
            dev = mx = None
            if smp is not None and win.any():
                W = frames.car_to_world(smp, g_now)
                CC = C[win]
                dd = np.hypot(W[:, None, 0] - CC[None, :, 0], W[:, None, 1] - CC[None, :, 1]).min(axis=1)
                dev, mx = float(dd.mean()), float(dd.max())
            recuo = bool(len(path) > 2 and (np.diff(path[:, 1]) < -1.0).any())
            rows.append(dict(t=t_rec, n=len(c), n12=c12, n_plan=len(inp), n_mem=n_mem,
                             dev=dev, mx=mx, recuo=recuo, has=reach >= S_MIN, vazia=len(path) == 0))
        res[name] = (rows, mem.resets if mem is not None else 0)

    # deriva relativa da odom em 5 s (contra o GT)
    errs = []
    for i in range(0, len(odo), 25):
        t1 = odo[i, 0]
        if t1 + 5.0 > odo[-1, 0] or odo[i, 4] > lap1:
            continue
        a0, a1 = interp(odo, t1), interp(odo, t1 + 5.0)
        g0, g1 = interp(gt, t1), interp(gt, t1 + 5.0)
        if None in (a0, a1, g0, g1):
            continue
        ro = frames.world_to_car(np.array([a1[:2]]), a0)[0]
        rg = frames.world_to_car(np.array([g1[:2]]), g0)[0]
        errs.append(float(np.hypot(*(ro - rg))))
    return res, np.array(errs)


def summary(rows, only=None):
    n = len(rows)
    dev = np.array([r['dev'] for r in rows if r['dev'] is not None and (only is None or r['t'] in only)])
    return {
        "frames": n,
        "cones<12m": np.mean([r['n12'] for r in rows]),
        "<=2 cones<12m %": 100 * np.mean([r['n12'] <= 2 for r in rows]),
        "n_plan": np.mean([r['n_plan'] for r in rows]),
        "sem rota %": 100 * np.mean([not r['has'] for r in rows]),
        "vazia %": 100 * np.mean([r['vazia'] for r in rows]),
        "desvio med": float(np.median(dev)) if len(dev) else float('nan'),
        "desvio p95": float(np.percentile(dev, 95)) if len(dev) else float('nan'),
        "fora %": 100 * np.mean([r['mx'] is not None and r['mx'] > HALF_W for r in rows]),
        "recuo %": 100 * np.mean([r['recuo'] for r in rows]),
    }


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('run')
    ap.add_argument('--mem', type=float, default=5.0)
    ap.add_argument('--json', help='grava o resumo neste arquivo')
    a = ap.parse_args()
    res, drift = evaluate(a.run, a.mem)
    rs, rc = res["sem"][0], res["com"][0]
    common = {r['t'] for r in rs if r['dev'] is not None} & {r['t'] for r in rc if r['dev'] is not None}
    S, Cm = summary(rs), summary(rc)
    Sc, Cc = summary(rs, common), summary(rc, common)
    print(f"run {os.path.basename(a.run.rstrip('/'))}  volta 1, memoria {a.mem} s  "
          f"(resets por salto de odom: {res['com'][1]})")
    print(f"deriva relativa da odom em 5 s (vs GT): mediana {np.median(drift):.3f} m, "
          f"p95 {np.percentile(drift, 95):.3f} m")
    print(f"{'':22}{'sem':>10}{'com':>10}")
    for k in S:
        print(f"{k:22}{S[k]:>10.3f}{Cm[k]:>10.3f}")
    print(f"{'frames comuns':22}{len(common):>10d}")
    print(f"{'desvio med (comuns)':22}{Sc['desvio med']:>10.3f}{Cc['desvio med']:>10.3f}")
    print(f"{'desvio p95 (comuns)':22}{Sc['desvio p95']:>10.3f}{Cc['desvio p95']:>10.3f}")
    if a.json:
        json.dump({"sem": S, "com": Cm, "sem_comuns": Sc, "com_comuns": Cc,
                   "drift_med": float(np.median(drift)), "drift_p95": float(np.percentile(drift, 95)),
                   "resets": res['com'][1]}, open(a.json, 'w'), indent=1)


if __name__ == '__main__':
    main()
