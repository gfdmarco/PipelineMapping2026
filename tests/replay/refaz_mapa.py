#!/usr/bin/env python3
"""refaz_mapa.py -- refaz o mapa congelado (voltas 1-3) offline e mede duplicados.

Hipotese: os duplicados do mapa congelado nascem da pose da TF ao vivo e so
sumiriam num _reproject, que nao dispara depois da troca. Aqui o mapa e refeito
com a MESMA conta do CarNode._reproject (ConeMapper.update + pose_at), usando
as poses de:
  --poses nos  (padrao) nos da trajetoria 0 salvos pelo salva_nos.py
                (<run_replay>/nos_traj0.json)
  --poses gt   /gt/odom do bag (controle: espera ~0 duplicados, RMSE ~0,05 m)

Entrada: /lidar_node/cones do bag do run AO VIVO, convertido como no
_cb_cones_pa (entra PoseArray base_link [x frente, y ESQUERDA, z classe];
sai [lateral (+DIREITA), frente, classe]). Volta de cada deteccao = quantos
lap_closed do carNode.jsonl ocorreram ate o tempo de GRAVACAO no bag (~chegada
no CarNode, como o lap e atribuido ao vivo). Entram so as voltas 1-3 (lap < 3).
Deteccoes fora de [t_0, t_N] das poses sao DESCARTADAS (sem pose saturada).

Metrica contra o gt_track do fsdsBridge.jsonl: so confirmados (hits >= 3),
ICP rigido 2D com raio 3,0 m e depois 1,0 m, pareamento final a 1,0 m.
Duplicados = cones do GT com mais de um confirmado pareado.

Uso:
  refaz_mapa.py --check                       # metrica no map_snapshot da volta 3 ao vivo
  refaz_mapa.py --snapshot 5 --live <run>     # so a metrica do map_snapshot da volta 5
  refaz_mapa.py --poses gt                    # controle com o GT
  refaz_mapa.py <run_replay>                  # nos da trajetoria 0 do replay
  opcoes: --live <run ao vivo> (padrao <raiz>/runs/20261207_222014)
"""
import argparse
import json
import os
import sys
from collections import Counter

import numpy as np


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
from autonomous_vehicle.coneMapper import ConeMapper          # noqa: E402
from autonomous_vehicle.frames import wrap_angle, yaw_from_quat  # noqa: E402

LAPS_KEEP = 3              # freeze_after_laps: entram as deteccoes com lap < 3
ICP_RADII = (3.0, 1.0)
MATCH_DIST = 1.0
CHECK_DUP, CHECK_RMSE = 23, 0.32


# ---------------------------------------------------------------- pose_at
def pose_at(tq, t, x, y, yaw):
    """Copia de CarNode.pose_at (carNode.py), que nao da para importar sem o FSDS."""
    i = np.clip(np.searchsorted(t, tq), 1, len(t) - 1)   # t[i-1] <= tq <= t[i]
    a = np.clip((tq - t[i-1]) / (t[i] - t[i-1]), 0.0, 1.0)
    dyaw = wrap_angle(yaw[i] - yaw[i-1])
    return (x[i-1] + a * (x[i] - x[i-1]),
            y[i-1] + a * (y[i] - y[i-1]),
            wrap_angle(yaw[i-1] + a * dyaw))


# ---------------------------------------------------------------- metrica
def _nn(P, G):
    d = np.hypot(P[:, None, 0] - G[None, :, 0], P[:, None, 1] - G[None, :, 1])
    k = d.argmin(axis=1)
    return k, d[np.arange(len(P)), k]


def _icp(P, G):
    R, T = np.eye(2), np.zeros(2)
    for r in ICP_RADII:
        for _ in range(30):
            k, d = _nn(P @ R.T + T, G)
            ok = d < r
            if ok.sum() < 3:
                break
            A, B = P[ok], G[k[ok]]
            ma, mb = A.mean(0), B.mean(0)
            U, _, Vt = np.linalg.svd((A - ma).T @ (B - mb))
            D = np.diag([1.0, np.sign(np.linalg.det(Vt.T @ U.T))])
            R = Vt.T @ D @ U.T
            T = mb - R @ ma
    return R, T


def metric(xy, first_lap, gt_xy):
    """xy (N,2) dos confirmados; first_lap (N,) como no ConeMapper (0 = volta 1)."""
    R, T = _icp(xy, gt_xy)
    k, d = _nn(xy @ R.T + T, gt_xy)
    ok = d < MATCH_DIST
    _, cnt = np.unique(k[ok], return_counts=True)
    born = Counter(int(v) + 1 for v in first_lap)
    return {
        'confirmados': int(len(xy)),
        'pares': int(ok.sum()),
        'duplicados': int((cnt > 1).sum()),
        'longe_gt_1m': int((~ok).sum()),
        'rmse_m': float(np.sqrt(np.mean(d[ok] ** 2))) if ok.any() else float('nan'),
        'icp_giro_deg': float(np.degrees(np.arctan2(R[1, 0], R[0, 0]))),
        'icp_transl_m': float(np.hypot(*T)),
        'nascidos_por_volta': dict(sorted(born.items())),
    }


def show(title, r):
    print(f"\n=== {title} ===")
    print(f"confirmados        {r['confirmados']}")
    print(f"pareados (<=1,0 m) {r['pares']}")
    print(f"duplicados         {r['duplicados']}")
    print(f"longe do GT >1,0 m {r['longe_gt_1m']}")
    print(f"RMSE               {r['rmse_m']:.3f} m")
    print(f"ICP                giro {r['icp_giro_deg']:+.2f} deg, translacao {r['icp_transl_m']:.2f} m")
    print(f"nascidos por volta {r['nascidos_por_volta']}")


# ---------------------------------------------------------------- entradas
def load_live(live):
    laps, snap3, gt = {}, None, None
    with open(os.path.join(live, 'carNode.jsonl')) as fh:
        for line in fh:
            e = json.loads(line)
            if e.get('ev') == 'lap_closed':
                laps[int(e['lap'])] = float(e['t'])
            elif e.get('ev') == 'map_snapshot' and e.get('lap') == LAPS_KEEP:
                snap3 = e['cones']
    with open(os.path.join(live, 'fsdsBridge.jsonl')) as fh:
        for line in fh:
            e = json.loads(line)
            if e.get('ev') == 'gt_track':
                gt = np.asarray(e['cones'], float)[:, :2]
                break
    if gt is None:
        sys.exit("ERRO: gt_track nao encontrado no fsdsBridge.jsonl")
    lap_t = np.array([laps[i] for i in sorted(laps)])
    return lap_t, snap3, gt


def load_snapshot(live, lap):
    with open(os.path.join(live, 'carNode.jsonl')) as fh:
        for line in fh:
            e = json.loads(line)
            if e.get('ev') == 'map_snapshot' and e.get('lap') == lap:
                return e['cones']
    return None


def open_reader(bag, topics):
    import rosbag2_py
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=bag, storage_id='sqlite3'),
           rosbag2_py.ConverterOptions('', ''))
    r.set_filter(rosbag2_py.StorageFilter(topics=topics))
    return r


def read_detections(bag, lap_t):
    """[(stamp_s, cones (N,3) [lateral +DIREITA, frente, classe], lap)] na ordem do bag."""
    from rclpy.serialization import deserialize_message
    from geometry_msgs.msg import PoseArray
    r = open_reader(bag, ['/lidar_node/cones'])
    out, no_stamp = [], 0
    while r.has_next():
        _, data, t_rec = r.read_next()
        msg = deserialize_message(data, PoseArray)
        frame = msg.header.frame_id.lstrip('/')
        if frame and frame != 'base_link':
            sys.exit(f"ERRO: cones em '{frame}'; este script so trata base_link (sem TF)")
        xyc = np.array([[p.position.x, p.position.y, round(p.position.z)] for p in msg.poses],
                       dtype=float).reshape(-1, 3)
        if not len(xyc):
            continue
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if stamp == 0.0:                         # como o CarNode: sem carimbo usa a chegada
            stamp, no_stamp = t_rec * 1e-9, no_stamp + 1
        cones = np.c_[-xyc[:, 1], xyc[:, 0], xyc[:, 2]]
        lap = int(np.searchsorted(lap_t, t_rec * 1e-9, side='right'))   # lap_count na chegada
        out.append((stamp, cones, lap))
    if no_stamp:
        print(f"aviso: {no_stamp} mensagens sem carimbo (usado o tempo de gravacao)")
    return out


def poses_gt(bag):
    from rclpy.serialization import deserialize_message
    from nav_msgs.msg import Odometry
    r = open_reader(bag, ['/gt/odom'])
    rows = []
    while r.has_next():
        _, data, _ = r.read_next()
        m = deserialize_message(data, Odometry)
        p, q = m.pose.pose.position, m.pose.pose.orientation
        rows.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, p.x, p.y,
                     yaw_from_quat(q.x, q.y, q.z, q.w)))
    a = np.array(sorted(rows))
    _, u = np.unique(a[:, 0], return_index=True)     # searchsorted precisa de t estritamente crescente
    a = a[u]
    return a[:, 0], a[:, 1], a[:, 2], a[:, 3]


def poses_nos(run):
    path = os.path.join(run, 'nos_traj0.json')
    if not os.path.isfile(path):
        sys.exit(f"ERRO: {path} nao encontrado (rode o salva_nos.py durante o replay)")
    with open(path) as fh:
        j = json.load(fh)
    t = np.asarray(j['t'], float)
    o = np.argsort(t)
    return t[o], np.asarray(j['x'])[o], np.asarray(j['y'])[o], np.asarray(j['yaw'])[o]


# ---------------------------------------------------------------- main
def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('run_replay', nargs='?')
    ap.add_argument('--live', default=os.path.join(ROOT, 'runs', '20261207_222014'))
    ap.add_argument('--poses', choices=('nos', 'gt'), default='nos')
    ap.add_argument('--check', action='store_true')
    ap.add_argument('--snapshot', type=int, metavar='N',
                    help='so imprime a metrica do map_snapshot da volta N do run --live')
    a = ap.parse_args()
    live = os.path.abspath(os.path.expanduser(a.live))
    lap_t, snap3, gt = load_live(live)

    if a.snapshot is not None:
        snap = load_snapshot(live, a.snapshot)
        if snap is None:
            sys.exit(f"ERRO: map_snapshot da volta {a.snapshot} nao encontrado em {live}")
        s = np.array([c[:6] for c in snap], float)
        s = s[s[:, 3] >= 3]
        show(f"map_snapshot volta {a.snapshot} ({os.path.basename(live)})",
             metric(s[:, :2], s[:, 5].astype(int), gt))
        return

    # controle: snapshot da volta 3 ao vivo
    if snap3 is None:
        sys.exit("ERRO: map_snapshot da volta 3 nao encontrado")
    s = np.array([c[:6] for c in snap3], float)
    s = s[s[:, 3] >= 3]
    r_live = metric(s[:, :2], s[:, 5].astype(int), gt)
    show(f"ao vivo: map_snapshot volta {LAPS_KEEP} ({os.path.basename(live)})", r_live)
    if a.check:
        ok = r_live['duplicados'] == CHECK_DUP and round(r_live['rmse_m'], 2) == CHECK_RMSE
        print(f"\n--check: {'OK' if ok else 'FALHOU'} (esperado {CHECK_DUP} duplicados, RMSE {CHECK_RMSE} m)")
        sys.exit(0 if ok else 1)

    if a.poses == 'nos':
        if not a.run_replay:
            sys.exit("ERRO: informe a pasta do run do replay (ou --poses gt / --check)")
        run = os.path.abspath(os.path.expanduser(a.run_replay))
        t, x, y, yaw = poses_nos(run)
        fonte = f"nos da trajetoria 0 ({os.path.basename(run)})"
    else:
        t, x, y, yaw = poses_gt(os.path.join(live, 'bag'))
        fonte = "/gt/odom do bag"
    print(f"\nposes: {fonte}: {len(t)} amostras, t {t[0]:.2f} .. {t[-1]:.2f}")
    if len(t) < 2:
        sys.exit("ERRO: menos de 2 poses")

    dets = read_detections(os.path.join(live, 'bag'), lap_t)
    print(f"cortes lap_closed (voltas 1-{LAPS_KEEP}): " +
          ", ".join(f"{v:.2f}" for v in lap_t[:LAPS_KEEP]))
    mapper = ConeMapper()
    used, drop = Counter(), Counter()
    for (td, cones, lap) in dets:
        if lap >= LAPS_KEEP:
            continue
        if td < t[0] or td > t[-1]:
            drop[lap + 1] += 1
            continue
        mapper.update(cones, pose_at(td, t, x, y, yaw), td, lap)
        used[lap + 1] += 1
    print("deteccoes usadas por volta:     " + str(dict(sorted(used.items()))))
    print("descartadas (fora de [t_0, t_N]): " +
          str({v: drop.get(v, 0) for v in range(1, LAPS_KEEP + 1)}))

    conf = mapper.hits >= mapper.confirm_hits
    r = metric(mapper.pos[conf], mapper.first_lap[conf], gt)
    show(f"refeito com {fonte}", r)


if __name__ == '__main__':
    main()
