#!/usr/bin/env python3
"""compare_v2.py -- mede um rodar_replay_localizacao.sh (A10 v2) e compara com a Fase B da v1.

Uso:
  python3 compare_v2.py <run_v2> <fase_b_v1> <pasta_do_bag>

1. Voltas 4-17: err_map mediana e p95 (loopMonitor.jsonl, voltas pelo GT via
   compare_runs.py), v2 contra a Fase B da v1 (deslocada +3 voltas, como no
   compare_fase_b.py). FALHA so quando a mediana da v2 PIORA mais de TOL_M
   (delta > +TOL_M); se melhora mais de TOL_M, a volta aparece como "melhor"
   e passa. ALERTA (so aviso) quando o p95 da v2 piora mais de TOL_M.
2. Troca: maior buraco entre map->odom consecutivos (gravados em <run_v2>/v2_tf,
   carimbo sim e chegada em relogio de parede), tempo do finish ao 1o map->odom
   novo, salto do map->odom, e erro de pm = map->odom o odom->base_link
   (/imu/odometry do bag) contra o /gt/odom do bag antes e depois da troca.
3. Requisito 1: cruzamentos detectados pela pose do Cartographer
   (eventos_v2.jsonl) contra os cruzamentos pelo GT do bag.
4. Taxa de giro em t_C, diferenca odom_2d x TF na propagacao, estabilidade das
   poses (modo a) e deslocamento dos nos da trajetoria 0 depois da troca.
"""
import argparse
import json
import math
import os
import sys

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from nav_msgs.msg import Odometry
from tf2_msgs.msg import TFMessage

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))   # compare_runs.py, mesma pasta
import compare_runs as cr  # noqa: E402

TOL_M = 0.5
LAP_OFFSET_V1 = 3
LAPS = range(4, 18)
WIN_S = 5.0


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def yaw_q(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def comp2(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], wrap(a[2] + b[2]))


def f(v, nd=2):
    return '-' if v is None else f"{v:.{nd}f}"


def open_reader(uri, topics):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=uri, storage_id='sqlite3'),
           rosbag2_py.ConverterOptions('', ''))
    r.set_filter(rosbag2_py.StorageFilter(topics=topics))
    return r


def read_odom_topics(bag_dir):
    out = {'/imu/odometry': [], '/gt/odom': []}
    r = open_reader(bag_dir, list(out))
    while r.has_next():
        topic, data, _ = r.read_next()
        m = deserialize_message(data, Odometry)
        p = m.pose.pose
        out[topic].append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9,
                           p.position.x, p.position.y, yaw_q(p.orientation)))
    return {k: np.array(sorted(v)) for k, v in out.items()}


def read_map_odom(tf_bag):
    rows = []   # (recv_wall_s, stamp_s, x, y, yaw)
    r = open_reader(tf_bag, ['/tf'])
    while r.has_next():
        _topic, data, t_recv = r.read_next()
        m = deserialize_message(data, TFMessage)
        for tr in m.transforms:
            if tr.header.frame_id == 'map' and tr.child_frame_id == 'odom':
                t = tr.transform
                rows.append((t_recv * 1e-9, tr.header.stamp.sec + tr.header.stamp.nanosec * 1e-9,
                             t.translation.x, t.translation.y, yaw_q(t.rotation)))
    rows.sort()
    return np.array(rows)


def interp_pose(arr, t):
    """arr: colunas (t, x, y, yaw) ordenadas por t. None fora do intervalo."""
    if len(arr) < 2 or t < arr[0, 0] or t > arr[-1, 0]:
        return None
    yaw = np.unwrap(arr[:, 3])
    return (float(np.interp(t, arr[:, 0], arr[:, 1])), float(np.interp(t, arr[:, 0], arr[:, 2])),
            wrap(float(np.interp(t, arr[:, 0], yaw))))


def gt_crossings(gt):
    x0, y0 = gt[0, 1], gt[0, 2]
    away, out = False, []
    for t, x, y, _ in gt:
        d = math.hypot(x - x0, y - y0)
        if not away and d > cr.START_FAR_M:
            away = True
        elif away and d < cr.START_NEAR_M:
            away = False
            out.append(t)
    return out


def load_eventos(run_dir):
    ev = []
    with open(os.path.join(run_dir, 'eventos_v2.jsonl')) as fh:
        for line in fh:
            line = line.strip()
            if line:
                try:
                    ev.append(json.loads(line))
                except json.JSONDecodeError:
                    pass
    return ev


def first(ev, name):
    return next((e for e in ev if e['ev'] == name), None)


# ---------------------------------------------------------------- 1. voltas
def laps_section(run_v2, fase_b):
    ev_v2, ev_v1 = cr.load_events(run_v2), cr.load_events(fase_b)
    laps_v2 = cr.per_lap_stats(ev_v2, cr.lap_boundaries(ev_v2))
    laps_v1 = {n + LAP_OFFSET_V1: v
               for n, v in cr.per_lap_stats(ev_v1, cr.lap_boundaries(ev_v1)).items()}

    def mp(s):
        if s is None or not s['err_map']:
            return None, None
        e = s['err_map']
        return float(np.median(e)), float(np.percentile(e, 95))

    print("== 1. Voltas 4-17: err_map (m), v2 x Fase B da v1 ==")
    print(f"{'volta':>5} {'v1 med':>7} {'v2 med':>7} {'d med':>7} {'v1 p95':>7} {'v2 p95':>7} "
          f"{'d p95':>7} {'v2 jumps>1m':>11}  status")
    ok_all, alerts = True, []
    for n in LAPS:
        m1, p1 = mp(laps_v1.get(n))
        m2, p2 = mp(laps_v2.get(n))
        dm = None if m1 is None or m2 is None else m2 - m1
        dp = None if p1 is None or p2 is None else p2 - p1
        status = []
        if dm is None:
            status.append('SEM DADOS')
            ok_all = False
        elif dm > TOL_M:
            status.append('FALHA')
            ok_all = False
        elif dm < -TOL_M:
            status.append('melhor')
        else:
            status.append('ok')
        if dp is not None and dp > TOL_M:
            status.append('ALERTA p95')
            alerts.append(n)
        jumps = laps_v2.get(n, {}).get('jumps', '-')
        print(f"{n:>5} {f(m1):>7} {f(m2):>7} {f(dm):>7} {f(p1):>7} {f(p2):>7} {f(dp):>7} "
              f"{jumps!s:>11}  {' '.join(status)}")
    print(f"RESULTADO voltas 4-17: {'PASSA' if ok_all else 'FALHA'} (reprova se a mediana piorar mais de {TOL_M} m)")
    if alerts:
        print(f"ALERTA: p95 piorou mais de {TOL_M} m contra a v1 nas voltas {alerts}")
    print()
    return ok_all


# ---------------------------------------------------------------- 2. troca
def switch_section(run_v2, ev, odo):
    print("== 2. Troca ==")
    fechada, finish, aberta = first(ev, 'porta_fechada'), first(ev, 'finish_ok'), first(ev, 'porta_aberta')
    if not (fechada and finish and aberta):
        print("eventos da troca incompletos em eventos_v2.jsonl -- a troca nao terminou")
        return
    tf_bag = os.path.join(run_v2, 'v2_tf')
    mo = read_map_odom(tf_bag)
    if len(mo) < 2:
        print(f"sem map->odom em {tf_bag}")
        return
    recv = mo[:, 0]
    gaps = np.diff(recv)
    cand = np.where((recv[1:] > finish['t_wall']) & (recv[:-1] > fechada['t_wall'] - 1.0)
                    & (recv[1:] < aberta['t_wall'] + 30.0))[0]
    if len(cand) == 0:
        print("nenhum map->odom recebido depois do finish -- a trajetoria 1 nunca publicou")
        return
    i = cand[np.argmax(gaps[cand])]
    prev, nxt = mo[i], mo[i + 1]
    print(f"tempo sem map->odom (parede, chegada):      {nxt[0] - prev[0]:.3f} s")
    print(f"tempo sem map->odom (sim, carimbo):         {nxt[1] - prev[1]:.3f} s")
    print(f"finish_ok -> 1o map->odom novo (parede):    {nxt[0] - finish['t_wall']:.3f} s")
    print(f"porta fechada -> porta aberta (parede):     {aberta['t_wall'] - fechada['t_wall']:.3f} s")
    rs = [e for e in ev if e['ev'] in ('write_state_ok', 'reiniciado', 'no_novo_pronto', 'start_ok')]
    for e in rs:
        print(f"   {e['ev']:<16} +{e['t_wall'] - fechada['t_wall']:.3f} s")
    dxy = math.hypot(nxt[2] - prev[2], nxt[3] - prev[3])
    dyaw = math.degrees(abs(wrap(nxt[4] - prev[4])))
    print(f"salto do map->odom (ultimo traj0 -> 1o traj1): {dxy:.3f} m, {dyaw:.2f} graus")

    ob, gt = odo['/imu/odometry'], odo['/gt/odom']
    t_prev, t_next = prev[1], nxt[1]
    by_stamp = mo[np.argsort(mo[:, 1])][:, 1:]
    before = by_stamp[by_stamp[:, 0] <= t_prev]
    after = by_stamp[by_stamp[:, 0] >= t_next]

    def err_at(t, side):
        m = interp_pose(side, t)
        o = interp_pose(ob, t)
        g = interp_pose(gt, t)
        if m is None or o is None or g is None:
            return None
        pm = comp2(m, o)
        return math.hypot(pm[0] - g[0], pm[1] - g[1])

    tg = gt[:, 0]
    pre = [e for t in tg[(tg >= t_prev - WIN_S) & (tg <= t_prev)] if (e := err_at(t, before)) is not None]
    post = [e for t in tg[(tg >= t_next) & (tg <= t_next + WIN_S)] if (e := err_at(t, after)) is not None]
    print(f"erro pm x gt, ultimo antes da troca:        {f(pre[-1] if pre else None, 3)} m")
    print(f"erro pm x gt, primeiro depois da troca:     {f(post[0] if post else None, 3)} m")
    print(f"erro pm x gt, mediana [-{WIN_S:.0f}, 0] s:         {f(float(np.median(pre)) if pre else None, 3)} m")
    print(f"erro pm x gt, mediana [0, +{WIN_S:.0f}] s:         {f(float(np.median(post)) if post else None, 3)} m")
    print()


# ---------------------------------------------------------------- 3/4.
def crossings_section(ev, odo):
    print("== 3. Cruzamentos: Cartographer (decisao) x GT (so medida) ==")
    gt = odo['/gt/odom']
    cg = gt_crossings(gt)
    cc = [e for e in ev if e['ev'] == 'cruzamento']
    for e in cc:
        n = e['n']
        if n - 1 >= len(cg):
            print(f"  cruzamento {n}: sem correspondente no GT")
            continue
        tc, tgt = e['tf_stamp'], cg[n - 1]
        a, b = interp_pose(gt, tc), interp_pose(gt, tgt)
        dm = None if a is None or b is None else math.hypot(a[0] - b[0], a[1] - b[1])
        print(f"  cruzamento {n}: Cartographer t={tc:.2f}  GT t={tgt:.2f}  dt={tc - tgt:+.2f} s  "
              f"dist={f(dm)} m")
    print()


def details_section(ev):
    print("== 4. Detalhes da troca ==")
    g = first(ev, 'gatilho_troca')
    if g:
        print(f"gatilho: reta={g.get('reta')}  taxa={f(g.get('taxa_deg_s'))} graus/s  "
              f"{f(g.get('dist_m'), 1)} m e {f(g.get('s_apos_cruzamento'))} s depois do 3o cruzamento")
    p = first(ev, 'pose_propagada')
    if p:
        print(f"t_C - t_L = {f(p.get('dt_C_menos_L_s'), 3)} s; taxa de giro em t_C = "
              f"{f(p.get('taxa_giro_tC_deg_s'))} graus/s")
        if 'dif_fontes_desejada_m' in p:
            print(f"odom_2d x TF odom->base_link: pose desejada difere {p['dif_fontes_desejada_m']:.3f} m / "
                  f"{p['dif_fontes_desejada_deg']:.3f} graus; deslocamento relativo "
                  f"{p['dif_fontes_rel_m']:.3f} m / {p['dif_fontes_rel_deg']:.3f} graus")
        else:
            print(f"odom_2d x TF: lookup da TF falhou ({p.get('dif_fontes_erro')})")
    c = first(ev, 'nuvem_C')
    if c:
        print(f"nuvem C: t_C - ultimo carimbo repassado = {f(c.get('t_C_menos_ultimo_repassado_ms'), 1)} ms; "
              f"nuvens retidas anteriores a C descartadas: {c.get('nuvens_anteriores_descartadas')}")
    s = first(ev, 'espera_otimizacao')
    if s:
        print(f"[modo a] espera da otimizacao antes do write_state: {s['resultado']} em "
              f"{f(s.get('espera_s'))} s ({s['consultas']} consultas, mudou apos "
              f"{f(s.get('mudou_apos_s'))} s); L moveu {f(s.get('L_moveu_m'), 4)} m; nos moveram "
              f"media {f(s.get('nos_moveram_media_m'), 4)} / max {f(s.get('nos_moveram_max_m'), 4)} m")
    a = first(ev, 'porta_aberta')
    if a:
        print(f"mensagens publicadas em ordem ao reabrir a porta: {a.get('publicadas_em_ordem')}; "
              f"descartadas por carimbo repetido: {a.get('descartadas_carimbo_repetido')}")
    ds = [e for e in ev if e['ev'] in ('deslocamento_traj0', 'deslocamento_traj0_final')]
    if ds:
        t0 = a['t_sim'] if a else ds[0]['t_sim']
        print("deslocamento dos nos da trajetoria 0 desde a troca (media / max, m):")
        for e in ds:
            tag = ' (final)' if e['ev'].endswith('final') else ''
            print(f"   +{e['t_sim'] - t0:7.1f} s  {f(e.get('media_m'), 3)} / {f(e.get('max_m'), 3)}  "
                  f"n={e.get('n')}{tag}")
    else:
        print("sem medidas de deslocamento da trajetoria 0")
    print()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('run_v2')
    ap.add_argument('fase_b_v1')
    ap.add_argument('bag_dir')
    args = ap.parse_args()

    print(f"v2:        {args.run_v2}")
    print(f"v1 Fase B: {args.fase_b_v1}")
    print(f"bag:       {args.bag_dir}\n")
    ev = load_eventos(args.run_v2)
    err = first(ev, 'erro')
    if err:
        print(f"ATENCAO: a troca registrou erro: {err.get('mensagem')}\n")
    odo = read_odom_topics(args.bag_dir)
    ok = laps_section(args.run_v2, args.fase_b_v1)
    switch_section(args.run_v2, ev, odo)
    crossings_section(ev, odo)
    details_section(ev)
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
