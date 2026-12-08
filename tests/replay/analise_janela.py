#!/usr/bin/env python3
"""Analise 3x3 janela 2.5 x 7 m (bag 1) + bag 2. So le arquivos."""
import bisect, json, os, sys
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import compare_v2 as cv, compare_runs as cr, vinculos_v2 as vv

if len(sys.argv) != 2:
    sys.exit('uso: analise_janela.py <saida.json>')
OUT = sys.argv[1]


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

R = os.path.join(ROOT, 'runs')
B1 = '20261107_145701'; B2 = '20261122_100543'
J = '_fsds_cartographer_janela25'
RUNS = {
    '7m-1': f'v2_b_{B1}_20261207_170226', '7m-2': f'v2_b_{B1}_20261207_203439', '7m-3': f'v2_b_{B1}_20261207_210759',
    '25-1': f'v2_b_{B1}_20261207_191406{J}', '25-2': f'v2_b_{B1}_20261207_201758{J}', '25-3': f'v2_b_{B1}_20261207_205119{J}',
    'b2-7m': f'v2_b_{B2}_20261207_174322', 'b2-25': f'v2_b_{B2}_20261207_193046{J}',
}
out = {}
cache = {}
for k, run in RUNS.items():
    p = os.path.join(R, run)
    bag = os.path.join(R, B1 if B1 in run else B2, 'bag')
    if bag not in cache:
        cache[bag] = cv.read_odom_topics(bag)
    odo = cache[bag]
    ev = cr.load_events(p); bounds = cr.lap_boundaries(ev)
    laps = cr.per_lap_stats(ev, bounds)
    med = {n: float(np.median(L['err_map'])) for n, L in laps.items() if L['err_map']}
    evs = [json.loads(l) for l in open(os.path.join(p, 'eventos_v2.jsonl')) if l.strip()]
    E = {e['ev']: e for e in evs}
    t_sw = E['finish_ok']['t_wall']
    # erro no mesmo carimbo, lateral/longitudinal no referencial do GT
    mo = cv.read_map_odom(os.path.join(p, 'v2_tf'))
    ob, gt = odo['/imu/odometry'], odo['/gt/odom']
    st = mo[:, 1]
    ok = (st > max(ob[0, 0], gt[0, 0])) & (st < min(ob[-1, 0], gt[-1, 0]))
    mo, st = mo[ok], st[ok]
    ip = lambda a, c: np.interp(st, a[:, 0], a[:, c])
    ox, oy = ip(ob, 1), ip(ob, 2)
    gx, gy = ip(gt, 1), ip(gt, 2)
    gyaw = np.interp(st, gt[:, 0], np.unwrap(gt[:, 3]))
    c, s = np.cos(mo[:, 4]), np.sin(mo[:, 4])
    ex = mo[:, 2] + c * ox - s * oy - gx
    ey = mo[:, 3] + s * ox + c * oy - gy
    lon = np.cos(gyaw) * ex + np.sin(gyaw) * ey      # + = a frente do GT
    lat = -np.sin(gyaw) * ex + np.cos(gyaw) * ey     # + = a esquerda do GT
    tw = mo[:, 0]
    lapw = np.array([bisect.bisect_right(bounds, t - 1e-9) + 1 for t in tw])
    sel = (lapw >= 4) & (lapw <= 17)
    # ultimo no (L) x GT em t_L
    A = E['anchors']; tL = A['t_L']
    gL = cv.interp_pose(gt, tL)
    eL = float(np.hypot(A['L'][0] - gL[0], A['L'][1] - gL[1]))
    # erro nos ultimos 30 s antes da troca (pose viva, mesmo carimbo) e lap 3
    pre = (tw > t_sw - 30) & (tw < t_sw)
    e_all = np.hypot(ex, ey)
    # vinculos > 3 m e saltos (definicao do vinculos_v2)
    items = vv.parse_logs(p)
    lotes, cur = [], []
    for it in items:
        if it['k'] == 'c': cur.append(it)
        else: lotes.append((it['t'], cur)); cur = []
    n_post = n_gt3 = n_gt1 = n_ok1 = n_lotes = n_salto = n_salto_ruim = 0
    pre_gt3 = 0
    for to, bt in lotes:
        for cc in bt:
            if {cc['nt'], cc['st']} == {0, 1} and cc['t'] > t_sw:
                n_post += 1
                if cc['local']:
                    n_gt3 += cc['d'] > 3; n_gt1 += cc['d'] > 1; n_ok1 += cc['d'] <= 1
            if cc['nt'] == 0 and cc['st'] == 0 and cc['t'] < t_sw and cc['local']:
                pre_gt3 += cc['d'] > 3
        if to < t_sw: continue
        n_lotes += 1
        a = vv.med(tw, e_all, to - 1, to); b = vv.med(tw, e_all, to + 0.2, to + 1.7)
        if a is not None and b is not None and b - a > 1.0:
            n_salto += 1
            n_salto_ruim += any({cc['nt'], cc['st']} == {0, 1} and cc['local'] and cc['d'] > 3 for cc in bt)
    desl = [e for e in evs if e['ev'].startswith('deslocamento_traj0')]
    out[k] = dict(run=run, med=med, lap3_align=laps.get(3, {}).get('align_final'),
                  lap3_ate=laps.get(3, {}).get('ate_final'), eL=eL,
                  pre30=float(np.median(e_all[pre])), lap3_e=float(np.median(e_all[lapw == 3])),
                  lon_med=float(np.median(np.abs(lon[sel]))), lon_p95=float(np.percentile(np.abs(lon[sel]), 95)),
                  lat_med=float(np.median(np.abs(lat[sel]))), lat_p95=float(np.percentile(np.abs(lat[sel]), 95)),
                  lon_sgn=float(np.median(lon[sel])), lat_sgn=float(np.median(lat[sel])),
                  tot_med=float(np.median(e_all[sel])), tot_p95=float(np.percentile(e_all[sel], 95)),
                  n_post=n_post, n_gt3=n_gt3, n_gt1=n_gt1, n_ok1=n_ok1, pre_gt3=pre_gt3,
                  n_lotes=n_lotes, n_salto=n_salto, n_salto_ruim=n_salto_ruim,
                  jumps_lm=sum(L['jumps'] for n, L in laps.items() if 4 <= n <= 17),
                  desl_max=max(e['max_m'] for e in desl), desl_fin=(desl[-1]['media_m'], desl[-1]['max_m']),
                  t_L=tL, A=A['A'], L=A['L'], nlaps=len(bounds))
    print(k, 'ok', file=sys.stderr)
json.dump(out, open(OUT, 'w'), indent=1)
