#!/usr/bin/env python3
"""vinculos_v2.py -- vinculos (loop closures) aceitos pelo Cartographer num run da v2.

Uso:
  python3 vinculos_v2.py <run_v2> [<run_v2> ...] [--bag <pasta_do_bag>] [--lim 3.0] [--salto 1.0]

Le os logs do Cartographer do run (cartographer.log e, no modo a,
cartographer_loc.log; precisa de POSE_GRAPH.constraint_builder.log_matches = true):
  "Node (t, n) ... on submap (t, s) differs by translation D rotation R with score S%"
      -> busca LOCAL (fast_correlative_scan_matcher.linear_search_window, min_score);
         D = quanto o vinculo discorda da pose atual do grafo (m)
  "Node ... on submap ... matches with score S%"
      -> busca GLOBAL (match_full_submap; global_localization_min_score)
  "N computations resulted in M additional constraints" -> fim de um lote; a
      otimizacao roda em seguida.

Para cada run:
1. Depois da troca, por volta (voltas pelo GT, como no compare_runs): vinculos
   entre as trajetorias 1 e 0, quantos da busca global, quantos discordam mais de
   --lim m, e quantos desses estavam num lote que virou SALTO: a mediana do erro
   pm x GT em [+0,2; +1,7] s depois do fim do lote passou a de [-1; 0] s em mais
   de --salto m. (pm = map->odom do v2_tf composto com /imu/odometry do bag.)
2. Perfil dos vinculos > --lim: histograma de D, score e rotacao contra os bons.
3. Voltas 1-3 (trajetoria 0 x 0): maior D dos vinculos corretos (<= --lim) e os
   primeiros vinculos do fim da volta 1 com os submapas 0-2 (fechamento da volta 1).
4. 15 s depois da troca: erro pm x GT e vinculos 1x0 por segundo.

So le arquivos; nao altera nada.
"""
import argparse
import bisect
import json
import os
import re
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import compare_v2 as cv  # noqa: E402
import compare_runs as cr  # noqa: E402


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
RUNS = os.path.join(ROOT, 'runs')
# '[cartographer-5] ' no comeco: log do launch (Fase 6, item 3); sem ele: ros2 run
T_RE = re.compile(r'(?:\[[^\]]+-\d+\] )?\[INFO\] \[([0-9.]+)\]')
CON_RE = re.compile(r'Node \((\d+), (\d+)\) with (\d+) points on submap \((\d+), (\d+)\) '
                    r'(?:differs by translation ([\d.]+) rotation ([\d.]+)|matches) with score ([\d.]+)%')


def parse_logs(run):
    items = []
    for name in ('cartographer.log', 'cartographer_loc.log'):
        path = os.path.join(run, name)
        if not os.path.exists(path):
            continue
        for line in open(path, errors='replace'):
            mt = T_RE.match(line)
            if not mt:
                continue
            t = float(mt.group(1))
            c = CON_RE.search(line)
            if c:
                local = c.group(6) is not None
                items.append(dict(t=t, k='c', nt=int(c[1]), nid=int(c[2]), st=int(c[4]), sid=int(c[5]),
                                  local=local, d=float(c[6]) if local else None,
                                  r=float(c[7]) if local else None, score=float(c[8])))
            elif 'additional constraints' in line:
                items.append(dict(t=t, k='lote'))
    items.sort(key=lambda x: x['t'])
    return items


def err_series(run, bag):
    """(t_parede_chegada, erro pm x GT em m) para cada map->odom do v2_tf."""
    mo = cv.read_map_odom(os.path.join(run, 'v2_tf'))
    odo = cv.read_odom_topics(bag)
    ob, gt = odo['/imu/odometry'], odo['/gt/odom']
    st = mo[:, 1]
    ok = (st > max(ob[0, 0], gt[0, 0])) & (st < min(ob[-1, 0], gt[-1, 0]))
    mo, st = mo[ok], st[ok]

    def interp(arr):
        return (np.interp(st, arr[:, 0], arr[:, 1]), np.interp(st, arr[:, 0], arr[:, 2]),
                np.interp(st, arr[:, 0], np.unwrap(arr[:, 3])))
    ox, oy, _ = interp(ob)
    gx, gy, _ = interp(gt)
    c, s = np.cos(mo[:, 4]), np.sin(mo[:, 4])
    px = mo[:, 2] + c * ox - s * oy
    py = mo[:, 3] + s * ox + c * oy
    return mo[:, 0], np.hypot(px - gx, py - gy)


def med(tw, e, a, b):
    m = e[(tw >= a) & (tw < b)]
    return float(np.median(m)) if len(m) else None


def bag_of(run, bag_arg):
    if bag_arg:
        return bag_arg
    parts = os.path.basename(os.path.normpath(run)).split('_')   # v2_<modo>_<data>_<hora>_<ts>...
    return os.path.join(RUNS, f'{parts[2]}_{parts[3]}', 'bag')


def analyse(run, bag, lim, salto):
    print(f'\n######## {run}\nbag: {bag}')
    ev = cr.load_events(run)
    bounds = cr.lap_boundaries(ev)

    def lap(t):
        return bisect.bisect_right(bounds, t - 1e-9) + 1
    evs = [json.loads(line) for line in open(os.path.join(run, 'eventos_v2.jsonl')) if line.strip()]
    fin = next((e for e in evs if e['ev'] == 'finish_ok'), None)
    if fin is None:
        print('sem finish_ok em eventos_v2.jsonl: a troca nao aconteceu')
        return
    t_sw = fin['t_wall']
    items = parse_logs(run)
    if not any(i['k'] == 'c' for i in items):
        print('nenhum vinculo no log (log_matches desligado?)')
        return
    tw, e = err_series(run, bag)

    lotes, cur = [], []
    for it in items:
        if it['k'] == 'c':
            cur.append(it)
        else:
            lotes.append((it['t'], cur))
            cur = []

    # 1. por volta, depois da troca
    rows, n_lotes, n_saltos = {}, 0, 0
    for to, bt in lotes:
        if to < t_sw:
            continue
        n_lotes += 1
        a, b = med(tw, e, to - 1.0, to), med(tw, e, to + 0.2, to + 1.7)
        pulou = a is not None and b is not None and b - a > salto
        n_saltos += pulou
        ruins_no_lote = 0
        for c in bt:
            if {c['nt'], c['st']} != {0, 1}:
                continue
            L = rows.setdefault(lap(c['t']), dict(n=0, glob=0, ruim=0, ruim_salto=0, lotes_salto=0))
            L['n'] += 1
            if not c['local']:
                L['glob'] += 1
            elif c['d'] > lim:
                L['ruim'] += 1
                ruins_no_lote += 1
                if pulou:
                    L['ruim_salto'] += 1
        if pulou and ruins_no_lote:
            rows.setdefault(lap(to), dict(n=0, glob=0, ruim=0, ruim_salto=0, lotes_salto=0))['lotes_salto'] += 1
    print(f'\n1. troca na volta {lap(t_sw)}; lotes depois da troca: {n_lotes}; '
          f'com salto > {salto} m: {n_saltos}')
    print(f'{"volta":>5} {"vinc 1x0":>9} {"globais":>8} {">" + str(lim) + " m":>7} '
          f'{"em lote c/ salto":>17} {"lotes c/ salto":>15}')
    tot = dict(n=0, glob=0, ruim=0, ruim_salto=0, lotes_salto=0)
    for n in sorted(rows):
        L = rows[n]
        print(f'{n:>5} {L["n"]:>9} {L["glob"]:>8} {L["ruim"]:>7} {L["ruim_salto"]:>17} {L["lotes_salto"]:>15}')
        for k in tot:
            tot[k] += L[k]
    pct = 100.0 * tot['ruim'] / tot['n'] if tot['n'] else 0.0
    print(f'{"total":>5} {tot["n"]:>9} {tot["glob"]:>8} {tot["ruim"]:>7} {tot["ruim_salto"]:>17} '
          f'{tot["lotes_salto"]:>15}   ({pct:.1f}% > {lim} m)')

    # 2. perfil
    post = [c for c in items if c['k'] == 'c' and c['t'] > t_sw and {c['nt'], c['st']} == {0, 1}]
    loc = [c for c in post if c['local']]
    if loc:
        d = np.array([c['d'] for c in loc])
        sc = np.array([c['score'] for c in loc])
        rot = np.array([c['r'] for c in loc])
        bad = d > lim
        print(f'\n2. vinculos 1x0 locais: {len(loc)}; > {lim} m: {bad.sum()} '
              f'(no1->submapa0 {sum(1 for c, x in zip(loc, bad) if x and c["nt"] == 1)}, '
              f'no0->submapa1 {sum(1 for c, x in zip(loc, bad) if x and c["nt"] == 0)})')
        edges = [lim, 3.5, 4, 4.5, 5, 6, 7, 8, 10, 15]
        print(f'   histograma D > {lim} m, bordas {edges}: {np.histogram(d[bad], bins=edges)[0].tolist()}')
        edges = [0, 0.25, 0.5, 1, 1.5, 2, 2.5, lim]
        print(f'   histograma D <= {lim} m, bordas {edges}: {np.histogram(d[~bad], bins=edges)[0].tolist()}')
        if bad.any() and (~bad).any():
            print(f'   score medio > {lim} m {sc[bad].mean():.1f}% / <= {lim} m {sc[~bad].mean():.1f}%; '
                  f'rotacao media {rot[bad].mean():.3f} / {rot[~bad].mean():.3f} rad')
    glob = [c for c in post if not c['local']]
    print(f'   globais: {[(round(c["t"] - t_sw, 1), "no%d->sub%d" % (c["nt"], c["st"]), c["score"]) for c in glob]}')

    # 3. voltas 1-3
    pre = [c for c in items if c['k'] == 'c' and c['t'] < t_sw and c['nt'] == 0 and c['st'] == 0 and c['local']]
    print(f'\n3. voltas 1-3 (trajetoria 0 x 0, busca local):')
    for n in (1, 2, 3):
        dd = [c for c in pre if lap(c['t']) == n]
        good = sorted((c for c in dd if c['d'] <= lim), key=lambda c: -c['d'])
        print(f'   volta {n}: {len(dd)} vinculos, {len(dd) - len(good)} > {lim} m; maiores corretos: '
              f'{[(c["d"], "no%d->sub%d" % (c["nid"], c["sid"])) for c in good[:3]]}')
    if bounds:
        first = [c for c in pre if c['sid'] <= 2 and lap(c['t']) <= 2 and c['t'] > bounds[0] - 10][:8]
        print(f'   fechamento da volta 1 (1os vinculos com submapas 0-2): '
              f'{[(round(c["t"] - bounds[0], 1), "no%d->sub%d" % (c["nid"], c["sid"]), c["d"]) for c in first]}')
        m = med(tw, e, bounds[0] - 3, bounds[0])
        print(f'   erro pm x GT nos 3 s antes do 1o cruzamento: {cv.f(m)} m')

    # 4. logo depois da troca
    print('\n4. 15 s depois da troca (t+ em relogio de parede desde o finish):')
    for k in range(15):
        m = med(tw, e, t_sw + k, t_sw + k + 1)
        win = [c for c in post if t_sw + k <= c['t'] < t_sw + k + 1 and c['local']]
        print(f'   t+{k:2d}  erro {cv.f(m)} m  vinculos 1x0: {len(win)}, '
              f'D > 1 m: {[c["d"] for c in win if c["d"] > 1]}')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('runs', nargs='+')
    ap.add_argument('--bag', help='pasta do bag (padrao: runs/<run_id>/bag, pelo nome do run)')
    ap.add_argument('--lim', type=float, default=3.0, help='D acima disto conta como vinculo ruim (m)')
    ap.add_argument('--salto', type=float, default=1.0, help='aumento da mediana do erro que conta como salto (m)')
    a = ap.parse_args()
    for run in a.runs:
        analyse(os.path.abspath(run), bag_of(run, a.bag), a.lim, a.salto)


if __name__ == '__main__':
    main()
