#!/usr/bin/env python3
"""compare_runs.py -- compara loopMonitor.jsonl de dois runs, volta a volta.

Uso:
  python3 compare_runs.py <pasta_run_original> <pasta_run_replay>

As voltas sao detectadas pela pose de ground truth (campo "gt" dos eventos
slam_status de loopMonitor.jsonl): uma volta termina quando o carro volta a
menos de START_NEAR_M da largada (pose gt do primeiro slam_status do run)
depois de ter se afastado mais de START_FAR_M dela. Como os dois runs partem
do mesmo bag, as voltas coincidem entre original e replay.

Para cada volta, imprime lado a lado (original vs. replay):
  - err_map_m: mediana e p95 (eventos slam_status da volta)
  - err_map_alinhado_m: ultimo valor registrado na volta
  - ate_alinhado_mediana_m: ultimo valor registrado na volta
  - map_odom_jump com dxy > JUMP_M (default 1 m): contagem na volta
  - loop_closure: contagem na volta
"""
import argparse
import json
import math
import os
import sys
from bisect import bisect_right

import numpy as np

START_FAR_M = 50.0
START_NEAR_M = 5.0
JUMP_M = 1.0


def load_events(run_dir):
    path = os.path.join(run_dir, "loopMonitor.jsonl")
    ev = []
    with open(path) as fh:
        for line in fh:
            line = line.strip()
            if not line:
                continue
            try:
                r = json.loads(line)
            except json.JSONDecodeError:
                continue
            if r.get("src") == "loopMonitor":
                ev.append(r)
    ev.sort(key=lambda r: r["t"])
    return ev


def lap_boundaries(ev):
    """t de cada fechamento de volta (retorno a < START_NEAR_M da largada
    apos ter se afastado mais de START_FAR_M), pela pose gt dos slam_status."""
    status = [r for r in ev if r.get("ev") == "slam_status" and r.get("gt")]
    if not status:
        return []
    x0, y0 = status[0]["gt"][0], status[0]["gt"][1]
    away = False
    bounds = []
    for r in status:
        gx, gy = r["gt"][0], r["gt"][1]
        d = math.hypot(gx - x0, gy - y0)
        if not away and d > START_FAR_M:
            away = True
        elif away and d < START_NEAR_M:
            away = False
            bounds.append(r["t"])
    return bounds


def lap_of(t, bounds):
    """1-based: volta 1 = antes do 1o fechamento, volta 2 = entre o 1o e o
    2o, etc. O evento DO fechamento conta para a volta que esta terminando."""
    return bisect_right(bounds, t - 1e-9) + 1


def per_lap_stats(ev, bounds):
    laps = {}

    def L(n):
        return laps.setdefault(n, {"err_map": [], "align_final": None,
                                    "ate_final": None, "jumps": 0, "closures": 0})

    for r in ev:
        n = lap_of(r["t"], bounds)
        ev_name = r.get("ev")
        if ev_name == "slam_status":
            if r.get("err_map_m") is not None:
                L(n)["err_map"].append(r["err_map_m"])
            if r.get("err_map_alinhado_m") is not None:
                L(n)["align_final"] = r["err_map_alinhado_m"]
            if r.get("ate_alinhado_mediana_m") is not None:
                L(n)["ate_final"] = r["ate_alinhado_mediana_m"]
        elif ev_name == "map_odom_jump":
            if (r.get("dxy") or 0) > JUMP_M:
                L(n)["jumps"] += 1
        elif ev_name == "loop_closure":
            L(n)["closures"] += 1
    return laps


def fmt(v, nd=2):
    return "-" if v is None else f"{v:.{nd}f}"


def row(n, laps_a, laps_b):
    a = laps_a.get(n)
    b = laps_b.get(n)

    def side(s):
        if s is None:
            return ["-"] * 6
        err = s["err_map"]
        med = float(np.median(err)) if err else None
        p95 = float(np.percentile(err, 95)) if err else None
        return [fmt(med), fmt(p95), fmt(s["align_final"]), fmt(s["ate_final"]),
                str(s["jumps"]), str(s["closures"])]

    return [str(n)] + side(a) + side(b)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("original_run_dir")
    ap.add_argument("replay_run_dir")
    args = ap.parse_args()

    ev_a = load_events(args.original_run_dir)
    ev_b = load_events(args.replay_run_dir)
    bounds_a = lap_boundaries(ev_a)
    bounds_b = lap_boundaries(ev_b)
    laps_a = per_lap_stats(ev_a, bounds_a)
    laps_b = per_lap_stats(ev_b, bounds_b)

    print(f"original: {args.original_run_dir}  ({len(bounds_a)} voltas fechadas)")
    print(f"replay:   {args.replay_run_dir}  ({len(bounds_b)} voltas fechadas)")
    print()

    cols = ["err_map med", "err_map p95", "err_map_alinhado(fim)",
            "ate_alinhado_med(fim)", "jumps>1m", "closures"]
    header = ["volta"] + [f"orig {c}" for c in cols] + [f"replay {c}" for c in cols]
    widths = [max(len(h), 6) for h in header]
    print("  ".join(h.ljust(w) for h, w in zip(header, widths)))

    n_laps = max(max(laps_a, default=0), max(laps_b, default=0))
    for n in range(1, n_laps + 1):
        r = row(n, laps_a, laps_b)
        print("  ".join(c.ljust(w) for c, w in zip(r, widths)))


if __name__ == "__main__":
    sys.exit(main())
