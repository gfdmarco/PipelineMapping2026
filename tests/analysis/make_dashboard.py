#!/usr/bin/env python3
"""make_dashboard.py -- gera o dashboard HTML a partir do summary.json.

  python3 analyze_runs.py <runs> -o <saida>
  python3 make_dashboard.py <saida>/summary.json -o <saida>/dashboard.html \
          [--compare <outro>/summary.json --compare-label "sem stamp"] [--notes notes.json]

Funciona igual para corridas do simulador 2D e do FSDS (o que nao existir
nos dados simplesmente nao aparece). Abra o HTML em qualquer navegador.
"""
import argparse
import json
import os

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))


def mean(v):
    v = [x for x in v if x is not None]
    return float(np.mean(v)) if v else None


def build(summary, compare=None, compare_label=None, notes=None):
    agg = {k: v for k, v in summary["aggregate"]["by_slam"].items() if k != "_todos"}
    if not agg:
        agg = summary["aggregate"]["by_slam"]
    runs = summary["runs"]
    modes = list(agg.keys())

    lap_sep = {}
    for m in modes:
        rs = [r for r in runs if (r.get("slam") or "?") == m]
        L1 = [l for r in rs for l in r["laps"] if l["lap"] == 1]
        L2 = [l for r in rs for l in r["laps"] if l["lap"] >= 2 and l["frames"] > 20]
        lap_sep[m] = {k: {"v1": mean([l.get(k) for l in L1]), "v2p": mean([l.get(k) for l in L2])}
                      for k in ("lap_time", "v_mean", "v_max", "off_max", "doo", "cones_per_frame",
                                "no_path_frac", "plan_ms_mean", "steer_rate", "err_map_mean",
                                "err_odom_mean", "xtrack_mean", "frac_global")}

    noise = []
    if any(r.get("noise_level") is not None for r in runs):
        for m in modes:
            for lo, hi, name in ((0, .33, "baixo"), (.33, .66, "médio"), (.66, 1.01, "alto")):
                rs = [r for r in runs if (r.get("slam") or "?") == m and r.get("noise_level") is not None
                      and lo <= r["noise_level"] < hi and r.get("map_lap1") and "rmse_m" in r["map_lap1"]]
                if rs:
                    noise.append({"mode": m, "bin": name, "n": len(rs),
                                  "rmse": mean([r["map_lap1"]["rmse_m"] for r in rs]),
                                  "precision": mean([r["map_lap1"]["precision"] for r in rs]),
                                  "ghosts": mean([r["map_lap1"]["ghosts"] for r in rs]),
                                  "completed": sum(r["result"] == "completed" for r in rs),
                                  "doo": mean([r["doo_total"] for r in rs])})

    comp = None
    if compare:
        cr = {r["run"]: r for r in compare["runs"]}
        comp = {"label": compare_label or "comparação", "modes": {}}
        for m in modes:
            a = [r for r in runs if (r.get("slam") or "?") == m and r["run"] in cr]
            if not a:
                continue
            b = [cr[r["run"]] for r in a]
            g = lambda rs, k: mean([(r.get(k) or {}).get("rmse_m") for r in rs])
            comp["modes"][m] = {"n": len(a), "a_map1": g(a, "map_lap1"), "b_map1": g(b, "map_lap1"),
                                "a_mapL": g(a, "map_last"), "b_mapL": g(b, "map_last"),
                                "a_doo": mean([r["doo_total"] for r in a]),
                                "b_doo": mean([r["doo_total"] for r in b])}

    table = []
    for r in runs:
        m1, mL = r.get("map_lap1") or {}, r.get("map_last") or {}
        lt = r.get("gt_lap_times") or r.get("lap_times") or []
        table.append({"run": r["run"], "slam": r.get("slam") or "?", "noise": r.get("noise_level"),
                      "result": r["result"], "laps": r["gt_laps"], "det": r["det_laps"],
                      "doo": r["doo_total"], "switch": r.get("mode_switch_attempts"),
                      "fb": r.get("n_track_fallback"), "lc": r.get("n_loop_closures"),
                      "p1": m1.get("precision"), "rmse1": m1.get("rmse_m"), "rmseL": mL.get("rmse_m"),
                      "t1": lt[0] if lt else None, "best": min(lt[1:]) if len(lt) > 1 else None})

    checks = [{k: r.get(k) for k in ("run", "lidar_check", "imu_check", "perception_stats",
                                     "slam_has_map_tf_frac", "tf_missing", "cones_stale",
                                     "color_map_suspect")}
              for r in runs if r.get("source") == "fsds"]

    return {"modes": modes, "agg": agg, "lap_sep": lap_sep, "noise": noise, "compare": comp,
            "table": table, "examples": summary.get("examples", {}), "notes": notes or {},
            "n_runs": len(runs), "source": runs[0].get("source") if runs else "?", "fsds_checks": checks}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("summary")
    ap.add_argument("-o", "--out", default=None)
    ap.add_argument("--compare")
    ap.add_argument("--compare-label")
    ap.add_argument("--notes")
    a = ap.parse_args()
    S = json.load(open(a.summary))
    C = json.load(open(a.compare)) if a.compare else None
    N = json.load(open(a.notes)) if a.notes else None
    data = build(S, C, a.compare_label, N)
    tpl = open(os.path.join(HERE, "dashboard_template.html")).read()
    html = tpl.replace("__DATA__", json.dumps(data, separators=(",", ":")).replace("</", "<\\/"))
    out = a.out or os.path.join(os.path.dirname(a.summary), "dashboard.html")
    os.makedirs(os.path.dirname(os.path.abspath(out)), exist_ok=True)
    open(out, "w").write(html)
    print(f"dashboard: {out} ({len(html)/1e6:.1f} MB)")


if __name__ == "__main__":
    main()
