#!/usr/bin/env python3
"""analyze_runs.py -- transforma a telemetria JSONL em metricas + dashboard.

Funciona com os DOIS tipos de corrida:
  * simulador 2D: <run>/carNode.jsonl + <run>/sim2d.jsonl
  * FSDS:         <run>/carNode.jsonl + fsdsBridge.jsonl + loopMonitor.jsonl

Uso:
  python3 analyze_runs.py <pasta_de_um_run | pasta_com_varios_runs> [-o saida]
Gera:
  <saida>/summary.json   metricas por corrida + agregados (o dashboard le isso)
  <saida>/runs.csv       uma linha por corrida
  e imprime um resumo no terminal.

Metricas (todas comparadas com o ground truth quando existe):
  fechamento de volta (atraso vs cruzamento real, falsos/perdidos),
  troca EXPLORE->TRACK (volta, tentativas, motivo das falhas),
  mapa de cones (precisao, recall, RMSE, cor errada, duplicados) no fim
  da volta 1 e no fim da corrida, erro de pose SLAM e odometria por volta,
  trajetoria global vs pista real, tempos de volta, cones derrubados (DOO),
  saidas de pista, erro lateral, desempenho do planner (ms, midpoints,
  frames sem rota), percepcao (cones/frame), loop closures.
"""
import argparse
import csv
import json
import math
import os
import sys
from collections import defaultdict

import numpy as np

MATCH_DIST = 1.0      # m: cone do mapa a menos disso de um cone real = acerto


# ------------------------------------------------------------------ leitura
def load_events(run_dir):
    ev = defaultdict(list)
    for fn in sorted(os.listdir(run_dir)):
        if not fn.endswith(".jsonl"):
            continue
        with open(os.path.join(run_dir, fn)) as fh:
            for line in fh:
                line = line.strip()
                if not line:
                    continue
                try:
                    r = json.loads(line)
                except json.JSONDecodeError:
                    continue            # linha cortada (processo morto no meio)
                ev[r.get("ev")].append(r)
    return ev


def find_runs(root):
    if os.path.isfile(os.path.join(root, "carNode.jsonl")):
        return [root]
    out = []
    for d in sorted(os.listdir(root)):
        p = os.path.join(root, d)
        if os.path.isfile(os.path.join(p, "carNode.jsonl")):
            out.append(p)
    return out


# ------------------------------------------------------------------ helpers
def stats(a):
    a = np.asarray([x for x in a if x is not None and np.isfinite(x)], dtype=float)
    if not len(a):
        return None
    return {"mean": float(a.mean()), "p50": float(np.median(a)), "p95": float(np.percentile(a, 95)),
            "max": float(a.max()), "min": float(a.min()), "n": int(len(a))}


def r3(x):
    if isinstance(x, float):
        return round(x, 3) if math.isfinite(x) else None
    if isinstance(x, dict):
        return {k: r3(v) for k, v in x.items()}
    if isinstance(x, list):
        return [r3(v) for v in x]
    return x


def map_quality(map_cones, gt_cones):
    """map_cones: [[x,y,cls,hits,purity,lap],...]; gt_cones: [[x,y,cls,...],...]"""
    if not map_cones or gt_cones is None or not len(gt_cones):
        return None
    m = np.array([c[:4] for c in map_cones], dtype=float)
    m = m[m[:, 3] >= 3]                       # so confirmados (o que o planner usa)
    g = np.asarray(gt_cones, dtype=float)[:, :3]
    if not len(m):
        return {"n_map": 0}
    d = np.hypot(m[:, None, 0] - g[None, :, 0], m[:, None, 1] - g[None, :, 1])
    nn = d.argmin(axis=1)
    nd = d[np.arange(len(m)), nn]
    ok = nd < MATCH_DIST
    matched_gt = nn[ok]
    uniq, cnt = np.unique(matched_gt, return_counts=True)
    by = g[:, 2] >= 0
    gt_seen = np.zeros(len(g), dtype=bool); gt_seen[uniq] = True
    color_ok = (m[ok, 2] == g[matched_gt, 2]) | ((m[ok, 2] >= 2) & (g[matched_gt, 2] >= 2))
    # cor trocada no geral (mapeamento de cor do referee invertido?)
    swapped = ((m[ok, 2] == 0) & (g[matched_gt, 2] == 1)) | ((m[ok, 2] == 1) & (g[matched_gt, 2] == 0))
    return {
        "n_map": int(len(m)), "n_gt": int(by.sum()),
        "precision": float(ok.mean()),
        "recall": float(gt_seen[by].mean()),
        "rmse_m": float(np.sqrt(np.mean(nd[ok] ** 2))) if ok.any() else None,
        "p95_err_m": float(np.percentile(nd[ok], 95)) if ok.any() else None,
        "ghosts": int((~ok).sum()),
        "duplicates": int((cnt > 1).sum()),
        "color_acc": float(color_ok.mean()) if ok.any() else None,
        "color_swapped_frac": float(swapped.mean()) if ok.any() else None,
    }


def traj_vs_track(pts, center, width):
    if pts is None or center is None or not len(pts):
        return None
    p, c = np.asarray(pts, float), np.asarray(center, float)
    d = np.hypot(p[:, None, 0] - c[None, :, 0], p[:, None, 1] - c[None, :, 1]).min(axis=1)
    safe = width / 2 - 0.5 - 0.15    # meia largura - meia largura do carro - raio do cone
    return {"max_dev_m": float(d.max()), "mean_dev_m": float(d.mean()),
            "frac_unsafe": float((d > safe).mean())}


# ------------------------------------------------------------------ por corrida
def analyze_run(run_dir):
    ev = load_events(run_dir)
    R = {"run": os.path.basename(run_dir.rstrip("/")), "dir": run_dir}
    rs = (ev.get("run_start") or [{}])
    cfg = next((r for r in rs if r.get("src") == "carNode"), rs[0])
    R["source"] = "sim2d" if ev.get("gt") else ("fsds" if ev.get("odom") else "desconhecido")
    R["slam"] = cfg.get("slam", "cartographer" if R["source"] == "fsds" else None)
    R["noise_level"] = cfg.get("noise_level")

    frames = [f for f in ev.get("frame", []) if f.get("src") == "carNode"]
    t0 = frames[0]["t"] if frames else 0.0

    # ---- ground truth
    gt_track = (ev.get("gt_track") or [None])[0]
    gt_cones = np.asarray(gt_track["cones"], float) if gt_track else None
    center = np.asarray(gt_track["center"], float) if gt_track and gt_track.get("center") else None
    width = gt_track.get("width") if gt_track else None
    if gt_cones is not None and center is None and len(gt_cones):
        center = _center_from_cones(gt_cones)
        width = width or 3.5

    # ---- fim
    ends = {r.get("src"): r for r in ev.get("run_end", [])}
    sim_end = ends.get("sim2d", {})
    R["result"] = sim_end.get("result", "fsds_manual" if R["source"] == "fsds" else "?")

    # ---- voltas
    laps = [e for e in ev.get("lap_closed", [])]
    gt_laps = ev.get("gt_lap", [])
    if not gt_laps and ev.get("referee"):           # FSDS: o referee conta voltas
        last = 0
        for r in ev["referee"]:
            if r.get("laps", 0) > last:
                gt_laps.append({"t": r["t"], "lap": int(r["laps"])})
                last = r["laps"]
    R["det_laps"] = len(laps)
    R["gt_laps"] = len(gt_laps)
    R["lap_times"] = [round(e["lap_time"], 2) for e in laps]
    R["gt_lap_times"] = [round(e["lap_time"], 2) for e in gt_laps if "lap_time" in e]
    # atraso da deteccao: lap_closed vs cruzamento real mais proximo
    delays = []
    for e in laps:
        if gt_laps:
            j = int(np.argmin([abs(g["t"] - e["t"]) for g in gt_laps]))
            delays.append(e["t"] - gt_laps[j]["t"])
    R["lap_detect_delay_s"] = stats(delays)
    R["false_laps"] = int(sum(1 for d in delays if abs(d) > 10.0))
    R["missed_laps"] = max(0, R["gt_laps"] - R["det_laps"] - (1 if R["gt_laps"] else 0))

    # ---- troca de modo
    ms = ev.get("mode_switch", [])
    R["mode_switch_lap"] = ms[0]["lap"] if ms else None
    R["mode_switch_t"] = (ms[0]["t"] - t0) if ms else None
    R["mode_switch_attempts"] = ms[0]["attempt"] if ms else None
    fails = ev.get("traj_build_fail", [])
    R["build_fail_reasons"] = sorted({f.get("fail", "?") for f in fails})
    R["n_build_fail"] = len(fails)
    builds = ev.get("traj_build", [])
    R["builds"] = [{k: b.get(k) for k in ("reason", "aggr", "cones", "midpoints", "gap_fechamento_m",
                                          "length_m", "v_max", "v_min", "kappa_max", "offset_max_m",
                                          "build_ms")} for b in builds]
    R["n_track_fallback"] = len(ev.get("track_fallback", []))

    # ---- mapa
    snaps = ev.get("map_snapshot", [])
    snap1 = next((s for s in snaps if s["lap"] == 1), None)
    R["map_lap1"] = map_quality(snap1["cones"], gt_cones) if snap1 else None
    R["map_last"] = map_quality(snaps[-1]["cones"], gt_cones) if snaps else None
    R["color_map_suspect"] = bool(R["map_lap1"] and (R["map_lap1"].get("color_swapped_frac") or 0) > 0.5)

    # ---- trajetoria global vs pista
    tsnaps = ev.get("traj_snapshot", [])
    R["traj_first"] = traj_vs_track(tsnaps[0]["pts"], center, width) if tsnaps and width else None
    R["traj_last"] = traj_vs_track(tsnaps[-1]["pts"], center, width) if tsnaps and width else None

    # ---- erro de pose por volta
    gts = ev.get("gt") or []
    if not gts and ev.get("odom"):
        gts = _fsds_pose_series(ev, frames)
    per_lap = defaultdict(lambda: {"err_map": [], "err_odom": [], "off": [], "v": []})
    for g in gts:
        L = g.get("lap", 1)
        if g.get("pm") and g.get("gt"):
            per_lap[L]["err_map"].append(math.hypot(g["pm"][0] - g["gt"][0], g["pm"][1] - g["gt"][1]))
        if g.get("od") and g.get("gt"):
            per_lap[L]["err_odom"].append(math.hypot(g["od"][0] - g["gt"][0], g["od"][1] - g["gt"][1]))
        if g.get("off") is not None:
            per_lap[L]["off"].append(g["off"])
        if g.get("v") is not None:
            per_lap[L]["v"].append(g["v"])

    # ---- frames do pipeline por volta
    fl = defaultdict(list)
    for f in frames:
        fl[f.get("lap", 1)].append(f)
    hits = ev.get("cone_hit", [])
    doo_by_lap = defaultdict(int)
    for h in hits:
        doo_by_lap[h.get("lap", 1)] += 1
    if not hits and ev.get("referee"):
        R["doo_total"] = int(ev["referee"][-1].get("doo", 0))
    else:
        R["doo_total"] = int(sum(doo_by_lap.values()))

    lap_rows = []
    for L in sorted(set(fl) | set(per_lap)):
        F = fl.get(L, [])
        P = per_lap.get(L, {"err_map": [], "err_odom": [], "off": [], "v": []})
        mode = F[len(F) // 2]["mode"] if F else None
        row = {
            "lap": L, "mode": mode, "frames": len(F),
            "lap_time": R["gt_lap_times"][L - 1] if L - 1 < len(R["gt_lap_times"]) else None,
            "err_map_mean": _m(P["err_map"]), "err_map_max": _mx(P["err_map"]),
            "err_odom_mean": _m(P["err_odom"]), "err_odom_max": _mx(P["err_odom"]),
            "off_mean": _m(P["off"]), "off_max": _mx(P["off"]),
            "v_mean": _m(P["v"]), "v_max": _mx(P["v"]),
            "doo": doo_by_lap.get(L, 0),
            "cones_per_frame": _m([f["n"] for f in F]),
            "no_path_frac": _m([1.0 if f.get("no_path") else 0.0 for f in F]),
            "plan_ms_mean": _m([f["plan_ms"] for f in F]),
            "plan_ms_p95": _p(([f["plan_ms"] for f in F]), 95),
            "map_ms_mean": _m([f.get("map_ms") for f in F]),
            "n_mid_mean": _m([f["n_mid"] for f in F if f.get("n_mid") is not None]),
            "frac_global": _m([1.0 if f.get("src_path") == "global" else 0.0 for f in F]),
            "xtrack_mean": _m([f["xtrack"] for f in F if f.get("xtrack") is not None]),
            "steer_abs_mean": _m([abs(f["steer"]) for f in F]),
            "steer_rate": _m(np.abs(np.diff([f["steer"] for f in F])).tolist()) if len(F) > 2 else None,
            "map_confirmed_end": F[-1].get("map_confirmed") if F else None,
            "map_tentative_end": F[-1].get("map_tentative") if F else None,
        }
        lap_rows.append(row)
    R["laps"] = lap_rows

    # ---- loop closures
    lcs = ev.get("loop_closure", [])
    R["n_loop_closures"] = len(lcs)
    R["map_odom_jumps"] = len(ev.get("map_odom_jump", []))
    R["lc_first_t"] = (lcs[0]["t"] - t0) if lcs else None
    if lcs and "err_before_m" in lcs[0]:
        R["lc_correction"] = stats([l["err_before_m"] - l["err_after_m"] for l in lcs])

    # ---- FSDS: checks de sanidade
    for name in ("lidar_check", "imu_check", "perception_stats"):
        if ev.get(name):
            R[name] = ev[name][-1]
    sl = ev.get("slam_status", [])
    if sl:
        R["slam_has_map_tf_frac"] = float(np.mean([1.0 if s.get("has_map_tf") else 0.0 for s in sl]))
    R["tf_missing"] = len(ev.get("tf_missing", []))
    R["cones_stale"] = len(ev.get("cones_stale", []))

    # ---- series para o dashboard (decimadas)
    R["_series"] = _series(gts, frames, ev, gt_cones, center, snaps, tsnaps)
    return R


def _center_from_cones(g):
    """FSDS nao da a linha central: aproxima por midpoints azul-amarelo."""
    b, y = g[g[:, 2] == 0, :2], g[g[:, 2] == 1, :2]
    if not len(b) or not len(y):
        return None
    d = np.hypot(b[:, None, 0] - y[None, :, 0], b[:, None, 1] - y[None, :, 1])
    return (b + y[d.argmin(axis=1)]) / 2


def _fsds_pose_series(ev, frames):
    """FSDS: junta GT/odom do bridge com a pose map do carNode por tempo."""
    od = ev["odom"]
    if not frames:
        return [{"t": o["t"], "gt": o["gt"], "od": o["od"]} for o in od]
    ft = np.array([f["t"] for f in frames])
    out = []
    for o in od:
        j = int(np.clip(np.searchsorted(ft, o["t"]), 0, len(frames) - 1))
        f = frames[j]
        out.append({"t": o["t"], "gt": o["gt"], "od": o["od"], "pm": f.get("pm"),
                    "lap": f.get("lap", 1), "v": o.get("v")})
    return out


def _series(gts, frames, ev, gt_cones, center, snaps, tsnaps):
    step = max(1, len(gts) // 1500)
    s = {"t": [], "gt": [], "pm": [], "od": [], "v": [], "lap": []}
    for g in gts[::step]:
        s["t"].append(round(g["t"], 2))
        s["gt"].append([round(v, 2) for v in g["gt"][:2]] if g.get("gt") else None)
        s["pm"].append([round(v, 2) for v in g["pm"][:2]] if g.get("pm") else None)
        s["od"].append([round(v, 2) for v in g["od"][:2]] if g.get("od") else None)
        s["v"].append(g.get("v"))
        s["lap"].append(g.get("lap"))
    fstep = max(1, len(frames) // 1500)
    s["frames"] = [{"t": round(f["t"], 2), "n": f["n"], "mode": f["mode"], "plan_ms": round(f["plan_ms"], 2),
                    "n_mid": f.get("n_mid"), "map": f.get("map_confirmed"), "xtrack": f.get("xtrack"),
                    "v_tgt": f.get("v_tgt"), "lap": f.get("lap")} for f in frames[::fstep]]
    s["gt_cones"] = np.round(gt_cones, 2).tolist() if gt_cones is not None else None
    s["map_lap1"] = next((x["cones"] for x in snaps if x["lap"] == 1), None)
    s["map_last"] = snaps[-1]["cones"] if snaps else None
    s["traj_first"] = tsnaps[0]["pts"] if tsnaps else None
    s["traj_last"] = tsnaps[-1]["pts"] if tsnaps else None
    s["traj_last_v"] = tsnaps[-1]["v"] if tsnaps else None
    s["lap_closed"] = [round(e["t"], 2) for e in ev.get("lap_closed", [])]
    s["mode_switch"] = [round(e["t"], 2) for e in ev.get("mode_switch", [])]
    s["loop_closure"] = [round(e["t"], 2) for e in ev.get("loop_closure", [])]
    s["cone_hit"] = [round(e["t"], 2) for e in ev.get("cone_hit", [])]
    return s


def _m(a):
    a = [x for x in a if x is not None]
    return float(np.mean(a)) if a else None


def _mx(a):
    a = [x for x in a if x is not None]
    return float(np.max(a)) if a else None


def _p(a, q):
    a = [x for x in a if x is not None]
    return float(np.percentile(a, q)) if a else None


# ------------------------------------------------------------------ agregado
def aggregate(runs):
    A = {"n_runs": len(runs), "by_slam": {}}
    groups = defaultdict(list)
    for r in runs:
        groups[r.get("slam") or "?"].append(r)
    groups["_todos"] = runs
    for k, rr in groups.items():
        n = len(rr)
        g = {
            "n": n,
            "completed": sum(r["result"] == "completed" for r in rr),
            "off_track": sum(r["result"] == "off_track" for r in rr),
            "stuck": sum(r["result"] == "stuck" for r in rr),
            "mode_switch_ok": sum(r["mode_switch_lap"] is not None for r in rr),
            "mode_switch_lap1": sum(r["mode_switch_lap"] == 1 for r in rr),
            "laps_total": sum(r["gt_laps"] for r in rr),
            "doo_total": sum(r["doo_total"] for r in rr),
            "false_laps": sum(r["false_laps"] for r in rr),
            "lap_delay": stats([r["lap_detect_delay_s"]["mean"] for r in rr if r["lap_detect_delay_s"]]),
            "map1_precision": stats([r["map_lap1"]["precision"] for r in rr if r.get("map_lap1") and "precision" in r["map_lap1"]]),
            "map1_recall": stats([r["map_lap1"]["recall"] for r in rr if r.get("map_lap1") and "recall" in r["map_lap1"]]),
            "map1_rmse": stats([r["map_lap1"]["rmse_m"] for r in rr if r.get("map_lap1") and r["map_lap1"].get("rmse_m") is not None]),
            "map1_dup": stats([r["map_lap1"]["duplicates"] for r in rr if r.get("map_lap1") and "duplicates" in r["map_lap1"]]),
            "map1_color": stats([r["map_lap1"]["color_acc"] for r in rr if r.get("map_lap1") and r["map_lap1"].get("color_acc") is not None]),
            "mapL_rmse": stats([r["map_last"]["rmse_m"] for r in rr if r.get("map_last") and r["map_last"].get("rmse_m") is not None]),
            "mapL_precision": stats([r["map_last"]["precision"] for r in rr if r.get("map_last") and "precision" in r["map_last"]]),
            "traj_unsafe": stats([r["traj_first"]["frac_unsafe"] for r in rr if r.get("traj_first")]),
            "traj_maxdev": stats([r["traj_first"]["max_dev_m"] for r in rr if r.get("traj_first")]),
            "fail_reasons": _count([x for r in rr for x in r["build_fail_reasons"]]),
            "track_fallback_runs": sum(r["n_track_fallback"] > 0 for r in rr),
        }
        lt = defaultdict(list); em = defaultdict(list); eo = defaultdict(list)
        dl = defaultdict(int); off = defaultdict(list); pm = defaultdict(list); xt = defaultdict(list)
        for r in rr:
            for row in r["laps"]:
                L = row["lap"]
                if row["lap_time"] is not None:
                    lt[L].append(row["lap_time"])
                em[L].append(row["err_map_mean"]); eo[L].append(row["err_odom_mean"])
                dl[L] += row["doo"]; off[L].append(row["off_max"]); pm[L].append(row["plan_ms_p95"])
                xt[L].append(row["xtrack_mean"])
        g["per_lap"] = [{"lap": L, "lap_time": stats(lt[L]), "err_map": stats(em[L]), "err_odom": stats(eo[L]),
                         "doo": dl[L], "off_max": stats(off[L]), "plan_ms_p95": stats(pm[L]),
                         "xtrack": stats(xt[L]), "n_runs_reached": len(em[L])}
                        for L in sorted(em) if L <= 13]
        A["by_slam"][k] = g
    return A


def _count(xs):
    d = defaultdict(int)
    for x in xs:
        d[x] += 1
    return dict(d)


# ------------------------------------------------------------------ main
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("root")
    ap.add_argument("-o", "--out", default=None)
    args = ap.parse_args()
    runs_dirs = find_runs(args.root)
    if not runs_dirs:
        sys.exit(f"nenhum carNode.jsonl em {args.root}")
    out = args.out or args.root
    os.makedirs(out, exist_ok=True)
    runs = []
    for d in runs_dirs:
        try:
            runs.append(analyze_run(d))
        except Exception as e:  # uma corrida quebrada nao derruba a analise
            print(f"!! {d}: {e}")
    A = aggregate(runs)
    series_pick = _pick_examples(runs)
    summary = {"aggregate": A,
               "runs": [{k: v for k, v in r.items() if k != "_series"} for r in runs],
               "examples": {k: r["_series"] | {"run": r["run"]} for k, r in series_pick.items()}}
    with open(os.path.join(out, "summary.json"), "w") as fh:
        json.dump(r3(summary), fh, separators=(",", ":"))
    _write_csv(runs, os.path.join(out, "runs.csv"))
    _print(A, runs)


def _pick_examples(runs):
    """Uma corrida representativa por modo de SLAM + a pior de todas."""
    pick = {}
    by = defaultdict(list)
    for r in runs:
        by[r.get("slam") or "?"].append(r)
    for k, rr in by.items():
        ok = [r for r in rr if r["result"] == "completed"] or rr
        ok.sort(key=lambda r: (r.get("noise_level") or 0))
        pick[f"tipico_{k}"] = ok[len(ok) // 2]
    bad = [r for r in runs if r["result"] != "completed"]
    if bad:
        pick["pior"] = sorted(bad, key=lambda r: r["gt_laps"])[0]
    return pick


def _write_csv(runs, path):
    cols = ["run", "slam", "noise_level", "result", "gt_laps", "det_laps", "doo_total",
            "mode_switch_lap", "mode_switch_attempts", "n_build_fail", "n_track_fallback",
            "n_loop_closures", "false_laps"]
    with open(path, "w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(cols + ["map1_precision", "map1_recall", "map1_rmse", "map1_dup", "lap1_time", "best_lap"])
        for r in runs:
            m1 = r.get("map_lap1") or {}
            lt = r["gt_lap_times"] or r["lap_times"]
            w.writerow([r.get(c) for c in cols] + [m1.get("precision"), m1.get("recall"), m1.get("rmse_m"),
                                                   m1.get("duplicates"), lt[0] if lt else None,
                                                   min(lt[1:]) if len(lt) > 1 else None])


def _print(A, runs):
    print(f"\n=== {A['n_runs']} corridas ===")
    for k, g in A["by_slam"].items():
        def f(s, key="mean", fmt="{:.3f}"):
            return fmt.format(s[key]) if s else "-"
        print(f"\n[{k}] n={g['n']} completas={g['completed']} saiu={g['off_track']} parou={g['stuck']} "
              f"TRACK={g['mode_switch_ok']} (na volta1={g['mode_switch_lap1']}) DOO={g['doo_total']} "
              f"voltas={g['laps_total']} falsos_fechamentos={g['false_laps']}")
        print(f"   mapa v1: precisao={f(g['map1_precision'])} recall={f(g['map1_recall'])} "
              f"rmse={f(g['map1_rmse'])}m dup={f(g['map1_dup'],'mean','{:.1f}')} cor={f(g['map1_color'])}")
        print(f"   mapa final: rmse={f(g['mapL_rmse'])} precisao={f(g['mapL_precision'])}  "
              f"trajetoria fora do corredor seguro={f(g['traj_unsafe'])}  falhas build={g['fail_reasons']}")
        for row in g["per_lap"][:13]:
            print(f"   v{row['lap']:>2}: t={f(row['lap_time'],'p50','{:.1f}')}s  erro_map={f(row['err_map'])}  "
                  f"erro_odom={f(row['err_odom'])}  DOO={row['doo']}  off_max={f(row['off_max'],'p95','{:.2f}')}  "
                  f"plan_p95={f(row['plan_ms_p95'],'p95','{:.1f}')}ms  n={row['n_runs_reached']}")
    for r in runs:
        if r.get("lidar_check"):
            print(f"\n[FSDS] lidar_check: {r['lidar_check']}")
        if r.get("color_map_suspect"):
            print(f"!! {r['run']}: cores azul/amarelo do mapa batem INVERTIDAS com o GT "
                  f"(REFEREE_COLOR_TO_ID no main.py?)")


if __name__ == "__main__":
    main()
