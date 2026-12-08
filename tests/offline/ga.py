#!/usr/bin/env python3
"""Algoritmo genetico sobre 3 parametros do pose graph do Cartographer.

Genes: max_constraint_distance [m], linear_search_window [m], min_score.
Cada avaliacao = carto_offline (biblioteca do Cartographer) sobre os dados de bag_to_offline.py
em ./dados + eval contra /gt/odom. Uso: RTF=4 GA_PROCS=6 GA_OUT=out/ga.jsonl python3 ga.py
(RTF=4 = ritmo 4x o real; sem RTF o pose graph fica atrasado e o erro ao vivo sai irreal).

Fitness (menor = melhor):
    live_alinh_med + 0.2 * live_alinh_max      (pose ao vivo: e o que o CarNode usa)
  + 2.0 * final_alinh_med                      (grafo otimizado: e o que o reproject usa)
  + 0.005 * falsos                             (constraints aceitas com translacao > 1 m)
  + 5.0 se sobrar < 30 loop closures           (sem fechamento nao ha correcao)
"""
import json, os, random, re, subprocess, sys
from multiprocessing import Pool
import numpy as np

sys.path.insert(0, os.path.dirname(__file__))
import eval as ev

DATA = "dados"
BOUNDS = {"mcd": (3.0, 25.0), "lsw": (0.5, 8.0), "ms": (0.55, 0.95)}
KEYS = list(BOUNDS)
POP, GENS, ELITE = 14, 8, 2
RESULTS = os.environ.get("GA_OUT", "out/ga_results.jsonl")


def cfg_text(g):
    base = open("configs/base.lua").read().replace("return options", "")
    return base + (
        f"POSE_GRAPH.constraint_builder.max_constraint_distance = {g['mcd']:.3f}\n"
        f"POSE_GRAPH.constraint_builder.fast_correlative_scan_matcher.linear_search_window = {g['lsw']:.3f}\n"
        f"POSE_GRAPH.constraint_builder.min_score = {g['ms']:.4f}\n"
        "return options\n")


def evaluate(args):
    g, tag = args
    name = f"ga_{tag}"
    open(f"configs/{name}.lua", "w").write(cfg_text(g))
    log = f"out/{name}.log"
    with open(log, "w") as f:
        subprocess.run(["./build/carto_offline", "configs", f"{name}.lua", f"{DATA}/odom.csv",
                        f"{DATA}/clouds.bin", f"out/{name}", "0.45", "0.55", "odom"],
                       stdout=f, stderr=subprocess.STDOUT, timeout=300)
    gt = ev.load(f"{DATA}/gt.csv", 0)
    loc = ev.load(f"out/{name}_local.csv"); fin = ev.load(f"out/{name}_final.csv")
    _, live, _ = ev.metrics(loc[:, [0, 4, 5, 6]], gt)
    raw_live = ev.metrics(loc[:, [0, 4, 5, 6]], gt)[0]
    _, final, _ = ev.metrics(fin, gt)
    tr = [float(m.group(1)) for m in re.finditer(r"differs by translation ([\d.]+)", open(log, errors="ignore").read())]
    tr = np.array(tr) if tr else np.zeros(0)
    n_loops, n_false = len(tr), int((tr > 1.0).sum())
    fit = (np.median(live) + 0.2 * live.max() + 2.0 * np.median(final)
           + 0.005 * n_false + (5.0 if n_loops < 30 else 0.0))
    r = dict(g, tag=tag, fit=float(fit), live_med=float(np.median(live)), live_max=float(live.max()),
             live_raw_med=float(np.median(raw_live)), final_med=float(np.median(final)),
             final_max=float(final.max()), loops=n_loops, false=n_false,
             false_4m=int(((tr > 3) & (tr < 5)).sum()), false_8m=int(((tr > 6.5) & (tr < 9)).sum()))
    for suf in ("_local.csv", "_final.csv", "_constraints.txt", ".log"):
        if tag.startswith("g") and os.path.exists(f"out/{name}{suf}") and suf == ".log":
            os.remove(f"out/{name}{suf}")       # logs grandes; o resultado fica no jsonl
    with open(RESULTS, "a") as f:
        f.write(json.dumps(r) + "\n")
    return r


def rand_ind(rng):
    return {k: rng.uniform(*BOUNDS[k]) for k in KEYS}


def clip(g):
    return {k: float(np.clip(g[k], *BOUNDS[k])) for k in KEYS}


def main():
    rng = random.Random(42)
    # semeia com o atual (7/15/0.80) e alguns pontos "de bom senso"
    seeds = [{"mcd": 15.0, "lsw": 7.0, "ms": 0.80}, {"mcd": 15.0, "lsw": 2.5, "ms": 0.85}, {"mcd": 11.0, "lsw": 3.0, "ms": 0.87}, {"mcd": 5.0, "lsw": 7.0, "ms": 0.79},
             {"mcd": 10.0, "lsw": 2.0, "ms": 0.80}, {"mcd": 15.0, "lsw": 1.5, "ms": 0.70}]
    pop = seeds + [rand_ind(rng) for _ in range(POP - len(seeds))]
    hist = []
    with Pool(int(os.environ.get("GA_PROCS", "2"))) as pool:
        for gen in range(GENS):
            res = pool.map(evaluate, [(g, f"g{gen}_{i}") for i, g in enumerate(pop)])
            res.sort(key=lambda r: r["fit"])
            hist += res
            b = res[0]
            print(f"geracao {gen}: melhor fit {b['fit']:.3f}  mcd={b['mcd']:.1f} lsw={b['lsw']:.2f} ms={b['ms']:.3f} "
                  f"| live {b['live_med']:.2f}/{b['live_max']:.1f} final {b['final_med']:.2f} loops {b['loops']} falsos {b['false']}",
                  flush=True)
            # nova populacao: elitismo + torneio + crossover BLX + mutacao gaussiana
            new = [{k: r[k] for k in KEYS} for r in res[:ELITE]]
            sigma = 0.15 * (1 - gen / GENS) + 0.03
            while len(new) < POP:
                a, b2 = (min(rng.sample(res, 3), key=lambda r: r["fit"]) for _ in range(2))
                child = {}
                for k in KEYS:
                    lo, hi = sorted((a[k], b2[k])); d = hi - lo
                    child[k] = rng.uniform(lo - 0.3 * d, hi + 0.3 * d)
                    if rng.random() < 0.4:
                        child[k] += rng.gauss(0, sigma * (BOUNDS[k][1] - BOUNDS[k][0]))
                new.append(clip(child))
            pop = new


if __name__ == "__main__":
    main()
