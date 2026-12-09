#!/usr/bin/env python3
"""sim2d_memoria.py -- sim2d em malha fechada com percepcao esparsa, com e sem
memoria local de cones (core.py + localMemory.py do pacote; sim2d.py e o
pacote nao sao alterados).

Descarte de deteccoes (RNG proprio, semeado pela seed do run; o RNG do sim2d
nao e tocado):
  A  independente: cada cone visivel some do frame com probabilidade p
  B  por cone: cada cone do GT recebe, no inicio do run, uma p_drop propria,
     fixa, sorteada de Beta(mu*k, (1-mu)*k) (k pequeno = distribuicao larga)
O descarte age sobre os cones do GT antes do Perception.detect (equivale a
perder a deteccao). Memoria: Mission(local_memory_s=M); pose odom da captura
= a lod do frame anterior (o sim2d entrega os cones com 1 frame de atraso).

Extra por run (memoria_stats.json): cones < 12 m por frame na volta 1 e,
por cone do GT que passou a < 12 m a frente na volta 1, quantas deteccoes teve.

Uso:
  sim2d_memoria.py run --cenario A --p 0.5 --mem 5 --out DIR [args do sim2d]
  sim2d_memoria.py run --cenario B --mu 0.5 --k 1.0 --mem 0 --out DIR [...]
  sim2d_memoria.py resumo DIR_SEM DIR_COM
"""
import sys
sys.dont_write_bytecode = True

import argparse
import importlib
import importlib.util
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
SIM2D = os.path.join(HERE, 'sim2d.py')

DROP = {}            # configuracao do descarte (herdada pelos filhos do Pool via fork)
STATE = {}           # estado do run corrente (um run por processo por vez)


def load():
    pkg = types.ModuleType('autonomous_vehicle')
    pkg.__path__ = [PKG_DIR]
    sys.modules['autonomous_vehicle'] = pkg
    core = importlib.import_module('autonomous_vehicle.core')
    frames = importlib.import_module('autonomous_vehicle.frames')
    spec = importlib.util.spec_from_file_location('sim2d_mod', SIM2D)
    sim = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(sim)
    return core, frames, sim


def patch(core, frames, sim):
    BaseMission, BasePerc, base_run = core.Mission, sim.Perception, sim.run_one

    class MemMission(BaseMission):
        def __init__(self, tele, **kw):       # **kw: planner_params do run_one
            super().__init__(tele, local_memory_s=DROP["mem"], **kw)
            self._prev_lod = None
            STATE["mission"] = self

        def step(self, cones, pose_map, pose_odom, speed, dt, t, pose_meas=None):
            c = np.asarray(cones, float).reshape(-1, 3) if np.size(cones) else np.empty((0, 3))
            if self.lap_count == 0:
                STATE["n12"].append(int((np.hypot(c[:, 0], c[:, 1]) < 12.0).sum()) if len(c) else 0)
            out = super().step(cones, pose_map, pose_odom, speed, dt, t, pose_meas=pose_meas,
                               pose_odom_meas=self._prev_lod)
            self._prev_lod = pose_odom
            return out

    class DropPerception(BasePerc):
        def detect(self, pose, cones, track_center):
            rng = STATE["rng"]
            n = len(cones)
            if "p_cone" not in STATE:
                if DROP["cenario"] == "B":
                    mu, k = DROP["mu"], DROP["k"]
                    STATE["p_cone"] = rng.beta(mu * k, (1 - mu) * k, size=n)
                else:
                    STATE["p_cone"] = np.full(n, DROP["p"])
                STATE["det"] = np.zeros(n, int)
                STATE["inrange"] = np.zeros(n, bool)
            keep = rng.random(n) >= STATE["p_cone"]
            out = super().detect(pose, cones[keep], track_center)
            m = STATE.get("mission")
            if m is not None and m.lap_count == 0:
                loc = frames.world_to_car(cones[:, :2], pose)
                STATE["inrange"] |= (loc[:, 1] > 0) & (np.hypot(loc[:, 0], loc[:, 1]) < 12.0)
                if len(out):
                    w = frames.car_to_world(out[:, :2], pose)
                    d = np.hypot(w[:, None, 0] - cones[None, :, 0], w[:, None, 1] - cones[None, :, 1])
                    j = d.argmin(axis=1)
                    ok = d[np.arange(len(j)), j] < 1.0
                    np.add.at(STATE["det"], j[ok], 1)
            return out

    STATE["base_run"] = base_run
    sim.Mission, sim.Perception, sim.run_one = MemMission, DropPerception, run_one


def run_one(cfg):
    """run_one do sim2d + estatisticas do descarte (nivel de modulo: o Pool serializa por nome)."""
    base_run = STATE["base_run"]
    STATE.clear()
    STATE["base_run"] = base_run
    STATE["rng"] = np.random.default_rng([cfg["seed"], 7])     # descarte: RNG proprio
    STATE["n12"] = []
    res = base_run(cfg)
    inr = STATE.get("inrange")
    det = STATE["det"][inr] if inr is not None else np.empty(0)
    json.dump({"n12": STATE["n12"], "det_lap1": det.tolist(),
               "cenario": DROP["cenario"], "mem": DROP["mem"]},
              open(os.path.join(cfg["out"], cfg["run_id"], "memoria_stats.json"), "w"))
    return res


def summarize(d):
    rows = {}
    for r in sorted(os.listdir(d)):
        rd = os.path.join(d, r)
        if not os.path.isdir(rd):
            continue
        st = json.load(open(os.path.join(rd, "memoria_stats.json")))
        hits1 = hits = 0
        result, track = None, False
        for l in open(os.path.join(rd, "sim2d.jsonl")):
            e = json.loads(l)
            if e["ev"] == "cone_hit":
                hits += 1
                hits1 += e.get("lap") == 1
            elif e["ev"] == "run_end":
                result = e["result"]
        for l in open(os.path.join(rd, "carNode.jsonl")):
            if '"mode_switch"' in l and json.loads(l).get("to") == "TRACK":
                track = True
                break
        det = np.array(st["det_lap1"])
        rows[r] = dict(n12=float(np.mean(st["n12"])) if st["n12"] else 0.0,
                       lt3=float(np.mean(det < 3)) if len(det) else float('nan'),
                       hits1=hits1, hits=hits, track=track, result=result)
    return rows


def print_resumo(d_sem, d_com):
    S, C = summarize(d_sem), summarize(d_com)
    runs = sorted(set(S) & set(C))
    def agg(R):
        v = [R[r] for r in runs]
        return {
            "cones<12m/frame v1": np.mean([x["n12"] for x in v]),
            "% cones <3 det v1": 100 * np.nanmean([x["lt3"] for x in v]),
            "derrubados v1 (soma)": sum(x["hits1"] for x in v),
            "derrubados total": sum(x["hits"] for x in v),
            "% runs em TRACK": 100 * np.mean([x["track"] for x in v]),
            "off_track": sum(x["result"] == "off_track" for x in v),
            "stuck": sum(x["result"] == "stuck" for x in v),
            "off_track+stuck": sum(x["result"] in ("off_track", "stuck") for x in v),
            "completed": sum(x["result"] == "completed" for x in v),
        }
    a, b = agg(S), agg(C)
    print(f"{len(runs)} runs pareados por semente")
    print(f"{'':24}{'sem':>10}{'com':>10}")
    for k in a:
        print(f"{k:24}{a[k]:>10.2f}{b[k]:>10.2f}")
    better = sum(C[r]["hits1"] < S[r]["hits1"] for r in runs)
    worse = sum(C[r]["hits1"] > S[r]["hits1"] for r in runs)
    print(f"derrubados v1 por run: com memoria menor em {better}, maior em {worse}, igual em {len(runs) - better - worse}")
    return a, b


def main():
    if len(sys.argv) > 1 and sys.argv[1] == "resumo":
        print_resumo(sys.argv[2], sys.argv[3])
        return
    ap = argparse.ArgumentParser()
    ap.add_argument("modo", choices=["run"])
    ap.add_argument("--cenario", choices=["A", "B"], required=True)
    ap.add_argument("--p", type=float, default=0.0)
    ap.add_argument("--mu", type=float, default=0.5)
    ap.add_argument("--k", type=float, default=1.0)
    ap.add_argument("--mem", type=float, default=0.0)
    a, rest = ap.parse_known_args()
    DROP.update(cenario=a.cenario, p=a.p, mu=a.mu, k=a.k, mem=a.mem)
    core, frames, sim = load()
    patch(core, frames, sim)
    sys.argv = [SIM2D] + rest
    sim.main()


if __name__ == "__main__":
    main()
