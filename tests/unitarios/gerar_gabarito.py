#!/usr/bin/env python3
"""gerar_gabarito.py -- gabarito do GlobalPlanner para o teste de regressao
do PlannerParams (Etapa 4, PR 1A).

Le o ULTIMO "map_snapshot" de um run, fica so com os cones confirmados (como o
planejador recebe no pipeline: hits >= CONFIRM_HITS, colunas [x, y, classe]) e
salva em tests/unitarios/dados/gabarito_planner.npz os cones de entrada e, para
cada aggr em (0.0, 0.5, 1.0), traj.points e traj.speeds. Os cones vao no .npz
porque runs/ nao esta no git.

Uso (sem ROS):
    PYTHONPATH=src/pipeline/autonomous_vehicle python3 tests/unitarios/gerar_gabarito.py [--forcar] [run]
run padrao: runs/20261208_203254

Se o .npz ja existe, so sobrescreve com --forcar: o gabarito tem que ser gerado
ANTES de mexer no planejador, senao o teste de regressao passa a aceitar a mudanca.
"""
import json
import os
import sys

sys.dont_write_bytecode = True          # nada de __pycache__ no pacote

import numpy as np

from autonomous_vehicle.coneMapper import CONFIRM_HITS
from autonomous_vehicle.globalPlanning import GlobalPlanner

AGGRS = (0.0, 0.5, 1.0)
RUN_PADRAO = "runs/20261208_203254"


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
SAIDA = os.path.join(ROOT, "tests", "unitarios", "dados", "gabarito_planner.npz")


def ultimo_snapshot(jsonl):
    snap = None
    with open(jsonl) as f:
        for linha in f:
            if '"map_snapshot"' not in linha:
                continue
            ev = json.loads(linha)
            if ev.get("ev") == "map_snapshot":
                snap = ev
    if snap is None:
        sys.exit(f"nenhum evento map_snapshot em {jsonl}")
    return snap


def main():
    args = sys.argv[1:]
    forcar = "--forcar" in args
    args = [a for a in args if a != "--forcar"]
    if os.path.exists(SAIDA) and not forcar:
        sys.exit(f"{os.path.relpath(SAIDA, ROOT)} ja existe; use --forcar para sobrescrever "
                 "(so faz sentido com o planejador ANTES da mudanca)")
    run = args[0] if args else RUN_PADRAO
    if not os.path.isabs(run):
        run = os.path.join(ROOT, run)
    snap = ultimo_snapshot(os.path.join(run, "carNode.jsonl"))

    # cada cone: [x, y, classe, hits, pureza, primeira_volta]
    todos = np.asarray(snap["cones"], dtype=float)
    cones = todos[todos[:, 3] >= CONFIRM_HITS, :3]
    print(f"snapshot volta {snap.get('lap')}: {len(todos)} cones, "
          f"{len(cones)} confirmados (hits >= {CONFIRM_HITS})")

    saida = {"cones": cones, "aggrs": np.array(AGGRS)}
    for aggr in AGGRS:
        debug = {}
        traj = GlobalPlanner().buildTrajectory(cones, aggr, debug)
        if traj is None:
            sys.exit(f"aggr={aggr}: buildTrajectory devolveu None "
                     f"(fail={debug.get('fail')!r}, debug={debug})")
        print(f"aggr={aggr}: {len(traj.points)} pontos, v_max={traj.speeds.max():.2f} m/s, "
              f"v_min={traj.speeds.min():.2f} m/s, folga_min_m={debug['folga_min_m']}, "
              f"length_m={debug['length_m']}")
        saida[f"points_{aggr}"] = traj.points
        saida[f"speeds_{aggr}"] = traj.speeds
        saida[f"folga_{aggr}"] = np.array(debug["folga_min_m"])

    os.makedirs(os.path.dirname(SAIDA), exist_ok=True)
    np.savez_compressed(SAIDA, **saida)
    print(f"salvo: {os.path.relpath(SAIDA, ROOT)}")


if __name__ == "__main__":
    main()
