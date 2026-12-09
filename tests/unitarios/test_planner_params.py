#!/usr/bin/env python3
"""test_planner_params.py -- regressao do PlannerParams (Etapa 4, PR 1A).

1. GlobalPlanner com o PlannerParams padrao reproduz o gabarito
   (dados/gabarito_planner.npz, gerado por gerar_gabarito.py ANTES da
   refatoracao): mesmos points e speeds para aggr 0 / 0,5 / 1.
2. PlannerParams() tem exatamente os valores das constantes do modulo.
3. O objeto e de fato usado: safety_margin=0.5 muda a folga_min_m.
4. PlannerParams e imutavel (compartilhado entre threads no CarNode).
5. Valores incoerentes sao recusados na construcao (os padroes passam).

Sem ROS. Uso:
    python3 -m pytest tests/unitarios/test_planner_params.py -q
    python3 tests/unitarios/test_planner_params.py
"""
import dataclasses
import os
import sys

sys.dont_write_bytecode = True          # nada de __pycache__ no pacote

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
sys.path.insert(0, os.path.join(ROOT, "src", "pipeline", "autonomous_vehicle"))

from autonomous_vehicle import globalPlanning                 # noqa: E402
from autonomous_vehicle.globalPlanning import GlobalPlanner   # noqa: E402
from autonomous_vehicle.planner_params import PlannerParams   # noqa: E402

GABARITO = os.path.join(ROOT, "tests", "unitarios", "dados", "gabarito_planner.npz")

# campo do PlannerParams -> constante do globalPlanning
CAMPOS = {
    "safety_margin": "SAFETY_MARGIN",
    "min_traj_clearance": "MIN_TRAJ_CLEARANCE",
    "min_smooth_corridor": "MIN_SMOOTH_CORRIDOR",
    "max_lat_acc": "MAX_LAT_ACC",
    "max_lon_acc": "MAX_LON_ACC",
    "max_lon_dec": "MAX_LON_DEC",
    "min_speed": "MIN_SPEED",
    "max_speed": "MAX_SPEED",
    "aggressiveness_per_lap": "AGGRESSIVENESS_PER_LAP",
}


def test_regressao_gabarito():
    g = np.load(GABARITO)
    cones = g["cones"]
    for aggr in g["aggrs"]:
        debug = {}
        traj = GlobalPlanner().buildTrajectory(cones, float(aggr), debug)
        assert traj is not None, f"aggr={aggr}: None (fail={debug.get('fail')!r})"
        pts, spd = g[f"points_{aggr}"], g[f"speeds_{aggr}"]
        assert traj.points.shape == pts.shape, f"aggr={aggr}: {traj.points.shape} != {pts.shape}"
        assert np.allclose(traj.points, pts), f"aggr={aggr}: points diferentes"
        assert np.allclose(traj.speeds, spd), f"aggr={aggr}: speeds diferentes"


def test_padroes_iguais_as_constantes_do_modulo():
    p = PlannerParams()
    assert {f.name for f in dataclasses.fields(p)} == set(CAMPOS)
    for campo, const in CAMPOS.items():
        assert getattr(p, campo) == getattr(globalPlanning, const), (campo, const)


def test_objeto_e_usado():
    cones = np.load(GABARITO)["cones"]
    d_pad, d_05 = {}, {}
    assert GlobalPlanner().buildTrajectory(cones, 0.0, d_pad) is not None
    assert GlobalPlanner(PlannerParams(safety_margin=0.5)).buildTrajectory(cones, 0.0, d_05) is not None
    assert d_05["folga_min_m"] != d_pad["folga_min_m"], (d_pad["folga_min_m"], d_05["folga_min_m"])


def test_imutavel():
    p = PlannerParams()
    try:
        p.safety_margin = 0.5
    except dataclasses.FrozenInstanceError:
        pass
    else:
        raise AssertionError("PlannerParams aceitou atribuicao (devia ser frozen)")
    q = dataclasses.replace(p, safety_margin=0.5)
    assert q.safety_margin == 0.5 and p.safety_margin == PlannerParams().safety_margin



def test_recusa_incoerentes():
    PlannerParams()                                   # padroes passam
    PlannerParams(min_speed=12.0, max_speed=12.0)     # limite: igual pode
    PlannerParams(aggressiveness_per_lap=1.0)         # limite: 1 pode
    PlannerParams(safety_margin=0.0, min_smooth_corridor=0.0, min_speed=0.0)  # zero pode aqui
    recusados = [
        dict(safety_margin=-0.1),
        dict(max_lat_acc=0.0),                        # zeraria o perfil de velocidade
        dict(max_lon_dec=0.0),
        dict(max_lat_acc=float("nan")),
        dict(min_speed=13.0),                         # > max_speed padrao (12)
        dict(aggressiveness_per_lap=0.0),
        dict(aggressiveness_per_lap=1.5),
    ]
    for kw in recusados:
        try:
            PlannerParams(**kw)
        except ValueError:
            continue
        raise AssertionError(f"PlannerParams({kw}) devia ser recusado")
    try:                                              # replace tambem valida
        dataclasses.replace(PlannerParams(), max_speed=4.0)
    except ValueError:
        pass
    else:
        raise AssertionError("replace(max_speed=4.0 < min_speed) devia ser recusado")


if __name__ == "__main__":
    falhas = 0
    for nome, fn in list(globals().items()):
        if nome.startswith("test_") and callable(fn):
            try:
                fn()
                print(f"  ok   {nome}")
            except AssertionError as e:
                falhas += 1
                print(f"  FALHA {nome}: {e}")
    print("TODOS OK" if not falhas else f"{falhas} FALHA(S)")
    sys.exit(1 if falhas else 0)
