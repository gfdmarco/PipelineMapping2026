#!/usr/bin/env python3
"""test_planner_yaml.py -- confere o config/planner_sim.yaml contra o PlannerParams
(Etapa 4, PR 1B).

(a) as chaves sob CarNode.ros__parameters.planner sao EXATAMENTE os campos do
    PlannerParams (um nome errado no YAML seria ignorado em silencio pelo ROS);
(b) todo valor e float (o Humble recusa inteiro em parametro double: 6, nao 6.0,
    e o no nao sobe);
(c) os valores sao os padroes do dataclass (com o YAML padrao nada muda).

Sem ROS (so PyYAML). Uso:
    python3 -m pytest tests/unitarios/test_planner_yaml.py -q
    python3 tests/unitarios/test_planner_yaml.py
"""
import dataclasses
import os
import sys

sys.dont_write_bytecode = True          # nada de __pycache__ no pacote

import yaml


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
PIPE = os.path.join(ROOT, "src", "pipeline", "autonomous_vehicle")
sys.path.insert(0, PIPE)

from autonomous_vehicle.planner_params import PlannerParams   # noqa: E402

YAML = os.path.join(PIPE, "config", "planner_sim.yaml")
CAMPOS = {f.name: f.default for f in dataclasses.fields(PlannerParams)}


def _planner():
    with open(YAML) as f:
        doc = yaml.safe_load(f)
    return doc["CarNode"]["ros__parameters"]["planner"]


def test_chaves_iguais_aos_campos():
    chaves = set(_planner())
    faltando, sobrando = set(CAMPOS) - chaves, chaves - set(CAMPOS)
    assert not faltando and not sobrando, f"faltando={sorted(faltando)} sobrando={sorted(sobrando)}"


def test_valores_float():
    nao_float = {k: v for k, v in _planner().items() if type(v) is not float}
    assert not nao_float, f"escreva com ponto decimal: {nao_float}"


def test_valores_iguais_aos_padroes():
    dif = {k: (v, CAMPOS[k]) for k, v in _planner().items() if k in CAMPOS and v != CAMPOS[k]}
    assert not dif, f"(yaml, padrao): {dif}"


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
