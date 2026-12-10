#!/usr/bin/env python3
"""test_lap_summary.py -- LapSummarizer (src/simulacao/mapping_simulacao/lap_summary.py), sem FSDS.

Sequencias de leituras do referee (doo acumulado, lista de tempos de volta) ->
eventos lap_summary esperados.

Uso:
    python3 -m pytest tests/unitarios/test_lap_summary.py -q
    python3 tests/unitarios/test_lap_summary.py
"""
import os
import sys

sys.dont_write_bytecode = True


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


sys.path.insert(0, os.path.join(_raiz(), "src", "simulacao"))
from mapping_simulacao.lap_summary import LapSummarizer   # noqa: E402


def _rodar(leituras):
    """Aplica as leituras (doo, lap_times) em ordem; devolve todos os eventos."""
    s = LapSummarizer()
    eventos = []
    for doo, laps in leituras:
        eventos += s.update(doo, laps)
    return eventos


def _ev(lap, lap_time, doo_lap, doo_total, **extra):
    return dict(lap=lap, lap_time=lap_time, doo_lap=doo_lap, doo_total=doo_total,
                fonte="fsds_referee", **extra)


def test_volta_normal():
    ev = _rodar([(0, []), (2, []), (2, [55.0])])
    assert ev == [_ev(1, 55.0, 2, 2)]


def test_volta_sem_cones():
    ev = _rodar([(0, []), (3, [55.0]), (3, [55.0]), (3, [55.0, 50.0])])
    assert ev == [_ev(1, 55.0, 3, 3), _ev(2, 50.0, 0, 3)]


def test_cones_no_meio_da_volta():
    # 1 cone na volta 1; 2 na volta 2 (em leituras separadas, no meio dela); 1 na 3
    ev = _rodar([(0, []), (1, []), (1, [55.0]), (2, [55.0]), (3, [55.0]),
                 (3, [55.0, 50.0]), (4, [55.0, 50.0]), (4, [55.0, 50.0, 48.0])])
    assert ev == [_ev(1, 55.0, 1, 1), _ev(2, 50.0, 2, 3), _ev(3, 48.0, 1, 4)]
    assert sum(e["doo_lap"] for e in ev) == ev[-1]["doo_total"]


def test_duas_voltas_entre_leituras():
    ev = _rodar([(0, []), (1, [55.0]), (4, [55.0, 50.0, 48.0])])
    # as duas voltas da mesma leitura sao ambiguas (a 2a recebeu os cones das duas)
    assert ev == [_ev(1, 55.0, 1, 1), _ev(2, 50.0, 3, 4, ambiguo=True),
                  _ev(3, 48.0, 0, 4, ambiguo=True)]
    assert sum(e["doo_lap"] for e in ev) == 4


def test_volta_incompleta_no_fim():
    s = LapSummarizer()
    ev = []
    for doo, laps in [(0, []), (2, [55.0]), (3, [55.0, 50.0]), (7, [55.0, 50.0])]:
        ev += s.update(doo, laps)
    assert [e["doo_lap"] for e in ev] == [2, 1]
    assert s.apos_ultima_volta(7) == 4                 # caidos depois da volta 2
    assert sum(e["doo_lap"] for e in ev) + s.apos_ultima_volta(7) == 7


def test_lista_que_nao_cresce():
    s = LapSummarizer()
    assert s.update(0, []) == []
    assert s.update(2, []) == []
    assert s.update(2, None) == []                     # referee sem lista
    assert len(s.update(2, [55.0])) == 1
    assert s.update(3, [55.0]) == []                   # mesma volta: nada de novo
    assert s.update(3, []) == []                       # lista encolheu: ignora
    assert s.update(3, [55.0, 50.0])[0]["doo_lap"] == 1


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
