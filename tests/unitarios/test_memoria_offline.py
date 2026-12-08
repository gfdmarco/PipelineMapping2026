#!/usr/bin/env python3
"""test_memoria_offline.py -- testes unitarios da memoria local de cones.

Carrega localMemory.py, core.py e o resto do pacote de src/pipeline (sem
escrever .pyc). Uso: python3 test_memoria_offline.py
"""
import sys
sys.dont_write_bytecode = True

import importlib
import math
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
pkg = types.ModuleType('autonomous_vehicle')
pkg.__path__ = [PKG_DIR]
sys.modules['autonomous_vehicle'] = pkg
lm = importlib.import_module('autonomous_vehicle.localMemory')
core = importlib.import_module('autonomous_vehicle.core')
frames = importlib.import_module('autonomous_vehicle.frames')
pp = importlib.import_module('autonomous_vehicle.pathPlanning')

# pista reta ao longo de +x (odom): azul a ESQUERDA (y=+1.75), amarelo a direita
XS = np.arange(0.0, 80.0, 4.0)
WORLD = np.vstack([np.column_stack([XS, np.full_like(XS, 1.75), np.zeros_like(XS)]),
                   np.column_stack([XS, np.full_like(XS, -1.75), np.ones_like(XS)])])


def see(pose, idx=None, rng=None):
    """Cones do mundo (todos ou idx) vistos da pose: [lateral, frente, classe]."""
    W = WORLD if idx is None else WORLD[idx]
    loc = frames.world_to_car(W[:, :2], pose)
    c = np.column_stack([loc, W[:, 2]])
    c = c[c[:, 1] > 0]
    if rng is not None:
        c = c[np.hypot(c[:, 0], c[:, 1]) <= rng]
    return c


class Tele:
    def __init__(self):
        self.events = []
    def event(self, ev, **kw):
        self.events.append((ev, kw))
    def periodic(self, ev, period, **kw):
        pass


RESULTS = []


def case(fn):
    try:
        fn()
        RESULTS.append((fn.__name__, "OK", ""))
    except AssertionError as e:
        RESULTS.append((fn.__name__, "FALHOU", str(e)))
    return fn


@case
def projecao_pose_atual():
    """Cone fixo visto de poses diferentes cai no mesmo lugar ao projetar na pose atual."""
    m = lm.LocalConeMemory(5.0)
    for k, x in enumerate([0.0, 1.0, 2.0]):
        p = (x, 0.1 * k, 0.05 * k)
        m.update(see(p, rng=12.0), p, t=0.3 * k, speed=3.3)
    now = (3.0, 0.2, 0.08)
    m.update(np.empty((0, 3)), now, t=0.9, speed=3.3)      # frame vazio: tudo vem da memoria
    out, n_mem, _ = m.plan_cones(np.empty((0, 3)), now, now, t=0.9)
    gt = see(now, rng=13.0)
    for c in out:
        d = np.hypot(gt[:, 0] - c[0], gt[:, 1] - c[1])
        k = int(np.argmin(d))
        assert d[k] < 1e-6, f"cone projetado errado: {c} vs {gt[k]}"
        assert gt[k, 2] == c[2], "cor errada"
    assert n_mem == len(out) > 0, (n_mem, len(out))


@case
def fora_do_frame_precisa_2():
    m = lm.LocalConeMemory(5.0)
    p = (0.0, 0.0, 0.0)
    one = np.array([[1.75, 6.0, 1.0]])                     # amarelo, so uma vez
    two = np.array([[-1.75, 8.0, 0.0]])                    # azul, duas vezes
    m.update(np.vstack([one, two]), p, 0.0)
    m.update(two, p, 0.3)
    m.update(np.empty((0, 3)), p, 0.6)                     # frame vazio: os dois fora do frame
    out, n_mem, _ = m.plan_cones(np.empty((0, 3)), p, p, 0.6)
    assert len(out) == 1 and out[0, 2] == 0 and abs(out[0, 1] - 8.0) < 1e-9, out


@case
def expira_apos_janela():
    m = lm.LocalConeMemory(5.0)
    p = (0.0, 0.0, 0.0)
    c = np.array([[-1.75, 8.0, 0.0]])
    m.update(c, p, 0.0); m.update(c, p, 0.3)
    m.update(np.empty((0, 3)), p, 5.2)
    assert len(m.plan_cones(np.empty((0, 3)), p, p, 5.2)[0]) == 1
    m.update(np.empty((0, 3)), p, 5.4)
    assert len(m.plan_cones(np.empty((0, 3)), p, p, 5.4)[0]) == 0
    assert len(m) == 0


@case
def empate_de_voto():
    m = lm.LocalConeMemory(5.0)
    p = (0.0, 0.0, 0.0)
    m.update(np.array([[-1.75, 8.0, 0.0]]), p, 0.0)
    m.update(np.array([[-1.75, 8.0, 1.0]]), p, 0.3)       # 1 x 1, visto neste frame
    out = m.plan_cones(np.array([[-1.75, 8.0, 1.0]]), p, p, 0.3)[0]
    assert len(out) == 1 and out[0, 2] == 1, f"empate visto: cor do frame ({out})"
    m.update(np.empty((0, 3)), p, 0.6)                     # fora do frame
    out = m.plan_cones(np.empty((0, 3)), p, p, 0.6)[0]
    assert len(out) == 0, f"empate fora do frame fica de fora ({out})"
    m.update(np.array([[-1.75, 8.0, 0.0]]), p, 0.9)        # 2 x 1 -> azul
    m.update(np.empty((0, 3)), p, 1.2)
    out = m.plan_cones(np.empty((0, 3)), p, p, 1.2)[0]
    assert len(out) == 1 and out[0, 2] == 0


@case
def sem_pose_igual_hoje():
    tele = Tele()
    ms = core.Mission(tele, local_memory_s=5.0)
    ref = pp.PathPlanner()
    p = (0.0, 0.0, 0.0)
    ms.step(see(p, rng=12.0), None, p, 3.0, 0.3, 0.0)      # memoria com historico
    c = see((1.0, 0.0, 0.0), rng=12.0)[:3]
    ms.step(c, None, None, 3.0, 0.3, 0.3)                  # sem pose odom
    assert np.array_equal(ms.path, ref.planPath(c)), "sem pose odom: rota != so o frame"
    m = lm.LocalConeMemory(5.0)
    out = m.plan_cones(c, None, None, 0.0)[0]
    assert np.array_equal(out, c)


@case
def salto_de_odom_limpa():
    m = lm.LocalConeMemory(5.0)
    m.update(see((0, 0, 0), rng=12.0), (0.0, 0.0, 0.0), 0.0, speed=3.0)
    assert len(m) > 0
    assert not m.update(np.empty((0, 3)), (1.0, 0.0, 0.0), 0.3, speed=3.0)   # 1 m em 0,3 s a 3 m/s: normal
    assert m.update(np.empty((0, 3)), (4.0, 0.0, 0.0), 0.6, speed=3.0)       # 3 m em 0,3 s: salto
    assert len(m) == 0 and m.resets == 1
    assert m.update(np.empty((0, 3)), (4.3, 0.0, math.radians(60)), 0.9, speed=3.0)   # yaw
    assert m.resets == 2


@case
def alem_de_12m():
    m = lm.LocalConeMemory(5.0)
    meas, now = (0.0, 0.0, 0.0), (1.0, 0.0, 0.0)
    far = np.array([[1.75, 16.0, 1.0], [-1.75, 20.0, 0.0]])
    near = np.array([[-1.75, 8.0, 0.0]])
    m.update(np.vstack([near, far]), meas, 0.0)
    assert len(m) == 1, "alem de 12 m nao entra na memoria"
    out = m.plan_cones(np.vstack([near, far]), meas, now, 0.0)[0]
    f = out[np.hypot(out[:, 0], out[:, 1]) > 12.0]
    assert np.allclose(np.sort(f[:, 1]), [15.0, 19.0]), f"projecao captura->agora ({f})"
    # deteccao alem de 12 m em cima de um landmark incluido: descartada
    m2 = lm.LocalConeMemory(5.0)
    m2.update(np.array([[0.0, 11.9, 0.0]]), meas, 0.0)
    out = m2.plan_cones(np.array([[0.0, 11.9, 0.0], [0.5, 12.5, 0.0]]), meas, meas, 0.0)[0]
    assert len(out) == 1, out


@case
def memoria_zero_igual_hoje():
    """local_memory_s=0: rota identica ao PathPlanner direto no frame."""
    tele = Tele()
    ms = core.Mission(tele)                                # padrao 0
    assert ms.local_memory is None
    ref = pp.PathPlanner()
    for k in range(10):
        p = (1.0 * k, 0.0, 0.0)
        c = see(p, rng=20.0)[::2]
        ms.step(c, None, p, 3.0, 0.3, 0.3 * k, pose_odom_meas=p)
        assert np.array_equal(ms.path, ref.planPath(c))
    fr = [kw for ev, kw in tele.events if ev == "frame"]
    assert all("n_mem" not in kw for kw in fr), "campos novos no frame com memoria 0"


@case
def frame_vazio_usa_memoria():
    """0 cones no frame: a rota sai da memoria; 0 cones por mais de 5 s: sem rota."""
    tele = Tele()
    ms = core.Mission(tele, local_memory_s=5.0)
    t = 0.0
    for k in range(3):                                     # 3 frames com a pista a frente
        p = (0.5 * k, 0.0, 0.0)
        ms.step(see(p, rng=12.0), None, p, 2.0, 0.25, t, pose_odom_meas=p)
        t += 0.25
    x = 1.5
    p = (x, 0.0, 0.0)
    ms.step(np.empty((0, 3)), None, p, 2.0, 0.25, t, pose_odom_meas=p)
    assert len(ms.path) >= 3 and ms.path[-1][1] > 3.0, f"frame vazio sem rota: {ms.path}"
    fr = [kw for ev, kw in tele.events if ev == "frame"][-1]
    assert fr["n"] == 0 and fr["n_mem"] > 0
    # sem cones por mais de 5 s (carro parado): a memoria expira
    for k in range(25):
        t += 0.25
        ms.step(np.empty((0, 3)), None, p, 0.0, 0.25, t, pose_odom_meas=p)
    assert len(ms.path) == 0, f"apos 5 s sem cones ainda ha rota: {ms.path}"


if __name__ == '__main__':
    w = max(len(n) for n, _, _ in RESULTS)
    for n, r, msg in RESULTS:
        print(f"{n:<{w}}  {r}  {msg}")
    bad = sum(r != "OK" for _, r, _ in RESULTS)
    print(f"\n{len(RESULTS) - bad}/{len(RESULTS)} OK")
    sys.exit(1 if bad else 0)
