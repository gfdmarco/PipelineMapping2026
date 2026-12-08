"""Testes de convencao de eixos e da logica de volta (rodam sem ROS):
    cd ~/Mapping2026/Pipeline/src/autonomous_vehicle && python3 -m pytest test/test_conventions.py -q
"""
import math

import numpy as np

from autonomous_vehicle.frames import car_to_world, world_to_car
from autonomous_vehicle.coneMapper import ConeMapper
from autonomous_vehicle.globalPlanning import GlobalTrajectory, GlobalPlanner
from autonomous_vehicle.pathPlanning import PathPlanner
from autonomous_vehicle.core import LapDetector


def test_cone_a_direita_vai_para_y_negativo():
    w = car_to_world([[1.0, 5.0]], (0.0, 0.0, 0.0))     # 1 m a direita, 5 a frente
    assert np.allclose(w, [[5.0, -1.0]])


def test_ida_e_volta():
    rng = np.random.default_rng(0)
    pose = (3.0, -2.0, 0.7)
    local = rng.uniform(-10, 10, (20, 2))
    assert np.allclose(world_to_car(car_to_world(local, pose), pose), local)


def test_carro_virado_para_cima():
    # yaw = 90 graus (olhando para +y): a direita do carro e +x
    w = car_to_world([[2.0, 0.0]], (0.0, 0.0, math.pi / 2))
    assert np.allclose(w, [[2.0, 0.0]], atol=1e-9)


def test_conemapper_associa_e_confirma():
    m = ConeMapper()
    for k in range(4):
        m.update([[1.0, 5.0 - 0.5 * k, 1]], (0.5 * k, 0.0, 0.0), t=k)
    assert len(m.pos) == 1 and m.hits[0] == 4
    assert np.allclose(m.pos[0], [5.0, -1.0], atol=1e-6)
    assert m.confirmed().shape == (1, 3)


def test_conemapper_ignora_longe():
    m = ConeMapper()
    st = m.update([[0.0, 30.0, 0]], (0, 0, 0))
    assert st["n_far"] == 1 and len(m.pos) == 0


def test_localwindow_curva_a_direita_da_lateral_positiva():
    # laco horario: carro em (0,0) olhando +x, centro do circulo em (0,-10)
    th = np.linspace(0, 2 * np.pi, 63, endpoint=False)
    pts = np.column_stack([10 * np.sin(th), 10 * np.cos(th) - 10])   # sentido horario
    tr = GlobalTrajectory(pts, np.full(len(pts), 5.0))
    path, v, idx, xt = tr.localWindow((0.0, 0.0, 0.0))
    assert xt < 0.6 and path[5, 1] > 0 and path[5, 0] > 0     # a frente e para a direita


def test_planner_local_segue_em_frente():
    cones = [[-1.8, f, 0] for f in range(2, 20, 4)] + [[1.8, f, 1] for f in range(2, 20, 4)]
    path = PathPlanner().planPath(cones)
    assert len(path) > 3 and np.all(np.abs(path[:, 0]) < 0.3) and path[-1, 1] > 10


def test_lapdetector_fecha_e_rearma():
    ld = LapDetector(min_distance=30, pos_threshold=6, rearm_dist=12)
    laps = 0
    for lap in range(3):
        for a in np.linspace(0, 2 * np.pi, 400, endpoint=False):
            pose = (20 * math.sin(a), 20 - 20 * math.cos(a), a)
            if ld.update(pose, lap * 100 + a):
                laps += 1
    assert laps == 3


def test_global_planner_fecha_oval():
    th = np.linspace(0, 2 * np.pi, 60, endpoint=False)
    blue = np.column_stack([18 * np.cos(th), 12 * np.sin(th), np.zeros(60)])
    yel = np.column_stack([22 * np.cos(th), 16 * np.sin(th), np.ones(60)])
    d = {}
    tr = GlobalPlanner().buildTrajectory(np.vstack([blue, yel]), 0.5, d)
    assert tr is not None, d
    assert d["kappa_max"] < 0.2
