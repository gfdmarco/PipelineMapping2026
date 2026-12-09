#!/usr/bin/env python3
"""test_build_offline.py -- teste offline (sem FSDS, sem executor) do build da
trajetoria fora do lock no TRACK (core.py + carNode.py do pacote).

Mission REAL do core.py (defer_track_builds=True); GlobalPlanner trocado
por um duble que registra as chamadas, mede se o self.lock esta livre durante
o calculo e pode dormir, falhar ou mexer no Mission no meio do calculo.

Uso: source /opt/ros/humble/setup.bash   # cartographer_ros_msgs vem do apt
     python3 test_build_offline.py
"""
import sys
sys.dont_write_bytecode = True          # nada de __pycache__ no pacote

import importlib.util
import os
import threading
import time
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
sys.modules['fsds'] = types.ModuleType('fsds')


def _load(name, fname):
    spec = importlib.util.spec_from_file_location(name, os.path.join(PKG_DIR, fname))
    mod = importlib.util.module_from_spec(spec)
    sys.modules[name] = mod
    spec.loader.exec_module(mod)
    return mod


core = _load('autonomous_vehicle.core', 'core.py')
cn = _load('autonomous_vehicle.carNode', 'carNode.py')
from autonomous_vehicle.coneMapper import ConeMapper      # noqa: E402
from autonomous_vehicle.planner_params import PlannerParams  # noqa: E402

FAILS = []


def check(cond, msg):
    print(("  ok   " if cond else "  FALHA ") + msg)
    if not cond:
        FAILS.append(msg)


# ------------------------------------------------------------ dubles
class Tele:
    def __init__(self):
        self.ev = []
        self.now = 100.0
        self.wlock = threading.Lock()

    def event(self, ev, **kw):
        with self.wlock:
            self.ev.append(dict(kw, ev=ev))

    def periodic(self, ev, _p, **kw):
        self.event(ev, **kw)

    def clock(self):
        return self.now

    def of(self, ev):
        return [e for e in self.ev if e['ev'] == ev]


class Logger:
    def info(self, *_):
        pass

    def error(self, msg):
        print("  [log error]", msg)


class Clock:
    def __init__(self):
        self.ns = 1_000 * 10**9

    def now(self):
        return types.SimpleNamespace(nanoseconds=self.ns)


def fake_traj():
    return types.SimpleNamespace(points=np.zeros((4, 2)), speeds=np.ones(4), length=1.0)


class Planner:
    """Duble do GlobalPlanner."""
    def __init__(self, node=None):
        self.node = node
        self.p = PlannerParams()       # o Mission le p.aggressiveness_per_lap no prepare_build
        self.calls = []
        self.lock_free = []
        self.hook = None
        self.sleep = 0.0
        self.result = 'traj'           # 'traj' | None | Exception

    def buildTrajectory(self, cones, aggr, debug):
        self.calls.append((np.array(cones, copy=True), aggr))
        if self.node is not None:      # outra thread consegue o self.lock agora?
            got = []

            def try_lock():                  # como a thread do controle faria
                ok = self.node.lock.acquire(timeout=0.2)
                got.append(ok)
                if ok:
                    self.node.lock.release()
            th = threading.Thread(target=try_lock)
            th.start(); th.join()
            self.lock_free.append(bool(got and got[0]))
        if self.hook:
            self.hook()
        if self.sleep:
            time.sleep(self.sleep)
        if isinstance(self.result, Exception):
            raise self.result
        debug['cones'] = len(cones)
        return fake_traj() if self.result == 'traj' else None


class Fut:
    def __init__(self, poses):
        self.poses = poses

    def result(self):
        return types.SimpleNamespace(trajectory=self.poses)


def pose_msg(t, x, y, yaw):
    sec = int(t)
    return types.SimpleNamespace(
        header=types.SimpleNamespace(stamp=types.SimpleNamespace(sec=sec, nanosec=int(round((t - sec) * 1e9)))),
        pose=types.SimpleNamespace(position=types.SimpleNamespace(x=x, y=y, z=0.0),
                                   orientation=types.SimpleNamespace(x=0.0, y=0.0,
                                                                     z=np.sin(yaw / 2), w=np.cos(yaw / 2))))


NODES_T = np.arange(100.0, 201.0, 1.0)


def traj(shift=0.0):
    return [pose_msg(t, (t - 100.0) + shift, 0.0, 0.0) for t in NODES_T]


def mission_track(tele, lap_count=3):
    m = core.Mission(tele, defer_track_builds=True)
    m.mode = core.TRACK
    m.lap1_closed = True
    m.lap_count = lap_count
    m.last_lap_t = 0.0
    m.progress = object()              # so para ver o rebase_progress
    return m


def make_node(lap_count=3):
    n = cn.CarNode.__new__(cn.CarNode)
    n.clk = Clock()
    n.get_clock = lambda: n.clk
    n.get_logger = lambda: Logger()
    n.tele = Tele()
    n.mission = mission_track(n.tele, lap_count)
    n.detections = []
    n.lock = threading.RLock()
    n.slam_lock = threading.Lock()
    n.query_pending = True
    n.last_nodes = None
    n.reproj_lock = threading.Lock()
    n.reproj_req = {}
    n.freeze_seen = False
    n.force_laps = 3
    n.reproj_fail_n = 0
    n.reproj_fail_last = None
    n.published_laps = lap_count
    n.published_traj = None
    n.lap_pub = types.SimpleNamespace(publish=lambda _m: None)
    n.traj_pub = types.SimpleNamespace(publish=lambda _m: None)
    n.build_planner = Planner(n)
    n.build_fail_n = 0
    n.build_fail_last = None
    n.build_retry_at = 0.0
    n.get_pose = lambda frame, stamp=None: None
    return n


def det(td, lap=0):
    return (td, np.array([[-2.0, 5.0, 0.0]]), lap)


def lap_ev(n):
    return {"lap": n, "lap_time": 50.0, "lap_dist": 300.0}


def aggr_for(m, laps_done):
    """aggr esperada: le o PlannerParams do proprio Mission (nao a constante do modulo)."""
    return min(1.0, m.global_planner.p.aggressiveness_per_lap * max(0, laps_done - 1))


# ------------------------------------------------------------ casos
def caso_volta_track_so_registra():
    print("1. volta em TRACK so registra o pedido (nada na thread do controle)")
    tele = Tele()
    m = mission_track(tele)
    m.global_planner = Planner()
    m._on_lap(lap_ev(4), 150.0, method="progresso")
    check(not m.global_planner.calls, "buildTrajectory nao chamado no _on_lap")
    check(m.build_pending == "lap4" and m.build_pending_t == 150.0, "build_pending = lap4 em t=150")
    check(len(tele.of('lap_closed')) == 1 and len(tele.of('map_snapshot')) == 1, "eventos de volta iguais")
    print("   volta 1 com o pre_lap1 ja em TRACK tambem e adiada")
    m = mission_track(Tele(), lap_count=0)
    m.lap1_closed = False
    m.global_planner = Planner()
    m._on_lap(lap_ev(1), 10.0, method="pose_largada")
    check(not m.global_planner.calls and m.build_pending == "lap1" and m.lap1_closed, "lap1 adiada, lap1_closed=True")


def caso_explore_sincrono():
    print("2. EXPLORE e defer_track_builds=False: build sincrono, como antes")
    tele = Tele()
    m = core.Mission(tele, defer_track_builds=True)
    m.global_planner = Planner()
    m.last_lap_t = 0.0
    m._on_lap(lap_ev(1), 10.0, method="pose_largada")
    check(len(m.global_planner.calls) == 1 and m.mode == core.TRACK, "volta 1 em EXPLORE: build na hora e TRACK")
    check(m.build_pending is None and tele.of('traj_build')[0]['reason'] == 'lap1', "sem pedido adiado; traj_build lap1")
    tele = Tele()
    m = mission_track(tele)
    m.defer_track_builds = False                     # simulador 2D
    m.global_planner = Planner()
    m._on_lap(lap_ev(4), 150.0, method="progresso")
    check(len(m.global_planner.calls) == 1 and m.build_pending is None, "defer=False: volta em TRACK sincrona")
    check(m.rebase_progress and tele.of('traj_build')[0]['attempt'] == 1, "rebase_progress e attempt=1")


def caso_worker_basico():
    print("3. worker: idade minima de 0,3 s, calculo sem lock, troca com lock")
    n = make_node(lap_count=3)
    m = n.mission
    m._on_lap(lap_ev(4), 100.0, method="progresso")
    n.tele.now = 100.1
    n._build_worker()
    check(not n.build_planner.calls, "aos 0,1 s: nao monta")
    n.tele.now = 100.35
    n._build_worker()
    check(len(n.build_planner.calls) == 1, "aos 0,35 s: monta")
    check(n.build_planner.lock_free == [True], "self.lock livre durante o buildTrajectory")
    tb = n.tele.of('traj_build')
    check(len(tb) == 1 and tb[0]['reason'] == 'lap4' and abs(tb[0]['aggr'] - aggr_for(m, 4)) < 1e-12,
          f"traj_build lap4 com aggr da volta 4 ({tb[0]['aggr'] if tb else None})")
    check(m.trajectory is not None and m.rebase_progress and m.build_attempts == 1, "trajetoria trocada, rebase, attempt=1")
    check(m.build_pending is None and len(n.tele.of('traj_snapshot')) == 1, "pedido limpo; traj_snapshot gravado")
    n.tele.now = 101.0
    n._build_worker()
    check(len(n.build_planner.calls) == 1, "sem pedido: nao monta de novo")


def caso_entre_volta_e_reproject():
    print("4. worker acorda entre o fim da volta e o pedido de reproject")
    n = make_node(lap_count=1)
    m = n.mission
    n.detections = [det(150.0), det(150.5), det(151.0)]     # 3 hits -> 1 cone confirmado
    m._on_lap(lap_ev(2), 200.0, method="progresso")         # thread do controle, sob o lock
    n.tele.now = 200.05
    n._build_worker()                                       # antes do _publish_events
    check(not n.build_planner.calls, "aos 0,05 s (antes do pedido de reproject): nao monta")
    n._publish_events()                                     # registra volta_2
    check('volta_2' in n.reproj_req, "pedido volta_2 registrado")
    n.tele.now = 200.4
    n._build_worker()
    check(not n.build_planner.calls, "aos 0,4 s com reproject devido: espera")
    old = m.mapper
    n._on_trajectory(Fut(traj()))                           # reproject volta_2
    check(m.mapper is not old and not n.reproj_req, "reproject feito, mapa trocado")
    check(m.build_pending == 'lap2', "loop_closure nao apaga o pedido lap2")
    n.tele.now = 200.5
    n._build_worker()
    calls = n.build_planner.calls
    check(len(calls) == 1, f"um build so (veio {len(calls)})")
    check(len(calls) == 1 and np.allclose(calls[0][0], m.mapper.confirmed()) and len(calls[0][0]) == 1,
          "build com os cones do mapa ja reprojetado")
    check(n.tele.of('traj_build')[-1]['reason'] == 'lap2', "traj_build lap2")


def caso_descarte():
    print("5. mapa ou volta mudam durante o calculo: descarta e refaz")
    n = make_node(lap_count=3)
    m = n.mission
    m._on_lap(lap_ev(4), 100.0, method="progresso")
    n.tele.now = 100.5

    def troca_mapa():
        with n.lock:
            m.mapper = ConeMapper()
    n.build_planner.hook = troca_mapa
    n._build_worker()
    d = n.tele.of('traj_build_descartado')
    check(len(d) == 1 and d[0]['motivo'] == 'mapa', "mapa trocado: traj_build_descartado motivo mapa")
    check(m.trajectory is None and m.build_pending == 'lap4' and m.build_attempts == 0,
          "trajetoria nao trocada, pedido mantido, attempt nao gasto")
    n.build_planner.hook = None
    n._build_worker()
    check(m.trajectory is not None and m.build_pending is None, "proximo tick refaz e aplica")

    print("   volta fecha durante o calculo")
    n = make_node(lap_count=3)
    m = n.mission
    m._on_lap(lap_ev(4), 100.0, method="progresso")
    n.tele.now = 100.5

    def fecha_volta():
        with n.lock:
            m._on_lap(lap_ev(5), 100.5, method="progresso")
    n.build_planner.hook = fecha_volta
    n._build_worker()
    d = n.tele.of('traj_build_descartado')
    check(len(d) == 1 and d[0]['motivo'] == 'volta' and m.trajectory is None, "descartado motivo volta")
    check(m.build_pending == 'lap5', "pedido agora e lap5")
    n.build_planner.hook = None
    n._build_worker()
    check(m.trajectory is None, "lap5 com 0,0 s de idade: espera")
    n.tele.now = 100.9
    n._build_worker()
    tb = n.tele.of('traj_build')
    check(len(tb) == 1 and tb[0]['reason'] == 'lap5' and abs(tb[0]['aggr'] - aggr_for(m, 5)) < 1e-12,
          "refeito como lap5 com a aggr da volta 5")


def caso_timeout():
    print("6. reproject devido que nao acontece: monta depois de 5 s")
    n = make_node(lap_count=3)
    m = n.mission
    m._on_lap(lap_ev(4), 100.0, method="progresso")
    n._request_reproject('movimento')
    n.tele.now = 104.9
    n._build_worker()
    check(not n.build_planner.calls, "aos 4,9 s: espera")
    n.tele.now = 105.1
    n._build_worker()
    check(len(n.build_planner.calls) == 1 and len(n.tele.of('traj_build_sem_reproject')) == 1,
          "aos 5,1 s: monta e grava traj_build_sem_reproject")


def caso_excecao_e_none():
    print("7. excecao no buildTrajectory e trajetoria None")
    n = make_node(lap_count=3)
    m = n.mission
    m._on_lap(lap_ev(4), 100.0, method="progresso")
    n.tele.now = 100.5
    n.build_planner.result = RuntimeError("qhull")
    n._build_worker()
    e = n.tele.of('traj_build_erro')
    check(len(e) == 1 and 'RuntimeError' in e[0]['err'] and e[0]['n_falhas'] == 1, "traj_build_erro com o erro")
    check(m.build_pending == 'lap4' and m.trajectory is None, "pedido mantido")
    n.build_planner.result = 'traj'
    n._build_worker()
    check(len(n.build_planner.calls) == 1, "logo depois: espera o BUILD_RETRY_S")
    n.build_retry_at = 0.0
    n._build_worker()
    check(m.trajectory is not None and m.build_pending is None, "depois da espera: monta")
    n = make_node(lap_count=3)
    m = n.mission
    m._on_lap(lap_ev(4), 100.0, method="progresso")
    n.tele.now = 100.5
    n.build_planner.result = None
    n._build_worker()
    check(len(n.tele.of('traj_build_fail')) == 1 and m.build_pending is None and m.trajectory is None,
          "None: traj_build_fail e pedido limpo (como o sincrono)")


def caso_concorrencia():
    print("8. _on_trajectory e worker ao mesmo tempo em threads diferentes")
    n = make_node(lap_count=3)
    m = n.mission
    n.detections = [det(150.0), det(150.5), det(151.0)]
    st = {'rep': 0, 'build': 0, 'overlap': 0, 'n_rep': 0, 'n_build': 0}
    st_lock = threading.Lock()
    orig_rep = n._reproject

    def rep(*a, **k):
        with st_lock:
            st['rep'] += 1
            st['n_rep'] += 1
            if st['build']:
                st['overlap'] += 1
        time.sleep(0.02)
        try:
            return orig_rep(*a, **k)
        finally:
            with st_lock:
                st['rep'] -= 1
    n._reproject = rep

    def build_hook():
        with st_lock:
            st['build'] += 1
            st['n_build'] += 1
            if st['rep']:
                st['overlap'] += 1
        time.sleep(0.02)
        with st_lock:
            st['build'] -= 1
    n.build_planner.hook = build_hook
    n.build_planner.node = None                 # sem a checagem do lock (aqui so a serializacao)
    n._on_trajectory(Fut(traj()))               # referencia dos nos
    errors = []
    for i in range(30):
        with n.lock:
            m.request_build(n.tele.now, f"lap{4 + i}")
            m.lap_count = 3 + i
        n.tele.now += 1.0
        bar = threading.Barrier(2)

        def a(i=i):
            try:
                bar.wait()
                n._on_trajectory(Fut(traj(shift=0.5 * (i + 1))))   # sempre move: reprojeta
            except Exception as e:
                errors.append(e)

        def b():
            try:
                bar.wait()
                for _ in range(5):              # timer a 10 Hz: alguns ticks no meio
                    n._build_worker()
                    time.sleep(0.01)
            except Exception as e:
                errors.append(e)
        ta, tb_ = threading.Thread(target=a), threading.Thread(target=b)
        ta.start(); tb_.start(); ta.join(); tb_.join()
    check(not errors, f"nenhuma excecao nas threads ({errors[:1]})")
    check(st['overlap'] == 0, f"reproject e build nunca simultaneos (sobreposicoes: {st['overlap']})")
    check(st['n_rep'] == 30, f"30 reprojects (veio {st['n_rep']})")
    check(st['n_build'] >= 1, f"builds aconteceram entre os reprojects ({st['n_build']})")
    check(not n.slam_lock.locked() and n.query_pending is False, "slam_lock livre e query_pending liberado no fim")
    n.tele.now += 1.0
    n._build_worker()
    check(m.build_pending is None, "pedido final atendido")


if __name__ == '__main__':
    for caso in (caso_volta_track_so_registra, caso_explore_sincrono, caso_worker_basico,
                 caso_entre_volta_e_reproject, caso_descarte, caso_timeout,
                 caso_excecao_e_none, caso_concorrencia):
        caso()
    print(f"\n{'TODOS OK' if not FAILS else f'{len(FAILS)} FALHA(S)'}")
    sys.exit(1 if FAILS else 0)
