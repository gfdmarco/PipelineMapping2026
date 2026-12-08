#!/usr/bin/env python3
"""test_reproject_offline.py -- teste offline (sem FSDS, sem executor) do
reproject forcado do carNode.py.

Carrega carNode.py como modulo do pacote autonomous_vehicle real (core,
coneMapper, frames de src/pipeline, so leitura; sem gerar .pyc la) com um modulo
fsds falso, cria o CarNode sem Node.__init__ e injeta relogio, TF, telemetria
e respostas do /trajectory_query.

Uso: source /opt/ros/humble/setup.bash   # cartographer_ros_msgs vem do apt
     python3 test_reproject_offline.py
"""
import sys
sys.dont_write_bytecode = True          # nada de __pycache__ no pacote

import importlib.util
import os
import threading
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
# core.py do pacote (o carNode depende dele)
_cs = importlib.util.spec_from_file_location('autonomous_vehicle.core', os.path.join(PKG_DIR, 'core.py'))
_core = importlib.util.module_from_spec(_cs)
sys.modules['autonomous_vehicle.core'] = _core
_cs.loader.exec_module(_core)
spec = importlib.util.spec_from_file_location('autonomous_vehicle.carNode',
                                              os.path.join(PKG_DIR, 'carNode.py'))
cn = importlib.util.module_from_spec(spec)
sys.modules[spec.name] = cn
spec.loader.exec_module(cn)
from autonomous_vehicle.coneMapper import ConeMapper   # noqa: E402

FAILS = []


def check(cond, msg):
    print(("  ok   " if cond else "  FALHA ") + msg)
    if not cond:
        FAILS.append(msg)


# ------------------------------------------------------------ dubles
class Clock:
    def __init__(self):
        self.ns = 1_000 * 10**9

    def now(self):
        return types.SimpleNamespace(nanoseconds=self.ns)


class Tele:
    def __init__(self):
        self.ev = []

    def event(self, ev, **kw):
        self.ev.append(dict(kw, ev=ev))

    def periodic(self, ev, _p, **kw):
        self.ev.append(dict(kw, ev=ev))

    def clock(self):
        return 0.0

    def of(self, ev):
        return [e for e in self.ev if e['ev'] == ev]


class Logger:
    def info(self, *_):
        pass

    def error(self, msg):
        print("  [log error]", msg)


class Mission:
    def __init__(self):
        self.mapper = ConeMapper()
        self.frozen_at_lap = None
        self.lap_count = 0
        self.mode = 'EXPLORE'
        self.trajectory = None

    def _try_build(self, *_a, **_k):
        pass


class Fut:
    def __init__(self, poses=None, exc=None):
        self.poses, self.exc = poses, exc

    def result(self):
        if self.exc:
            raise self.exc
        return types.SimpleNamespace(trajectory=self.poses)


def pose_msg(t, x, y, yaw):
    sec = int(t)
    return types.SimpleNamespace(
        header=types.SimpleNamespace(stamp=types.SimpleNamespace(sec=sec, nanosec=int(round((t - sec) * 1e9)))),
        pose=types.SimpleNamespace(position=types.SimpleNamespace(x=x, y=y, z=0.0),
                                   orientation=types.SimpleNamespace(x=0.0, y=0.0,
                                                                     z=np.sin(yaw / 2), w=np.cos(yaw / 2))))


NODES_T = np.arange(100.0, 201.0, 1.0)          # nos em [100, 200], carro andando em x


def traj(shift=0.0):
    return [pose_msg(t, (t - 100.0) + shift, 0.0, 0.0) for t in NODES_T]


def make_node(tf=None):
    """tf: {td_s: (x, y, yaw)} -> get_pose('map', stamp); ausente = sem TF."""
    n = cn.CarNode.__new__(cn.CarNode)
    n.clk = Clock()
    n.get_clock = lambda: n.clk
    n.get_logger = lambda: Logger()
    n.tele = Tele()
    n.mission = Mission()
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
    n.published_laps = 0
    n.published_traj = None
    n.lap_pub = types.SimpleNamespace(publish=lambda _m: None)
    tf = tf or {}
    n.get_pose = lambda frame, stamp=None: tf.get(round(stamp.nanoseconds * 1e-9, 3))
    return n


def det(td, lap=0):
    # um cone 5 m a frente e 2 m a esquerda ([lateral +DIREITA, frente, classe])
    return (td, np.array([[-2.0, 5.0, 0.0]]), lap)


def reproj_events(n):
    return n.tele.of('map_reprojected')


# ------------------------------------------------------------ casos
def caso_pedido_sobrevive():
    print("1. pedido de volta sobrevive a consulta com falha e a consulta vazia")
    n = make_node()
    n.detections = [det(150.0)]
    n.mission.lap_count = 1
    n._publish_events()
    check(set(n.reproj_req) == {'volta_1'}, "fechar a volta 1 so registra o pedido volta_1")
    check(not reproj_events(n), "nenhum reproject na thread dos cones")
    n._on_trajectory(Fut(exc=RuntimeError("servico caiu")))
    check('volta_1' in n.reproj_req and not reproj_events(n), "consulta com falha: pedido mantido")
    n._on_trajectory(Fut(poses=traj()[:1]))
    check('volta_1' in n.reproj_req and not reproj_events(n), "consulta vazia (<2 nos): pedido mantido")
    n._on_trajectory(Fut(poses=traj()))
    ev = reproj_events(n)
    check(len(ev) == 1 and ev[0]['motivo'] == 'volta_1', "consulta boa sem movimento: reproject motivo volta_1")
    check(not n.reproj_req, "pedido removido depois do reproject")
    check(isinstance(ev[0]['duracao_ms'], float) and ev[0]['n_tf'] == 0 and ev[0]['n_ignoradas'] == 0,
          f"evento com duracao_ms/n_tf/n_ignoradas ({ev[0]['duracao_ms']} ms)")
    n._on_trajectory(Fut(poses=traj()))
    check(len(reproj_events(n)) == 1, "sem pedido e sem movimento: nao reprojeta de novo")
    n._on_trajectory(Fut(poses=traj(shift=0.5)))
    ev = reproj_events(n)
    check(len(ev) == 2 and ev[-1]['motivo'] == 'movimento', "gatilho de 0,3 m continua (motivo movimento)")


def caso_sem_deteccoes():
    print("2. sem deteccoes nao reprojeta, e o pedido fica")
    n = make_node()
    n._request_reproject('volta_1')
    n._on_trajectory(Fut(poses=traj()))
    check(not reproj_events(n) and 'volta_1' in n.reproj_req, "sem deteccoes: nada feito, pedido mantido")
    n.detections = [det(150.0)]
    n._on_trajectory(Fut(poses=traj()))
    check(len(reproj_events(n)) == 1 and not n.reproj_req, "com deteccao: atendido na proxima consulta")


def caso_pedido_durante_reproject():
    print("3. pedido que chega durante um _reproject e atendido no ciclo seguinte")
    n = make_node()
    n.detections = [det(150.0), det(160.0)]
    n._request_reproject('volta_1')
    orig = n._pose_for
    state = {'done': False}

    def hook(*a):
        if not state['done']:
            state['done'] = True
            n.mission.lap_count = 2
            n._publish_events()          # volta 2 fecha no meio do reproject
        return orig(*a)
    n._pose_for = hook
    n._on_trajectory(Fut(poses=traj()))
    ev = reproj_events(n)
    check(len(ev) == 1 and ev[0]['motivo'] == 'volta_1', "1o reproject atende so volta_1")
    check(set(n.reproj_req) == {'volta_2'}, "volta_2 continua pendente")
    n._on_trajectory(Fut(poses=traj()))
    ev = reproj_events(n)
    check(len(ev) == 2 and ev[-1]['motivo'] == 'volta_2' and not n.reproj_req, "volta_2 atendida no ciclo seguinte")


def caso_pos_congelamento():
    print("4. pos_congelamento so vale 10 s depois do congelamento")
    n = make_node()
    n.detections = [det(150.0)]
    n.mission.frozen_at_lap = 3
    n._publish_events()
    check(set(n.reproj_req) == {'pos_congelamento'}, "congelamento registra pos_congelamento")
    n.clk.ns += 5 * 10**9
    n._on_trajectory(Fut(poses=traj()))
    check(not reproj_events(n) and 'pos_congelamento' in n.reproj_req, "aos 5 s: ainda nao")
    n._publish_events()
    n.clk.ns += 5 * 10**9
    check(list(n.reproj_req) == ['pos_congelamento'], "congelamento visto uma vez so")
    n._on_trajectory(Fut(poses=traj()))
    ev = reproj_events(n)
    check(len(ev) == 1 and ev[0]['motivo'] == 'pos_congelamento', "aos 10 s: reproject pos_congelamento")
    check(ev[0]['frozen_at_lap'] == 3, "reproject respeita frozen_at_lap")


def caso_td():
    print("5. pose por td: nos, TF depois do ultimo no, ignorada antes do 1o no ou sem TF")
    n = make_node(tf={250.0: (150.0, 0.0, 0.0)})
    n.detections = [det(50.0), det(150.0), det(250.0), det(260.0)]
    n._request_reproject('volta_1')
    n._on_trajectory(Fut(poses=traj()))
    ev = reproj_events(n)[0]
    check(ev['n_tf'] == 1 and ev['n_ignoradas'] == 2, f"n_tf=1, n_ignoradas=2 (veio {ev['n_tf']}, {ev['n_ignoradas']})")
    pos = n.mission.mapper.pos
    # td=150 -> no (50,0); td=250 -> TF (150,0); cone em +5 frente, +2 esquerda
    exp = np.array([[55.0, 2.0], [155.0, 2.0]])
    ok = len(pos) == 2 and all(np.min(np.hypot(*(pos - e).T)) < 1e-6 for e in exp)
    check(ok, f"cones em (55,2) e (155,2) (veio {np.round(pos, 3).tolist()})")
    check(n._pose_for(150.5, NODES_T, NODES_T - 100, 0 * NODES_T, 0 * NODES_T,
                      {"tf": 0, "ignoradas": 0})[0] == 50.5, "dentro de [t_0, t_N] usa o pose_at")


def caso_excecao():
    print("6. excecao no _reproject: reproject_fail, pedido mantido, no nao cai")
    n = make_node()
    n.detections = [det(150.0)]
    n._request_reproject('volta_1')
    orig = n._pose_for

    def boom(*_a):
        raise ValueError("pose invalida")
    n._pose_for = boom
    try:
        n._on_trajectory(Fut(poses=traj()))
        crashed = False
    except Exception:
        crashed = True
    check(not crashed, "_on_trajectory nao propaga a excecao")
    fail = n.tele.of('reproject_fail')
    check(len(fail) == 1 and 'ValueError' in fail[0]['err'] and fail[0]['motivo'] == 'volta_1'
          and fail[0]['n_falhas'] == 1, "evento reproject_fail com o erro, o motivo e n_falhas=1")
    check('volta_1' in n.reproj_req and not reproj_events(n), "pedido mantido, mapa nao trocado")
    n._pose_for = orig
    n._on_trajectory(Fut(poses=traj()))
    check(len(reproj_events(n)) == 1 and not n.reproj_req, "proxima consulta atende o pedido")


def caso_congela_durante():
    print("7. congelamento durante o _reproject: refaz so com lap < lim e zera os contadores")
    n = make_node(tf={250.0: (150.0, 0.0, 0.0)})
    # voltas 0,1,2 (lap_count na chegada); duas fora dos nos em lap 0 e 2
    n.detections = [det(50.0, 0), det(120.0, 0), det(150.0, 1), det(180.0, 2), det(250.0, 2)]
    n._request_reproject('volta_3')
    orig = n._pose_for
    state = {'done': False}

    def hook(*a):
        if not state['done']:
            state['done'] = True
            n.mission.frozen_at_lap = 2      # congela no meio do 1o laco
        return orig(*a)
    n._pose_for = hook
    n._on_trajectory(Fut(poses=traj()))
    ev = reproj_events(n)
    check(len(ev) == 1 and ev[0]['frozen_at_lap'] == 2, "reproject com frozen_at_lap=2")
    # 3o laco (lap < 2): td 50 ignorada, 120 e 150 pelos nos; nenhuma pela TF
    check(ev[0]['n_tf'] == 0 and ev[0]['n_ignoradas'] == 1,
          f"contadores so do mapa refeito: n_tf=0, n_ignoradas=1 (veio {ev[0]['n_tf']}, {ev[0]['n_ignoradas']})")
    fl = n.mission.mapper.first_lap
    check(len(fl) == 2 and fl.max() < 2, f"mapa so com voltas < 2 (first_lap {fl.tolist()})")


def caso_movimento_com_excecao():
    print("8. movimento de 0,8 m com excecao: a correcao nao se perde (achado 1)")
    n = make_node()
    n.detections = [det(150.0)]
    n._on_trajectory(Fut(poses=traj()))            # referencia dos nos (sem reproject)
    check(not reproj_events(n), "1a consulta so guarda os nos")
    orig = n._pose_for

    def boom(*_a):
        raise ValueError("pose invalida")
    n._pose_for = boom
    n._on_trajectory(Fut(poses=traj(shift=0.8)))   # fechamento de laco move 0,8 m e falha
    check(set(n.reproj_req) == {'movimento'}, "falha com movimento registra o pedido 'movimento'")
    n._pose_for = orig
    n._on_trajectory(Fut(poses=traj(shift=0.8)))   # mesmos nos: moved ~0
    ev = reproj_events(n)
    check(len(ev) == 1 and ev[0]['motivo'] == 'movimento' and not n.reproj_req,
          f"consulta seguinte sem movimento reprojeta com motivo 'movimento' (veio {[e['motivo'] for e in ev]})")
    check(abs(n.mission.mapper.pos[0, 0] - 55.8) < 1e-6, "mapa usa os nos corrigidos (+0,8 m)")

    print("   pedido 'movimento' pendente + novo movimento: motivo sem repeticao")
    n._request_reproject('movimento')
    n._request_reproject('volta_2')
    n._on_trajectory(Fut(poses=traj(shift=1.6)))
    ev = reproj_events(n)
    check(ev[-1]['motivo'] == 'movimento+volta_2', f"motivo 'movimento+volta_2' (veio '{ev[-1]['motivo']}')")
    check(not n.reproj_req, "pedidos removidos")

    print("   falha sem movimento nao cria pedido 'movimento'")
    n._request_reproject('volta_3')
    n._pose_for = boom
    n._on_trajectory(Fut(poses=traj(shift=1.6)))
    check(set(n.reproj_req) == {'volta_3'}, "so volta_3 pendente")


def caso_falha_limitada():
    print("9. falhas repetidas: no maximo 1 evento/log a cada 10 s, com n_falhas (achado 3)")
    n = make_node()
    n.detections = [det(150.0)]
    n._request_reproject('volta_1')

    def boom(*_a):
        raise ValueError("pose invalida")
    n._pose_for = boom
    for _ in range(5):
        n._on_trajectory(Fut(poses=traj()))
    fail = n.tele.of('reproject_fail')
    check(len(fail) == 1 and n.reproj_fail_n == 5, f"5 falhas seguidas: 1 evento (veio {len(fail)}), n={n.reproj_fail_n}")
    n.reproj_fail_last -= cn.REPROJECT_FAIL_LOG_S       # passam 10 s
    n._on_trajectory(Fut(poses=traj()))
    fail = n.tele.of('reproject_fail')
    check(len(fail) == 2 and fail[-1]['n_falhas'] == 6, f"depois de 10 s: 2o evento com n_falhas=6 (veio {fail[-1]['n_falhas']})")
    check('volta_1' in n.reproj_req, "pedido continua pendente")


if __name__ == '__main__':
    for caso in (caso_pedido_sobrevive, caso_sem_deteccoes, caso_pedido_durante_reproject,
                 caso_pos_congelamento, caso_td, caso_excecao, caso_congela_durante,
                 caso_movimento_com_excecao, caso_falha_limitada):
        caso()
    print(f"\n{'TODOS OK' if not FAILS else f'{len(FAILS)} FALHA(S)'}")
    sys.exit(1 if FAILS else 0)
