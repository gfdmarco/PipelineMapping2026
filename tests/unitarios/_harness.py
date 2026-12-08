"""Harness comum dos testes do contrato de cones (sem FSDS, sem spin).

load_carnode(alvo): importa o carNode.py do pacote real ('novo', o unico alvo)
como autonomous_vehicle.carNode_novo, com o resto do pacote vindo de
src/pipeline e o modulo fsds substituido por um stub.
fake_self(mod): objeto minimo para chamar CarNode._cb_cones_pa / _cb_cones
sem instanciar o no (relogio controlado, process/tele gravando).
"""
import importlib.util
import os
import sys
import types

sys.dont_write_bytecode = True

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
FILES = {'novo': os.path.join(PKG_DIR, 'carNode.py')}


def _fsds_stub():
    m = types.ModuleType('fsds')

    class CarControls:
        def __init__(self, **kw):
            self.__dict__.update(kw)

    class FSDSClient:
        def confirmConnection(self): pass
        def enableApiControl(self, *_a): pass
        def setCarControls(self, *_a, **_k): pass

    m.CarControls, m.FSDSClient = CarControls, FSDSClient
    return m


def load_carnode(alvo):
    sys.modules.setdefault('fsds', _fsds_stub())
    if 'autonomous_vehicle' not in sys.modules:
        pkg = types.ModuleType('autonomous_vehicle')
        pkg.__path__ = [PKG_DIR]
        sys.modules['autonomous_vehicle'] = pkg
    name = f'autonomous_vehicle.carNode_{alvo}'
    if name in sys.modules:
        return sys.modules[name]
    spec = importlib.util.spec_from_file_location(name, FILES[alvo])
    mod = importlib.util.module_from_spec(spec)
    sys.modules[name] = mod
    spec.loader.exec_module(mod)
    return mod


class FakeClock:
    def __init__(self, ns=0):
        self.ns = int(ns)

    def now(self):
        import rclpy.time
        return rclpy.time.Time(nanoseconds=self.ns)


class Tele:
    def __init__(self, clock):
        self.events = []
        self._clock = clock
        self._last = {}

    def clock(self):
        return self._clock.ns * 1e-9

    def event(self, ev, **kw):
        self.events.append((ev, kw))

    def periodic(self, ev, period_s, **kw):
        now = self.clock()
        if ev in self._last and now - self._last[ev] < period_s:
            return False
        self._last[ev] = now
        self.event(ev, **kw)
        return True

    def close(self):
        pass

    def of(self, ev):
        return [kw for e, kw in self.events if e == ev]


class Logger:
    def __init__(self):
        self.warnings = []

    def warning(self, msg, *a, **k):
        self.warnings.append(msg)

    warn = warning

    def info(self, *a, **k): pass
    def error(self, *a, **k): pass


def fake_self(mod, now_ns=0):
    clock = FakeClock(now_ns)
    s = types.SimpleNamespace()
    s.calls = []
    s.clock = clock
    s.get_clock = lambda: clock
    s.tele = Tele(clock)
    s.logger = Logger()
    s.get_logger = lambda: s.logger
    s.detections = []
    s.mission = types.SimpleNamespace(lap_count=0)
    s.tf_buffer = None
    s.get_pose = lambda ref, stamp=None: (0.0, 0.0, 0.0) if stamp is None else \
        ('pose', ref, stamp.nanoseconds)
    s.process = lambda cones, pose_meas=None, pose_odom_meas=None: s.calls.append(
        (np.array(cones, dtype=float, copy=True), pose_meas, pose_odom_meas))
    cls = mod.CarNode
    # metodos auxiliares da versao nova (ausentes na orig) ligados ao fake
    for n in dir(cls):
        if n.startswith('_contrato'):
            setattr(s, n, getattr(cls, n).__get__(s))
    if hasattr(cls, '_contrato_init'):
        s._contrato_init()
    return s


def pose_array(cones, stamp_ns, frame='base_link'):
    """cones: lista de (x frente, y esquerda, z classe)."""
    from geometry_msgs.msg import PoseArray, Pose
    import rclpy.time
    msg = PoseArray()
    msg.header.frame_id = frame
    msg.header.stamp = rclpy.time.Time(nanoseconds=int(stamp_ns)).to_msg()
    for x, y, z in cones:
        p = Pose()
        p.position.x, p.position.y, p.position.z = float(x), float(y), float(z)
        p.orientation.w = 1.0
        msg.poses.append(p)
    return msg
