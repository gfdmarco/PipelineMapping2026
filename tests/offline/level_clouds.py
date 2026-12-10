import sys, struct, numpy as np
import os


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
sys.path.insert(0, os.path.join(ROOT, 'src', 'pipeline', 'autonomous_vehicle'))
from autonomous_vehicle.ground_filter import level_cloud
src, dst = sys.argv[1], sys.argv[2]
f, g = open(src, 'rb'), open(dst, 'wb'); fails = 0; band = []; pitch = []
while True:
    h = f.read(12)
    if not h: break
    t, n = struct.unpack('<di', h)
    p = np.frombuffer(f.read(12 * n), np.float32).reshape(-1, 3)
    q, info = level_cloud(p, 0.55)
    fails += not info['ok']; pitch.append(info['pitch_deg'])
    z = q[:, 2] + 0.55; band.append(((z > 0.05) & (z < 0.6)).sum())
    g.write(struct.pack('<di', t, len(q))); g.write(np.ascontiguousarray(q, np.float32).tobytes())
print('falhas', fails, 'band', np.percentile(band, [5, 50, 95, 99]), 'pitch p1/p99', np.percentile(pitch, [1, 99]).round(2))
