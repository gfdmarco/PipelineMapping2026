"""Fabrica um fsdsBridge.jsonl com N voltas completas na pista real (cones do gt_track)."""
import sys, json, numpy as np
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
src, dst, laps, vmax = sys.argv[1], sys.argv[2], int(sys.argv[3]), float(sys.argv[4])
cones = None
for l in open(src):
    r = json.loads(l)
    if r['ev'] == 'gt_track': cones = r['cones']; break
from autonomous_vehicle import globalPlanning as gp
tr = gp.GlobalPlanner().buildTrajectory(np.array([c[:3] for c in cones]), 0.0)
P = tr.points
i0 = int(np.argmin(np.hypot(P[:, 0], P[:, 1])))
P = np.roll(P, -i0, axis=0); V = np.minimum(np.roll(tr.speeds, -i0), vmax)
d = np.hypot(*np.diff(np.r_[P, P[:1]], axis=0).T)
if np.dot(P[1] - P[0], [1, 0]) < 0:   # sentido de largada = +x
    P = P[::-1]; V = V[::-1]; d = np.hypot(*np.diff(np.r_[P, P[:1]], axis=0).T)
pts = np.vstack([P] * laps + [P[:1]]); vs = np.r_[np.tile(V, laps), V[:1]]
seg = np.hypot(*np.diff(pts, axis=0).T)
# rampa de aceleracao na largada
vs[:40] = np.minimum(vs[:40], np.linspace(1.0, vmax, 40))
t = np.r_[0, np.cumsum(seg / np.maximum(0.5 * (vs[1:] + vs[:-1]), 0.5))]
yaw = np.unwrap(np.arctan2(*np.diff(np.r_[pts, pts[-1:] + (pts[-1:] - pts[-2:-1])], axis=0).T[::-1]))
T0 = 1.79e9
with open(dst, 'w') as f:
    f.write(json.dumps({'t': T0, 'ev': 'gt_track', 'cones': cones}) + '\n')
    for tt in np.arange(-2, t[-1] + 2, 0.1):
        tc = min(max(tt, 0), t[-1])
        x, y, yw = np.interp(tc, t, pts[:, 0]), np.interp(tc, t, pts[:, 1]), np.interp(tc, t, yaw)
        f.write(json.dumps({'t': T0 + 2 + tt, 'ev': 'odom', 'gt': [x, y, yw]}) + '\n')
print(f'{laps} voltas, {tr.length:.0f} m/volta, {t[-1]:.0f} s, v media {laps*tr.length/t[-1]:.1f} m/s')
