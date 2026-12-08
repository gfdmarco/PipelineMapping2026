"""Erro dos pontos de cone de cada scan contra os cones reais, projetados com a pose real
no horario do scan + offset. Mede o atraso real da nuvem e a distorcao residual."""
import sys, struct, numpy as np
data = sys.argv[1]
g = np.loadtxt(f'{data}/gt.csv', delimiter=','); cones = np.load(f'{data}/cones.npy')
yaw = np.unwrap(g[:, 3])
f = open(f'{data}/clouds.bin', 'rb'); scans = []
while True:
    h = f.read(12)
    if not h: break
    t, n = struct.unpack('<di', h); p = np.frombuffer(f.read(12 * n), np.float32).reshape(-1, 3)
    z = p[:, 2] + 0.55; q = p[(z > 0.05) & (z < 0.6)]; q = q[np.hypot(q[:, 0], q[:, 1]) < 20]
    if len(q) >= 5: scans.append((t, q.astype(float)))
def err(off, sel=slice(None), rot_only=False):
    out = []
    for t, q in scans[sel]:
        tt = t + off
        x, y, th = np.interp(tt, g[:, 0], g[:, 1]), np.interp(tt, g[:, 0], g[:, 2]), np.interp(tt, g[:, 0], yaw)
        c, s = np.cos(th), np.sin(th); fx = q[:, 0] + 0.45
        wx, wy = x + fx * c - q[:, 1] * s, y + fx * s + q[:, 1] * c
        d = np.hypot(wx[:, None] - cones[None, :, 0], wy[:, None] - cones[None, :, 1]).min(1)
        out.append(np.median(d))
    return np.array(out)
v = np.array([np.hypot(np.interp(t + .05, g[:, 0], g[:, 1]) - np.interp(t - .05, g[:, 0], g[:, 1]),
                       np.interp(t + .05, g[:, 0], g[:, 2]) - np.interp(t - .05, g[:, 0], g[:, 2])) / .1 for t, _ in scans])
mov = v > 3
for off in [-0.15, -0.1, -0.06, -0.03, 0, 0.03, 0.06, 0.1, 0.15]:
    e = err(off)
    print(f"offset {off:+.2f}s  erro mediano (andando) {np.median(e[mov]):.3f} m  p90 {np.percentile(e[mov], 90):.3f}  | parado {np.median(e[~mov]):.3f}")
