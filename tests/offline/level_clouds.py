import sys, struct, numpy as np
import os
sys.path.insert(0, os.path.expanduser('~/Mapping2026/SLAM/SLAM/src/simulator_comunication/simulator_comunication'))
from ground_filter import level_cloud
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
