import re, json, subprocess, os, numpy as np, eval as ev
# Uso: RTF=4 TELE=<run>/carNode.jsonl python3 val.py   (compara configs, 3 repeticoes, erro por volta)
from multiprocessing import Pool
gt = ev.load('dados/gt.csv', 0)
laps = [json.loads(l)['t'] for l in open(os.environ['TELE']) if '"lap_closed"' in l]
C = {'atual': None, 'GA_melhor': (3.0, 3.2, 0.853), 'mcd15': (15.0, 3.0, 0.85), 'mcd10': (10.0, 3.0, 0.85), 'mcd6': (6.0, 3.0, 0.85)}
def cfg(n, p):
    base = open('configs/base.lua').read().replace('return options', '')
    if p: base += (f"POSE_GRAPH.constraint_builder.max_constraint_distance = {p[0]}\n"
                   f"POSE_GRAPH.constraint_builder.fast_correlative_scan_matcher.linear_search_window = {p[1]}\n"
                   f"POSE_GRAPH.constraint_builder.min_score = {p[2]}\n")
    open(f'configs/val_{n}.lua', 'w').write(base + 'return options\n')
def run(a):
    n, i = a; p = f'out/val_{n}_{i}'
    with open(p + '.log', 'w') as f:
        subprocess.run(['./build/carto_offline', 'configs', f'val_{n}.lua', 'dados/odom.csv', 'dados/clouds.bin', p, '0.45', '0.55', 'odom'], stdout=f, stderr=subprocess.STDOUT)
    loc = ev.load(p + '_local.csv'); fin = ev.load(p + '_final.csv'); live = loc[:, [0, 4, 5, 6]]
    raw, al, _ = ev.metrics(live, gt); _, fa, _ = ev.metrics(fin, gt)
    seg = np.digitize(live[:, 0], laps)
    tr = np.array([float(x) for x in re.findall(r'differs by translation ([\d.]+)', open(p + '.log', errors='ignore').read())])
    return n, [np.median(raw), np.median(al), np.percentile(al, 95), al.max(), *[np.median(al[seg == s]) for s in range(4)],
               np.median(fa), fa.max(), len(tr), (tr > 1).sum()]
if __name__ == '__main__':
    for n, p in C.items(): cfg(n, p)
    with Pool(6) as pool: res = pool.map(run, [(n, i) for n in C for i in range(3)])
    out = {}
    for n, v in res: out.setdefault(n, []).append(v)
    print(f"{'config':10s} | live cru | live alinh med/p95/max | por volta v1  v2  v3  v4 | final alinh med/max | loops falsos")
    for n in C:
        o = np.array(out[n]); m = o.mean(0); s = o.std(0)
        print(f"{n:10s} | {m[0]:5.2f}   | {m[1]:.2f}±{s[1]:.2f} / {m[2]:.2f} / {m[3]:.1f}±{s[3]:.1f} | {m[4]:.2f} {m[5]:.2f} {m[6]:.2f} {m[7]:.2f} | {m[8]:.2f} / {m[9]:.2f} | {m[10]:.0f} {m[11]:.0f}")
