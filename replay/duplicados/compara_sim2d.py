#!/usr/bin/env python3
"""compara_sim2d.py -- compara duas saidas do sim2d (core antigo x novo).

Compara todos os .jsonl de cada run, registro a registro, ignorando so os
campos de tempo de CPU (*_ms), que mudam a cada execucao.

Uso: python3 compara_sim2d.py <saida_antigo> <saida_novo>
"""
import json
import os
import sys
from collections import Counter


def load(path):
    out = []
    with open(path) as fh:
        for line in fh:
            r = json.loads(line)
            out.append({k: v for k, v in r.items() if not k.endswith('_ms')})
    return out


def main():
    a_dir, b_dir = sys.argv[1], sys.argv[2]
    runs = sorted(d for d in os.listdir(a_dir) if os.path.isdir(os.path.join(a_dir, d)))
    diffs = 0
    print(f"{'run':<14}{'registros':>10}{'voltas':>8}{'traj_build':>12}{'fail':>6}{'modo':>6}  resultado")
    for r in runs:
        files = sorted(f for f in os.listdir(os.path.join(a_dir, r)) if f.endswith('.jsonl'))
        n_rec, first_diff, ev = 0, None, Counter()
        for f in files:
            pa, pb = os.path.join(a_dir, r, f), os.path.join(b_dir, r, f)
            if not os.path.exists(pb):
                first_diff = first_diff or f"{f} ausente no novo"
                continue
            A, B = load(pa), load(pb)
            n_rec += len(A)
            if f.startswith('carNode'):
                ev.update(x['ev'] for x in A)
            if len(A) != len(B):
                first_diff = first_diff or f"{f}: {len(A)} x {len(B)} registros"
            for i, (x, y) in enumerate(zip(A, B)):
                if x != y:
                    first_diff = first_diff or f"{f} linha {i + 1}: {x.get('ev')} difere"
                    break
        ok = first_diff is None
        diffs += not ok
        print(f"{r:<14}{n_rec:>10}{ev['lap_closed']:>8}{ev['traj_build']:>12}{ev['traj_build_fail']:>6}"
              f"{ev['mode_switch']:>6}  {'IDENTICO' if ok else 'DIFERENTE: ' + first_diff}")
    print(f"\n{len(runs) - diffs}/{len(runs)} runs identicos (sem os campos *_ms)")
    sys.exit(1 if diffs else 0)


if __name__ == '__main__':
    main()
