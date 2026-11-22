#!/usr/bin/env python3
"""compare_fase_b.py -- compara a Fase B (localizacao pura, A10 v1) com o
replay de referencia, voltas 4 a 17.

Reusa ../compare_runs.py como modulo, SEM altera-lo: a Fase B comeca tocando o
bag ja no fim da volta 3 (--start-offset T3), entao a "volta 1" que o criterio
geometrico dele detecta dentro do loopMonitor.jsonl da Fase B E a volta 4 do
bag -- este script so soma +3 antes de imprimir, e restringe a tabela as
voltas 4-17.

Tambem imprime o err_map_m (mediana e maximo) dos primeiros FIRST_N_SECONDS do
loopMonitor.jsonl da Fase B com err_map_m disponivel -- isso so comeca a
existir depois do /rosbag2_player/resume (antes disso nao ha TF nem GT novos),
entao e exatamente a janela "logo depois da pose inicial". Esperado < 1 m; se
nao, e sinal de problema na pose inicial (ver achado 4 do plano).

Uso:
  python3 compare_fase_b.py <pasta_run_referencia> <pasta_fase_b>
"""
import argparse
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
import compare_runs as cr  # noqa: E402

LAP_OFFSET = 3
FIRST_N_SECONDS = 10.0
FIRST_N_SECONDS_OK_M = 1.0


def shift_laps(laps, offset):
    return {n + offset: v for n, v in laps.items()}


def first_n_seconds_check(ev_b, n_seconds):
    status = [r for r in ev_b if r.get("ev") == "slam_status" and r.get("err_map_m") is not None]
    if not status:
        return None
    t0 = status[0]["t"]
    errs = [r["err_map_m"] for r in status if r["t"] - t0 <= n_seconds]
    if not errs:
        return None
    return float(np.median(errs)), float(np.max(errs))


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("reference_run_dir")
    ap.add_argument("fase_b_run_dir")
    args = ap.parse_args()

    ev_ref = cr.load_events(args.reference_run_dir)
    ev_b = cr.load_events(args.fase_b_run_dir)
    bounds_ref = cr.lap_boundaries(ev_ref)
    bounds_b = cr.lap_boundaries(ev_b)
    laps_ref = cr.per_lap_stats(ev_ref, bounds_ref)
    laps_b = shift_laps(cr.per_lap_stats(ev_b, bounds_b), LAP_OFFSET)

    print(f"referencia: {args.reference_run_dir}  ({len(bounds_ref)} voltas fechadas)")
    print(f"fase B:     {args.fase_b_run_dir}  ({len(bounds_b)} voltas fechadas na Fase B, "
          f"numeradas a partir da volta {LAP_OFFSET + 1})")
    print()

    cols = ["err_map med", "err_map p95", "err_map_alinhado(fim)",
            "ate_alinhado_med(fim)", "jumps>1m", "closures"]
    header = ["volta"] + [f"ref {c}" for c in cols] + [f"faseB {c}" for c in cols]
    widths = [max(len(h), 6) for h in header]
    print("  ".join(h.ljust(w) for h, w in zip(header, widths)))

    for n in range(4, 18):
        r = cr.row(n, laps_ref, laps_b)
        print("  ".join(c.ljust(w) for c, w in zip(r, widths)))

    print()
    check = first_n_seconds_check(ev_b, FIRST_N_SECONDS)
    if check is None:
        print(f"primeiros {FIRST_N_SECONDS:.0f}s da Fase B: sem slam_status com "
              f"err_map_m disponivel (nada para checar)")
    else:
        med, mx = check
        ok = "OK" if mx < FIRST_N_SECONDS_OK_M else "FALHOU -- checar pose inicial (achado 4 do plano)"
        print(f"primeiros {FIRST_N_SECONDS:.0f}s da Fase B: err_map_m mediana={med:.3f} m, "
              f"maximo={mx:.3f} m  [{ok}]")


if __name__ == "__main__":
    sys.exit(main())
