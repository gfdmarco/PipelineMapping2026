#!/usr/bin/env python3
"""Compara a saida do carto_offline com o GT.
cru     = erro direto (frames com a mesma origem)
alinh   = erro depois do melhor alinhamento rigido 2D (ATE): mede a CONSISTENCIA
          do mapa; um mapa inteiro girado de 2 graus e inofensivo para o pipeline
rpe10   = erro relativo a cada ~10 m percorridos (deriva local)"""
import sys, numpy as np
def load(p, skip=1): return np.loadtxt(p, delimiter=",", skiprows=skip)
def wrap(a): return (a + np.pi) % (2 * np.pi) - np.pi
def gt_at(gt, t):
    return np.c_[np.interp(t, gt[:, 0], gt[:, 1]), np.interp(t, gt[:, 0], gt[:, 2]),
                 np.interp(t, gt[:, 0], np.unwrap(gt[:, 3]))]
def align(A, B):
    """R,t que minimizam |R A + t - B| (2D, sem escala)."""
    ma, mb = A.mean(0), B.mean(0)
    H = (A - ma).T @ (B - mb)
    U, S, Vt = np.linalg.svd(H)
    R = Vt.T @ U.T
    if np.linalg.det(R) < 0:
        Vt[1] *= -1; R = Vt.T @ U.T
    return R, mb - R @ ma
def metrics(est, gt):
    g = gt_at(gt, est[:, 0])
    raw = np.hypot(*(est[:, 1:3] - g[:, :2]).T)
    R, t = align(est[:, 1:3], g[:, :2])
    al = np.hypot(*((est[:, 1:3] @ R.T + t) - g[:, :2]).T)
    # rpe: a cada 10 m de GT
    s = np.r_[0, np.cumsum(np.hypot(*np.diff(g[:, :2], axis=0).T))]
    idx = np.searchsorted(s, np.arange(0, s[-1], 10.0))
    rp = []
    for i, j in zip(idx[:-1], idx[1:]):
        de = est[j, 1:3] - est[i, 1:3]; dg = g[j, :2] - g[i, :2]
        c, s_ = np.cos(-est[i, 3]), np.sin(-est[i, 3]); cg, sg = np.cos(-g[i, 2]), np.sin(-g[i, 2])
        le = np.array([c * de[0] - s_ * de[1], s_ * de[0] + c * de[1]])
        lg = np.array([cg * dg[0] - sg * dg[1], sg * dg[0] + cg * dg[1]])
        rp.append(np.hypot(*(le - lg)))
    return raw, al, np.array(rp) if rp else np.zeros(1)
def main(prefix, data, label=""):
    gt = load(f"{data}/gt.csv", 0); od = load(f"{data}/odom.csv", 0)
    loc = load(f"{prefix}_local.csv"); fin = load(f"{prefix}_final.csv")
    live = loc[:, [0, 4, 5, 6]]
    r, a, p = metrics(live, gt); rf, af, pf = metrics(fin, gt); ro, ao, po = metrics(od[::6], gt)
    cons = open(f"{prefix}_constraints.txt").read().split()
    print(f"{label:<22} AO VIVO cru {np.median(r):5.2f}/{r.max():5.1f}  alinh {np.median(a):5.2f}/{a.max():5.1f}  rpe10 {np.median(p):4.2f} | "
          f"FINAL alinh {np.median(af):5.2f}/{af.max():5.1f} | ODOM alinh {np.median(ao):5.2f}/{ao.max():5.1f} rpe10 {np.median(po):4.2f} | loops {cons[3]}")
if __name__ == "__main__":
    main(*sys.argv[1:])
