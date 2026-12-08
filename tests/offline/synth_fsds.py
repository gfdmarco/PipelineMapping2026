#!/usr/bin/env python3
"""Gera dados sinteticos com a GEOMETRIA REAL do FSDS para rodar o Cartographer offline.

- cones reais e trajetoria real de um run (fsdsBridge.jsonl: gt_track + odom a 10 Hz)
- Lidar1 do settings.json: x=0.45 z=0.55, 4 feixes (-5..+5 graus), 4096 pontos
  por volta (360) -> 1024 por feixe em 180 graus (-90..90), 10 Hz
- cones do FSDS: cone de base 0.228 m e altura 0.325 m; chao em z = 0

Saida (pasta out): odom.csv (odometria 60 Hz), gt.csv, clouds.bin, cones.npy
Uso: synth_fsds.py <fsdsBridge.jsonl> <out_dir> [--drift] [--noise 0.02] [--loops N]
"""
import argparse
import json
import math
import os
import struct

import numpy as np

LIDAR_X, LIDAR_Z = 0.45, 0.55
ELEV = np.radians(np.linspace(-5, 5, 4))
AZ = np.radians(np.linspace(-90, 90, 1024, endpoint=False))
CONE_R, CONE_H = 0.114, 0.325


def load_run(path):
    od, cones = [], None
    for line in open(path):
        r = json.loads(line)
        if r["ev"] == "odom":
            od.append([r["t"]] + list(r["gt"]))
        elif r["ev"] == "gt_track":
            cones = np.array([c[:3] for c in r["cones"]], float)
    od = np.array(od)
    return od, cones


def interp_pose(od, t):
    x = np.interp(t, od[:, 0], od[:, 1])
    y = np.interp(t, od[:, 0], od[:, 2])
    yaw = np.interp(t, od[:, 0], np.unwrap(od[:, 3]))
    return x, y, yaw


def raycast(x, y, yaw, cones, noise, rng, pitch=0.0):
    """Nuvem no frame do LiDAR (FLU), como o FSDS entrega. pitch>0 = nariz para baixo."""
    ce, se = np.cos(ELEV), np.sin(ELEV)
    E, A = np.meshgrid(np.arange(4), np.arange(len(AZ)), indexing="ij")
    sx = (ce[E] * np.cos(AZ[A])).ravel()
    dy = (ce[E] * np.sin(AZ[A])).ravel()
    sz = se[E].ravel()
    cp, sp = math.cos(pitch), math.sin(pitch)
    dx, dz = cp * sx + sp * sz, -sp * sx + cp * sz      # raio no mundo (nivelado)
    # chao
    t_best = np.where(dz < 0, -LIDAR_Z / np.where(dz < 0, dz, -1), np.inf)
    # cones (no frame do LiDAR)
    c, s = math.cos(yaw), math.sin(yaw)
    lx, ly = x + LIDAR_X * c, y + LIDAR_X * s
    rel = cones[:, :2] - [lx, ly]
    near = np.hypot(rel[:, 0], rel[:, 1]) < 40
    for qx, qy in rel[near]:
        cx, cy = qx * c + qy * s, -qx * s + qy * c       # cone no frame do LiDAR
        if cx < -1:
            continue
        # (px-cx)^2 + (py-cy)^2 = (k (zt - pz))^2, k = R/H, zt = topo (z do LiDAR)
        k = CONE_R / CONE_H
        zt = CONE_H - LIDAR_Z
        a = dx ** 2 + dy ** 2 - (k * dz) ** 2
        b = -2 * (dx * cx + dy * cy) + 2 * k * k * dz * zt
        cc = cx ** 2 + cy ** 2 - (k * zt) ** 2
        disc = b * b - 4 * a * cc
        ok = disc >= 0
        sq = np.sqrt(np.where(ok, disc, 0))
        for sign in (-1, 1):
            t = (-b + sign * sq) / (2 * a)
            z = t * dz
            hit = ok & (t > 0.3) & (z >= -LIDAR_Z) & (z <= zt) & (t < t_best)
            t_best = np.where(hit, t, t_best)
    good = np.isfinite(t_best) & (t_best < 60)
    t = t_best[good] + (rng.normal(0, noise, good.sum()) if noise > 0 else 0)
    # o LiDAR mede no frame DELE (inclinado junto com o carro)
    return np.c_[t * sx[good], t * dy[good], t * sz[good]].astype(np.float32)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run")
    ap.add_argument("out")
    ap.add_argument("--drift", action="store_true", help="odometria com deriva (1%% escala, 0.1 deg/s bias)")
    ap.add_argument("--noise", type=float, default=0.0)
    ap.add_argument("--pitch_deg", type=float, default=0.0, help="arfagem por aceleracao: graus por m/s2")
    ap.add_argument("--stamp_delay", type=float, default=0.0, help="nuvem com horario atrasado (s)")
    args = ap.parse_args()
    od, cones = load_run(args.run)
    # so o trecho em movimento (+2 s antes e depois)
    v = np.hypot(np.diff(od[:, 1]), np.diff(od[:, 2])) / np.maximum(np.diff(od[:, 0]), 1e-3)
    mov = np.flatnonzero(v > 0.3)
    t0, t1 = od[max(mov[0] - 20, 0), 0], od[min(mov[-1] + 20, len(od) - 1), 0]
    rng = np.random.default_rng(0)
    os.makedirs(args.out, exist_ok=True)
    np.save(os.path.join(args.out, "cones.npy"), cones)
    # odometria 60 Hz
    to = np.arange(t0, t1, 1 / 60)
    gx, gy, gyaw = interp_pose(od, to)
    with open(os.path.join(args.out, "gt.csv"), "w") as f:
        for r in zip(to, gx, gy, gyaw):
            f.write("%.4f,%.4f,%.4f,%.5f\n" % r)
    ox, oy, oyaw = gx.copy(), gy.copy(), gyaw.copy()
    if args.drift:
        ox[:], oy[:], oyaw[:] = gx[0], gy[0], gyaw[0]
        for i in range(1, len(to)):
            dt = to[i] - to[i - 1]
            c, s = math.cos(gyaw[i - 1]), math.sin(gyaw[i - 1])
            ddx, ddy = gx[i] - gx[i - 1], gy[i] - gy[i - 1]
            fwd, lat = ddx * c + ddy * s, -ddx * s + ddy * c
            dyaw = gyaw[i] - gyaw[i - 1]
            fwd *= 1.01
            dyaw += math.radians(0.1) * dt + rng.normal(0, math.radians(0.2) * dt)
            oyaw[i] = oyaw[i - 1] + dyaw
            c2, s2 = math.cos(oyaw[i - 1]), math.sin(oyaw[i - 1])
            ox[i] = ox[i - 1] + fwd * c2 - lat * s2
            oy[i] = oy[i - 1] + fwd * s2 + lat * c2
    with open(os.path.join(args.out, "odom.csv"), "w") as f:
        for r in zip(to, ox, oy, oyaw):
            f.write("%.4f,%.4f,%.4f,%.5f\n" % r)
    # nuvens 10 Hz
    n = 0
    with open(os.path.join(args.out, "clouds.bin"), "wb") as f:
        for t in np.arange(t0 + 0.05, t1, 0.1):
            x, y, yaw = interp_pose(od, t)
            pitch = 0.0
            if args.pitch_deg:
                xa, ya, _ = interp_pose(od, np.array([t - 0.2, t, t + 0.2]))
                vv = np.hypot(np.diff(xa), np.diff(ya)) / 0.2
                pitch = math.radians(args.pitch_deg * (vv[1] - vv[0]) / 0.2)   # freando -> nariz desce
                pitch = -pitch
            pts = raycast(x, y, yaw, cones, args.noise, rng, pitch)
            f.write(struct.pack("<di", t + args.stamp_delay, len(pts)))
            f.write(pts.tobytes())
            n += 1
    print(f"{n} nuvens, {len(to)} odometrias, {len(cones)} cones, {t1 - t0:.1f} s")


if __name__ == "__main__":
    main()
