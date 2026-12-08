#!/usr/bin/env python3
"""Converte um rosbag2 gravado no FSDS para o formato do carto_offline (sem ROS).

Uso: bag_to_offline.py <pasta_do_bag> <saida>
Gera odom.csv (/imu/odometry; fsdsOdometry nos bags ate 22/10), gt.csv (/gt/odom), clouds.bin (fsdsLidar3D, frame
lidar_link), cones.npy (/gt/cones) e stats.txt (taxas, atrasos, faixa de altura).
"""
import math
import os
import struct
import sys

import numpy as np
from rosbags.highlevel import AnyReader
from rosbags.typesys import Stores, get_typestore
from pathlib import Path


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def main(bag, out):
    os.makedirs(out, exist_ok=True)
    od, gt, clouds, cones, imu = [], [], [], None, []
    recv = {"cloud": [], "odom": []}
    with AnyReader([Path(bag)], default_typestore=get_typestore(Stores.ROS2_HUMBLE)) as r:
        has_level = any(c.topic == "/mapping/points_level" for c in r.connections)
        for con, t_rec, raw in r.messages():
            topic = con.topic.lstrip("/")
            # bags a partir de 23/10: INS do sbg_mock/SBG em /imu/*, e a nuvem que o
            # Cartographer usa e a nivelada (/mapping/points_level); fsdsLidar3D e crua
            if topic == "fsdsLidar3D" and has_level:
                continue
            topic = {"imu/odometry": "fsdsOdometry", "imu/data": "fsdsImu",
                     "mapping/points_level": "fsdsLidar3D"}.get(topic, topic)
            if topic not in ("fsdsLidar3D", "fsdsOdometry", "gt/odom", "gt/cones", "fsdsImu"):
                continue
            m = r.deserialize(raw, con.msgtype)
            if topic == "gt/cones":
                a = np.asarray(m.data, float)
                if a.size and a.size % 3 == 0:
                    cones = a.reshape(-1, 3)
                continue
            st = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            if topic == "fsdsImu":
                a, w = m.linear_acceleration, m.angular_velocity
                imu.append((st, a.x, a.y, a.z, w.x, w.y, w.z))
                continue
            if topic == "fsdsLidar3D":
                p = np.frombuffer(bytes(m.data), np.float32).reshape(-1, m.point_step // 4)[:, :3]
                clouds.append((st, p.copy()))
                recv["cloud"].append(t_rec * 1e-9 - st)
            else:
                pp = m.pose.pose
                row = (st, pp.position.x, pp.position.y, yaw(pp.orientation))
                (od if topic == "fsdsOdometry" else gt).append(row)
                if topic == "fsdsOdometry":
                    recv["odom"].append(t_rec * 1e-9 - st)
    od.sort(); gt.sort(); clouds.sort(key=lambda c: c[0])
    np.savetxt(os.path.join(out, "odom.csv"), np.array(od), fmt="%.4f", delimiter=",")
    np.savetxt(os.path.join(out, "gt.csv"), np.array(gt), fmt="%.4f", delimiter=",")
    if imu:
        imu.sort()
        np.savetxt(os.path.join(out, "imu.csv"), np.array(imu), fmt="%.5f", delimiter=",")
    if cones is not None:
        np.save(os.path.join(out, "cones.npy"), cones)
    band = []
    with open(os.path.join(out, "clouds.bin"), "wb") as f:
        for st, p in clouds:
            f.write(struct.pack("<di", st, len(p)))
            f.write(np.ascontiguousarray(p, np.float32).tobytes())
            z = p[:, 2] + 0.55
            band.append(int(((z > 0.05) & (z < 0.6)).sum()))
    ct = np.array([c[0] for c in clouds])
    lines = [
        f"nuvens {len(clouds)}  ({len(clouds) / max(ct[-1] - ct[0], 1e-6):.1f} Hz)",
        f"intervalo entre nuvens: med {1e3 * np.median(np.diff(ct)):.0f} ms  max {1e3 * np.diff(ct).max():.0f} ms  "
        f"repetidas/para tras {(np.diff(ct) <= 0).sum()}",
        f"odometria {len(od)}  gt {len(gt)}  cones {0 if cones is None else len(cones)}",
        f"faixa min_z..max_z: mediana {np.median(band):.0f}  p95 {np.percentile(band, 95):.0f}  max {max(band)}",
        f"chegada - carimbo: nuvem med {1e3 * np.median(recv['cloud']):.0f} ms, odom med {1e3 * np.median(recv['odom']):.0f} ms",
    ]
    open(os.path.join(out, "stats.txt"), "w").write("\n".join(lines) + "\n")
    print("\n".join(lines))


if __name__ == "__main__":
    main(*sys.argv[1:])
