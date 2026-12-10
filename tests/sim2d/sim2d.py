#!/usr/bin/env python3
"""Simulador 2D leve para testes em massa do pipeline de Mapeamento.

Roda o MESMO codigo do CarNode (autonomous_vehicle.core.Mission: mapa de
cones, detector de volta, EXPLORE->TRACK, planner local e global, pure
pursuit + PID). So substitui o mundo:

  pista     : laco fechado aleatorio (raio variavel), cones azuis a
              esquerda / amarelos a direita a cada ~3-5 m, laranjas na largada
  veiculo   : bicicleta cinematica no pawn center (L=1.55 m, 25 graus),
              atraso de esterco, aceleracao/frenagem/arrasto, limite de
              aderencia lateral (escorrega para fora se v^2*kappa > mu*g)
  percepcao : geometria REAL do Lidar1 do settings.json em uso (0.55 m de
              altura, 32 feixes em +-15 graus -> ve cones de ~0.9 m em diante),
              FOV da camera, prob. de deteccao do YOLO caindo com a
              distancia, troca de cor, ruido de distancia/angulo, falsos
              positivos, latencia de 1 frame
  odometria : integra velocidade/yaw-rate com erro de escala, bias e ruido
              (mesmo modelo do fsdsBridge)
  SLAM      : o Cartographer NAO roda aqui. A pose `map` vem de um modelo:
                none  -> map = odom (sem SLAM: pior caso)
                lc    -> deriva reduzida (scan matching) + correcao em salto
                         quando o carro volta a um trecho ja visto (loop
                         closure), como o Cartographer faz
                ideal -> map = real + ruido pequeno (SLAM perfeito: melhor caso)

Saida por corrida: <out>/<run_id>/carNode.jsonl (eventos do pipeline, os
mesmos do FSDS) e sim2d.jsonl (ground truth: pose real, cones reais,
cone derrubado, saida de pista, cruzamento real da linha de chegada).

Uso: python3 sim2d.py --out runs_sim --runs 120 --laps 12 --jobs 2
     --planner '{"safety_margin": 0.5}'  -> PlannerParams de todas as corridas
     (padrao {} = valores padrao). Comparar valores: mesmo comando e mesma --seed
     (mesmas pistas), --out diferente.

Por volta, o carNode.jsonl ganha lap_summary (lap, lap_time, doo_lap, doo_total,
fonte="sim2d"): os MESMOS campos que o bridge do FSDS grava. O run_start grava
planner (valores efetivos), commit, codigo_alterado e mapa (sim2d_<track_seed>); o
run_end, o doo final e doo_apos_ultima_volta (cones da volta incompleta).
"""
import argparse
import dataclasses
import json
import math
import os
import subprocess
import sys
import time
from multiprocessing import Pool

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))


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
for cand in (os.path.join(ROOT, "src", "pipeline", "autonomous_vehicle"),):
    if os.path.isdir(os.path.join(cand, "autonomous_vehicle")):
        sys.path.insert(0, os.path.abspath(cand))
        break

from autonomous_vehicle.core import Mission            # noqa: E402
from autonomous_vehicle.planner_params import PlannerParams  # noqa: E402
from autonomous_vehicle.telemetry import Telemetry     # noqa: E402
from autonomous_vehicle.frames import wrap_angle       # noqa: E402

DT_PHYS = 0.02          # s, integracao do veiculo
PERC_HZ = 10            # Hz, percepcao + pipeline (como no FSDS)
LIDAR_H = 0.55
CONE_H = 0.325
# Lidar1 do settings.json em uso: 32 feixes de -15 a +15 graus. So os que
# descem acertam cone; espacamento ~0.97 grau -> cobertura continua.
LIDAR_BEAMS_DEG = tuple(-15.0 + 30.0 * k / 31 for k in range(32) if -15.0 + 30.0 * k / 31 < 0)
CAR_HALF_L, CAR_HALF_W = 0.9, 0.5  # caixa de colisao do FSDS (180 x 100 cm)
CONE_R = 0.12


# ============================================================ pista
def make_track(rng):
    """Laco fechado aleatorio. Retorna dict com centro, bordas e cones."""
    for _ in range(200):
        R0 = rng.uniform(22, 42)
        th = np.linspace(0, 2 * np.pi, 2000, endpoint=False)
        r = np.full_like(th, R0)
        for k in range(2, 6):
            r += R0 * rng.uniform(0, 0.22 / (k - 1)) * np.cos(k * th + rng.uniform(0, 2 * np.pi))
        xy = np.column_stack([r * np.cos(th), r * np.sin(th)])
        seg = np.linalg.norm(np.diff(np.vstack([xy, xy[:1]]), axis=0), axis=1)
        s = np.concatenate([[0], np.cumsum(seg)])
        L = s[-1]
        n = int(L / 0.5)
        si = np.linspace(0, L, n, endpoint=False)
        loop = np.vstack([xy, xy[:1]])
        c = np.column_stack([np.interp(si, s, loop[:, 0]), np.interp(si, s, loop[:, 1])])
        kappa = _curv(c)
        width = rng.uniform(3.2, 4.0)
        if np.max(np.abs(kappa)) > 1.0 / (width / 2 + 3.5):   # raio interno minimo ~3.5 m
            continue
        if rng.random() < 0.5:                                 # sentido horario/anti-horario
            c = c[::-1].copy()
        return _place_cones(c, width, rng)
    raise RuntimeError("nao gerou pista")


def _curv(p):
    a, b = np.roll(p, 1, 0), np.roll(p, -1, 0)
    d1, d2 = (b - a) / 2, b - 2 * p + a
    return (d1[:, 0] * d2[:, 1] - d1[:, 1] * d2[:, 0]) / np.maximum(np.linalg.norm(d1, axis=1) ** 3, 1e-9)


def _place_cones(c, width, rng):
    t = np.roll(c, -1, 0) - np.roll(c, 1, 0)
    t /= np.linalg.norm(t, axis=1)[:, None]
    nrm = np.column_stack([-t[:, 1], t[:, 0]])           # esquerda do sentido de percurso
    left, right = c + nrm * width / 2, c - nrm * width / 2
    kappa = np.abs(_curv(c))
    cones = []
    for border, cls in ((left, 0), (right, 1)):
        acc, last = 0.0, None
        for i in range(len(c)):
            if last is not None:
                acc += np.linalg.norm(border[i] - border[last])
            spacing = 3.0 if kappa[i] > 0.05 else 4.5
            if last is None or acc >= spacing:
                cones.append([border[i, 0], border[i, 1], cls])
                acc, last = 0.0, i
            else:
                last = i
    # laranjas grandes na linha de largada (s = 4 m)
    i0 = 8
    for side in (+1, -1):
        for ds in (-0.4, 0.4):
            p = c[i0] + nrm[i0] * side * (width / 2 + 0.0) + t[i0] * ds
            cones.append([p[0], p[1], 2])
    cones = np.array(cones)
    # remove cones da cor errada colados (bordas em curva fechada)
    return {"center": c, "tangent": t, "normal": nrm, "width": width,
            "cones": cones, "length": float(len(c) * 0.5)}


# ============================================================ veiculo
class Vehicle:
    L = 1.55
    LR = 0.775
    MAX_STEER = math.radians(25.0)
    STEER_TAU = 0.08
    MU_G = 1.3 * 9.81

    def __init__(self, x, y, yaw):
        self.x, self.y, self.yaw = x, y, yaw
        self.v = 0.0
        self.delta = 0.0
        self.wz = 0.0
        self.vlat = 0.0

    # ganhos longitudinais: padrao antigo do sim2d; "fsds" = medidos no
    # FSDS (run 20261010_024544: ~25 m/s^2 por throttle, ~12 por freio)
    ACC_THR, ACC_BRK = 9.0, 11.0

    def step(self, steer, thr, brk, dt):
        target = float(np.clip(steer, -1, 1)) * self.MAX_STEER
        self.delta += (target - self.delta) * min(1.0, dt / self.STEER_TAU)
        acc = (self.ACC_THR * thr - self.ACC_BRK * brk - 0.004 * self.v ** 2
               - (0.3 if self.v > 0.05 else 0))
        self.v = max(0.0, self.v + acc * dt)
        # FSDS: steering +1 = direita -> yaw-rate negativo (REP-103)
        beta = math.atan(self.LR / self.L * math.tan(-self.delta))
        wz = self.v * math.cos(beta) * math.tan(-self.delta) / self.L
        lim = self.MU_G / max(self.v, 0.5)            # limite de aderencia
        slip = abs(wz) > lim
        wz = float(np.clip(wz, -lim, lim))
        self.wz = wz
        self.vlat = self.v * math.sin(beta)
        self.yaw = wrap_angle(self.yaw + wz * dt)
        h = self.yaw + beta
        self.x += self.v * math.cos(h) * dt
        self.y += self.v * math.sin(h) * dt
        return slip


# ============================================================ sensores
class Odometry:
    def __init__(self, pose, rng, scale_err, gyro_bias_dps, speed_noise=0.05, gyro_noise_dps=0.2):
        self.p = list(pose)
        self.rng = rng
        self.scale = 1 + scale_err
        self.bias = math.radians(gyro_bias_dps)
        self.sv, self.sw = speed_noise, math.radians(gyro_noise_dps)

    def step(self, v, vlat, wz, dt):
        vm = v * self.scale + self.rng.normal(0, self.sv)
        wm = wz + self.bias + self.rng.normal(0, self.sw)
        self.p[2] = wrap_angle(self.p[2] + wm * dt)
        c, s = math.cos(self.p[2]), math.sin(self.p[2])
        self.p[0] += (vm * c - vlat * s) * dt
        self.p[1] += (vm * s + vlat * c) * dt
        return tuple(self.p)


def lidar_visible(r):
    """O feixe do Lidar1 atinge o corpo do cone nessa distancia?"""
    for b in LIDAR_BEAMS_DEG:
        z = LIDAR_H + r * math.tan(math.radians(b))
        if 0.0 <= z <= CONE_H:
            return True
    return False


class Perception:
    def __init__(self, rng, prm):
        self.rng = rng
        self.prm = prm

    def detect(self, pose, cones, track_center):
        x, y, yaw = pose
        c, s = math.cos(yaw), math.sin(yaw)
        dx, dy = cones[:, 0] - x, cones[:, 1] - y
        fwd = c * dx + s * dy
        left = -s * dx + c * dy
        fwd_l = fwd - 0.45                                   # distancia vista pelo LiDAR
        r = np.hypot(fwd_l, left)
        ang = np.degrees(np.arctan2(left, fwd_l))
        p = self.prm
        out = []
        for i in np.flatnonzero((fwd_l > 0.5) & (r < 20) & (np.abs(ang) < p["fov_half"])):
            if not lidar_visible(r[i]):
                continue
            pdet = p["p_det_near"] if r[i] < 10 else p["p_det_near"] - (r[i] - 10) * p["p_det_drop"]
            if self.rng.random() > pdet:
                continue
            cls = int(cones[i, 2])
            if cls in (0, 1) and self.rng.random() < p["p_swap"]:
                cls = 1 - cls
            # LiDAR mede a superficie (vies de -raio), ruido de distancia e angulo
            rr = r[i] - CONE_R * 0.7 + self.rng.normal(0, p["range_std"] + 0.005 * r[i])
            aa = math.radians(ang[i]) + self.rng.normal(0, math.radians(p["bearing_std_deg"]))
            lf, ll = rr * math.cos(aa) + 0.45, rr * math.sin(aa)
            out.append([-ll, lf, cls])                       # [lateral(+dir), frente]
        # falsos positivos (reflexos, cone de outra parte da pista)
        if self.rng.random() < p["p_false"]:
            out.append([self.rng.uniform(-6, 6), self.rng.uniform(3, 15), int(self.rng.integers(0, 2))])
        return np.array(out) if out else np.empty((0, 3))


# ============================================================ SLAM (modelo)
class SlamModel:
    """Pose `map` entregue ao pipeline (o Cartographer real nao roda aqui).

    lc: o SLAM tem sua propria "odometria corrigida por scan matching" --
    mesmo modelo da odometria, mas com 25% do erro de escala e do bias
    (scan-to-submap segura a deriva local). Quando o carro passa de novo
    por um trecho visto ha mais de 25 s, com prob. 0.6 por tentativa
    (min_score), uma otimizacao do grafo remove 90% do erro de uma vez --
    um SALTO na pose map, como a TF map->odom do Cartographer faz.
    """

    def __init__(self, mode, rng, pose0, scale_err, gyro_bias_dps):
        self.mode = mode
        self.rng = rng
        self.odo = Odometry(pose0, rng, 0.25 * scale_err, 0.25 * gyro_bias_dps,
                            speed_noise=0.02, gyro_noise_dps=0.05)
        self.visited = []
        self.last_lc = -1e9
        self.n_lc = 0

    def step_phys(self, v, vlat, wz, dt):
        if self.mode == "lc":
            self.odo.step(v, vlat, wz, dt)

    def step(self, gt_local, gt_world, t):
        """gt_local: pose real no frame map (origem na largada)."""
        if self.mode == "ideal":
            return (gt_local[0] + self.rng.normal(0, 0.05), gt_local[1] + self.rng.normal(0, 0.05),
                    gt_local[2] + self.rng.normal(0, math.radians(0.2))), None
        if self.mode == "none":
            return None, None          # chamador usa odom
        ev = None
        self.visited.append((gt_world[0], gt_world[1], t))
        if t - self.last_lc > 3.0 and len(self.visited) > 50:
            old = np.array([(vx, vy) for vx, vy, vt in self.visited if t - vt > 25.0])
            if len(old) and np.min(np.hypot(old[:, 0] - gt_world[0], old[:, 1] - gt_world[1])) < 3.0:
                if self.rng.random() < 0.6:
                    p = self.odo.p
                    e = np.array([p[0] - gt_world[0], p[1] - gt_world[1], wrap_angle(p[2] - gt_world[2])])
                    before = float(np.hypot(e[0], e[1]))
                    e *= 0.1
                    self.odo.p = [gt_world[0] + e[0], gt_world[1] + e[1], wrap_angle(gt_world[2] + e[2])]
                    self.last_lc = t
                    self.n_lc += 1
                    ev = {"err_before_m": before, "err_after_m": float(np.hypot(e[0], e[1]))}
        return tuple(self.odo.p), ev    # em coordenadas do mundo -> chamador converte

    def peek(self, gt_local):
        """Pose map atual SEM rodar a logica de loop closure (laco de controle)."""
        if self.mode == "ideal":
            return (gt_local[0] + self.rng.normal(0, 0.05), gt_local[1] + self.rng.normal(0, 0.05),
                    gt_local[2] + self.rng.normal(0, math.radians(0.2)))
        if self.mode == "none":
            return None
        return tuple(self.odo.p)


# ============================================================ corrida
def run_one(cfg):
    rng = np.random.default_rng(cfg["seed"])
    trk = make_track(np.random.default_rng(cfg["track_seed"]))
    out = os.path.join(cfg["out"], cfg["run_id"])
    os.makedirs(out, exist_ok=True)
    clock = {"t": 0.0}
    ck = lambda: clock["t"]
    tele = Telemetry("carNode", run_dir=out, clock=ck, console=False)
    gtl = Telemetry("sim2d", run_dir=out, clock=ck, console=False)

    c0, t0 = trk["center"][0], trk["tangent"][0]
    yaw0 = math.atan2(t0[1], t0[0])
    car = Vehicle(c0[0] - 2 * t0[0], c0[1] - 2 * t0[1], yaw0)
    if cfg.get("plant") == "fsds":
        car.ACC_THR, car.ACC_BRK = 25.0, 12.0
    odo = Odometry((car.x, car.y, car.yaw), rng, cfg["odom_scale_err"], cfg["gyro_bias_dps"])
    perc = Perception(rng, cfg["perc"])
    slam = SlamModel(cfg["slam"], rng, (car.x, car.y, car.yaw), cfg["odom_scale_err"],
                     cfg["gyro_bias_dps"])
    planner = _planner_params(cfg)
    mission = Mission(tele, planner_params=planner)
    # o frame odom/map nasce na pose inicial do carro (como no FSDS)
    org = (car.x, car.y, car.yaw)

    def to_local(p):
        dx, dy = p[0] - org[0], p[1] - org[1]
        c, s = math.cos(org[2]), math.sin(org[2])
        return (c * dx + s * dy, -s * dx + c * dy, wrap_angle(p[2] - org[2]))

    P = np.array([to_local((x, y, 0))[:2] for x, y in trk["cones"][:, :2]])
    gt_cones_local = np.column_stack([P, trk["cones"][:, 2]])
    center_local = np.array([to_local((x, y, 0))[:2] for x, y in trk["center"]])
    # planner = os valores EFETIVOS (como o run_start do CarNode), nao so o que mudou
    tele.event("run_start", sim=True, **{k: v for k, v in cfg.items() if k not in ("out", "planner")},
               planner=dataclasses.asdict(planner))
    gtl.event("gt_track", cones=np.round(gt_cones_local, 3).tolist(), n=len(gt_cones_local),
              center=np.round(center_local[::4], 2).tolist(), width=trk["width"],
              length=trk["length"])

    steer = thr = brk = 0.0
    hit = np.zeros(len(trk["cones"]), dtype=bool)
    perc_hz = cfg.get("perc_hz", PERC_HZ)
    n_steps_perc = int(round(1.0 / perc_hz / DT_PHYS))
    ctrl_hz = cfg.get("ctrl_hz", 0)
    n_steps_ctrl = int(round(1.0 / ctrl_hz / DT_PHYS)) if ctrl_hz else 0
    if ctrl_hz:
        mission.track_timer = True
    delay = cfg.get("act_delay", 0.0)          # atraso dos atuadores (s)
    cmd_q = []                                 # (t_aplica, steer, thr, brk)
    act = (0.0, 0.0, 0.0)
    rebuild_period = cfg.get("rebuild_period", 0)
    last_rebuild = 0.0

    def command(c):
        cmd_q.append((clock["t"] + delay, *c))
    pending = None                        # deteccao com 1 frame de latencia
    pending_pose = None
    last_idx, gt_laps, gt_lap_t = len(trk["center"]) - 4, 0, 0.0
    doo_lap = 0                           # cones derrubados na volta em curso
    stuck_t, result, max_off = 0.0, "max_time", 0.0
    off_track_t = 0.0
    k = 0
    T_MAX = cfg["laps"] * trk["length"] / 2.5 + 120
    while clock["t"] < T_MAX:
        while cmd_q and cmd_q[0][0] <= clock["t"] + 1e-9:
            act = cmd_q.pop(0)[1:]
        slip = car.step(*act, DT_PHYS)
        od = odo.step(car.v, car.vlat, car.wz, DT_PHYS)
        slam.step_phys(car.v, car.vlat, car.wz, DT_PHYS)
        clock["t"] += DT_PHYS
        k += 1
        gt = (car.x, car.y, car.yaw)

        # --- verdade: progresso, cones derrubados, saida de pista
        idx = _nearest(trk["center"], gt, last_idx)
        n = len(trk["center"])
        if last_idx > 0.9 * n and idx < 0.1 * n and clock["t"] > 10.0:
            # (ignora o 1o cruzamento: o carro nasce 2 m antes do indice 0)
            gt_laps += 1
            gtl.event("gt_lap", lap=gt_laps, lap_time=clock["t"] - gt_lap_t)
            # mesmo evento do bridge do FSDS (src/simulacao/mapping_simulacao/lap_summary.py); aqui a
            # contagem por volta e exata (cada cone_hit ja sabe a volta)
            tele.event("lap_summary", lap=gt_laps, lap_time=clock["t"] - gt_lap_t,
                       doo_lap=doo_lap, doo_total=int(hit.sum()), fonte="sim2d")
            doo_lap = 0
            gt_lap_t = clock["t"]
        last_idx = idx
        off = abs(float(np.dot(np.array(gt[:2]) - trk["center"][idx], trk["normal"][idx])))
        max_off = max(max_off, off)
        new_hits = _cone_hits(trk["cones"], gt) & ~hit
        if new_hits.any():
            hit |= new_hits
            doo_lap += int(new_hits.sum())
            for j in np.flatnonzero(new_hits):
                gtl.event("cone_hit", cone=int(j), cls=int(trk["cones"][j, 2]), lap=gt_laps + 1)
        if off > trk["width"] / 2 + CAR_HALF_W:
            off_track_t += DT_PHYS
            if off_track_t > 0.5 and off > trk["width"] / 2 + 2.5:
                result = "off_track"
                gtl.event("off_track", off_m=off, lap=gt_laps + 1, v=car.v)
                break
        else:
            off_track_t = 0.0

        # --- laco de controle do TRACK (timer proprio, como no CarNode)
        if n_steps_ctrl and k % n_steps_ctrl == 0 and mission.mode == "TRACK":
            lgt_c, lod_c = to_local(gt), to_local(od)
            pc = slam.peek(lgt_c)
            pc = lod_c if pc is None else (to_local(pc) if cfg["slam"] == "lc" else pc)
            cmd = mission.control_step(pc, car.v, 1.0 / ctrl_hz, clock["t"])
            if cmd is not None:
                command(cmd)
        # --- reconstrucao periodica no TRACK (imita o loop closure do CarNode)
        if (rebuild_period and mission.mode == "TRACK"
                and clock["t"] - last_rebuild > rebuild_period):
            last_rebuild = clock["t"]
            mission._try_build(clock["t"], reason="loop_closure")

        if k % n_steps_perc:
            continue
        # --- pipeline a 10 Hz
        lgt, lod = to_local(gt), to_local(od)
        pm, lc_ev = slam.step(lgt, gt, clock["t"])
        if pm is None:
            pm = lod
        elif cfg["slam"] == "lc":
            pm = to_local(pm)
        if lc_ev:
            gtl.event("loop_closure", **lc_ev)
        cones = pending if pending is not None else np.empty((0, 3))
        meas_pose = pending_pose if cfg.get("stamped", True) else None
        pending = perc.detect(gt, trk["cones"], trk["center"])
        pending_pose = pm                    # pose map no instante da captura
        cmd = mission.step(cones, pm, lod, car.v, 1.0 / perc_hz, clock["t"],
                           pose_meas=meas_pose)
        track_owned = (getattr(mission, "track_timer", False) and mission.mode == "TRACK"
                       and getattr(mission, "last_source", "local") == "global")
        if not track_owned:
            command(cmd)
        gtl.event("gt", gt=[round(v, 3) for v in lgt], od=[round(v, 3) for v in lod],
                  pm=[round(v, 3) for v in pm], v=round(car.v, 2), off=round(off, 2),
                  slip=bool(slip), lap=gt_laps + 1)

        if car.v < 0.3 and clock["t"] > 10:
            stuck_t += 1.0 / perc_hz
            if stuck_t > 8:
                result = "stuck"
                break
        else:
            stuck_t = 0.0
        if gt_laps >= cfg["laps"]:
            result = "completed"
            break

    gtl.event("run_end", result=result, gt_laps=gt_laps, t=clock["t"], doo=int(hit.sum()),
              max_off=max_off, n_lc=slam.n_lc, mode=mission.mode, det_laps=mission.lap_count)
    # como o run_end do bridge do FSDS: doo final e os cones da volta incompleta
    # (sem lap_summary). Soma dos doo_lap + doo_apos_ultima_volta = doo
    tele.event("run_end", laps=mission.lap_count, mode=mission.mode, result=result,
               doo=int(hit.sum()), doo_apos_ultima_volta=doo_lap)
    tele.close(); gtl.close()
    return cfg["run_id"], result, gt_laps, mission.lap_count


def _nearest(center, p, hint):
    n = len(center)
    idx = (hint + np.arange(-20, 60)) % n
    d = np.hypot(center[idx, 0] - p[0], center[idx, 1] - p[1])
    j = idx[int(np.argmin(d))]
    if d.min() > 6:  # perdeu o hint (saiu muito)
        d = np.hypot(center[:, 0] - p[0], center[:, 1] - p[1])
        j = int(np.argmin(d))
    return int(j)


def _cone_hits(cones, pose):
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    dx, dy = cones[:, 0] - x, cones[:, 1] - y
    lx, ly = c * dx + s * dy, -s * dx + c * dy
    return (np.abs(lx) < CAR_HALF_L + CONE_R) & (np.abs(ly) < CAR_HALF_W + CONE_R)


# ============================================================ main
def _codigo():
    """(commit, codigo_alterado) do repo, como o rodar_simulacao.sh: um run com
    mudanca nao commitada nao e reproduzivel pelo commit. Fora do git:
    ("desconhecido", None)."""
    def git(*a):
        return subprocess.run(["git", "-C", ROOT, *a], capture_output=True,
                              text=True, check=True).stdout.strip()
    try:
        return git("rev-parse", "--short", "HEAD"), bool(git("status", "--porcelain"))
    except (OSError, subprocess.CalledProcessError):
        return "desconhecido", None


def _planner_params(cfg):
    """PlannerParams da corrida (cfg["planner"]: dicionario, vazio = padrao). Valor
    recusado pelo __post_init__ ou chave desconhecida: erro claro com o run_id."""
    try:
        return PlannerParams(**cfg.get("planner", {}))
    except (TypeError, ValueError) as e:
        raise ValueError(f"{cfg.get('run_id')}: planner invalido {cfg.get('planner')}: {e}") from None


def build_configs(args):
    rng = np.random.default_rng(args.seed)
    cfgs = []
    slam_modes = args.slam.split(",")
    n_tracks = int(math.ceil(args.runs / len(slam_modes)))
    for ti in range(n_tracks):
        tseed = int(rng.integers(1e9))
        noise = rng.uniform(0, 1)       # 0 = sensor bom, 1 = sensor ruim
        perc = {
            "fov_half": 55.0,          # ZED_RGB FOV 110
            "p_det_near": 0.95 - 0.15 * noise,
            "p_det_drop": 0.03,
            "p_swap": 0.005 + 0.03 * noise,
            "range_std": 0.03 + 0.10 * noise,
            "bearing_std_deg": 0.3 + 1.2 * noise,
            "p_false": 0.02 + 0.10 * noise,
        }
        odom_scale = rng.uniform(-0.02, 0.02)
        gyro = rng.uniform(-0.25, 0.25)
        for sm in slam_modes:
            cfgs.append({"run_id": f"t{ti:03d}_{sm}", "track_seed": tseed,
                         "seed": int(rng.integers(1e9)), "slam": sm, "laps": args.laps,
                         "noise_level": round(noise, 3), "perc": perc,
                         "odom_scale_err": round(odom_scale, 4),
                         "gyro_bias_dps": round(gyro, 3), "out": args.out,
                         "stamped": not args.unstamped, "plant": args.plant,
                         "perc_hz": args.perc_hz, "ctrl_hz": args.ctrl_hz,
                         "act_delay": args.act_delay, "rebuild_period": args.rebuild_period,
                         "planner": dict(args.planner)})
    return cfgs[:max(args.runs, len(slam_modes))]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default="runs_sim")
    ap.add_argument("--runs", type=int, default=120)
    ap.add_argument("--laps", type=int, default=12)
    ap.add_argument("--jobs", type=int, default=os.cpu_count())
    ap.add_argument("--slam", default="none,lc,ideal")
    ap.add_argument("--seed", type=int, default=2026)
    ap.add_argument("--unstamped", action="store_true",
                    help="mapa usa a pose ATUAL (sem compensar a latencia da percepcao)")
    ap.add_argument("--plant", default="sim2d", help="sim2d | fsds (ganhos medidos no FSDS)")
    ap.add_argument("--perc-hz", type=float, default=PERC_HZ, help="taxa da percepcao (FSDS ~4.2)")
    ap.add_argument("--ctrl-hz", type=float, default=0, help="laco de controle do TRACK (0 = so nos cones)")
    ap.add_argument("--act-delay", type=float, default=0.0, help="atraso dos atuadores em s (FSDS ~0.15)")
    ap.add_argument("--rebuild-period", type=float, default=0, help="reconstroi a trajetoria a cada N s no TRACK")
    ap.add_argument("--planner", type=json.loads, default={},
                    help='PlannerParams em JSON, p.ex. \'{"safety_margin": 0.5}\' (padrao {} = valores padrao)')
    args = ap.parse_args()
    if not isinstance(args.planner, dict):
        sys.exit(f"--planner tem que ser um objeto JSON, veio {args.planner!r}")
    os.makedirs(args.out, exist_ok=True)
    cfgs = build_configs(args)
    commit, alterado = _codigo()          # uma vez: igual para todas as corridas
    for c in cfgs:                        # vao para o run_start (como no FSDS)
        c.update(commit=commit, codigo_alterado=alterado, mapa=f"sim2d_{c['track_seed']}")
    try:                                  # falha ANTES do Pool, nao no meio das corridas
        _planner_params(cfgs[0])
    except ValueError as e:
        sys.exit(f"ERRO: {e}")
    json.dump([{k: v for k, v in c.items() if k != "out"} for c in cfgs],
              open(os.path.join(args.out, "configs.json"), "w"), indent=1)
    t0 = time.time()
    with Pool(args.jobs) as pool:
        for i, (rid, res, gl, dl) in enumerate(pool.imap_unordered(run_one, cfgs), 1):
            print(f"[{i}/{len(cfgs)}] {rid}: {res} gt_laps={gl} det_laps={dl} ({time.time()-t0:.0f}s)", flush=True)


if __name__ == "__main__":
    main()
