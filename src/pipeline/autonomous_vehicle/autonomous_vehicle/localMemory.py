"""Memoria curta de cones para o planejador LOCAL (frame odom).

No EXPLORE o PathPlanner via so os cones do frame atual. Com a percepcao
real (~2-3 cones por frame a 12 m, ~4 Hz) muitos frames ficam com 0-2 cones
e a rota some ou pula (run 20261208_133029: cones derrubados num S). Aqui
as deteccoes ate MAX_RANGE entram num mapinha no frame odom, com a pose
odom NO CARIMBO da captura, e a cada frame o planejador recebe, na pose odom
ATUAL:

  (a) landmarks vistos NESTE frame: posicao media (peso 1/sigma^2, como o
      ConeMapper), cor pelo voto (empate -> cor desta deteccao), a frente;
  (b) landmarks fora do frame, vistos nos ultimos window_s, com >= MIN_HITS
      deteccoes, cor pelo voto (empate -> fica de fora), a frente e a menos
      de MAX_RANGE do carro;
  (c) deteccoes do frame alem de MAX_RANGE: projetadas da captura para a
      pose atual; descartadas se cairem a menos de ASSOC_DIST de (a)/(b).

Nao mexe no mapa global (ConeMapper) nem na deteccao de volta: so muda a
entrada do PathPlanner. Classe pura, sem ROS (CarNode e simulador 2D).

Convencoes (frames.py): local [lateral (+DIREITA), frente, classe];
odom REP-103 (x, y, yaw anti-horario).

Tempo: o Mission passa o seu t (Telemetry.clock = relogio de PAREDE no
CarNode). A janela e o teste de salto ficam em segundos de parede: o replay
da memoria exige `rodar_replay.sh --rate 1` (com --rate 2 a janela vira 10 s de bag).
"""
import math

import numpy as np

from .coneMapper import ASSOC_DIST, MEAS_STD_BASE, MEAS_STD_PER_M, N_CLASSES
from .frames import car_to_world, world_to_car, wrap_angle

MAX_RANGE = 12.0          # m: so deteccoes ate isso entram na memoria (= MAX_MAP_RANGE)
MIN_HITS = 2              # deteccoes para um cone FORA do frame atual entrar na rota
# salto de odom (correcao GNSS da INS, reinicio): limpa a memoria
JUMP_EXTRA_M = 1.0        # m alem do deslocamento esperado v*dt*JUMP_V_FACTOR
JUMP_V_FACTOR = 1.5
JUMP_YAW_DEG = 20.0       # graus, mais JUMP_YAW_RATE_DPS*dt
JUMP_YAW_RATE_DPS = 90.0


class LocalConeMemory:
    def __init__(self, window_s, max_range=MAX_RANGE, assoc_dist=ASSOC_DIST, min_hits=MIN_HITS):
        self.window_s = float(window_s)
        self.max_range = max_range
        self.assoc_dist = assoc_dist
        self.min_hits = min_hits
        self.resets = 0
        self._clear()
        self.prev_pose = None
        self.prev_t = None

    def _clear(self):
        self.pos = np.empty((0, 2))              # x, y no frame odom
        self.wsum = np.empty(0)
        self.votes = np.empty((0, N_CLASSES))
        self.hits = np.empty(0, dtype=int)
        self.last_t = np.empty(0)
        self.frame_cls = np.full(0, -1, dtype=int)   # classe da deteccao NESTE frame (-1 = nao visto)

    def __len__(self):
        return len(self.pos)

    # ------------------------------------------------------------------
    def update(self, cones, pose_meas, t, speed=None):
        """Integra um frame. cones (N,3) local; pose_meas = pose odom no
        carimbo da captura (None -> o frame nao entra). Retorna True se a
        memoria foi limpa por salto de odom."""
        reset = False
        if pose_meas is not None:
            if self.prev_pose is not None and self.prev_t is not None:
                dt = max(0.0, t - self.prev_t)
                v = abs(speed) if speed is not None else 0.0
                d = math.hypot(pose_meas[0] - self.prev_pose[0], pose_meas[1] - self.prev_pose[1])
                dyaw = abs(float(wrap_angle(pose_meas[2] - self.prev_pose[2])))
                if (d > v * dt * JUMP_V_FACTOR + JUMP_EXTRA_M
                        or dyaw > math.radians(JUMP_YAW_DEG + JUMP_YAW_RATE_DPS * dt)):
                    self._clear()
                    self.resets += 1
                    reset = True
            self.prev_pose, self.prev_t = tuple(pose_meas), t
        # esquece o que ficou velho
        keep = self.last_t >= t - self.window_s
        if not keep.all():
            self.pos, self.wsum, self.votes = self.pos[keep], self.wsum[keep], self.votes[keep]
            self.hits, self.last_t = self.hits[keep], self.last_t[keep]
        self.frame_cls = np.full(len(self.pos), -1, dtype=int)

        c = np.asarray(cones, dtype=float).reshape(-1, 3) if np.size(cones) else np.empty((0, 3))
        if pose_meas is None or not len(c):
            return reset
        rng = np.hypot(c[:, 0], c[:, 1])
        near = rng <= self.max_range
        if not near.any():
            return reset
        c, rng = c[near], rng[near]
        world = car_to_world(c[:, :2], pose_meas)
        cls = np.clip(c[:, 2].astype(int), 0, N_CLASSES - 1)
        w = 1.0 / (MEAS_STD_BASE + MEAS_STD_PER_M * rng) ** 2
        used = np.zeros(len(self.pos), dtype=bool)
        for i in np.argsort(rng):                # mais perto (mais preciso) primeiro
            z = world[i]
            j = -1
            if len(self.pos):
                d = np.hypot(self.pos[:, 0] - z[0], self.pos[:, 1] - z[1])
                d[used] = np.inf                 # 1 deteccao por landmark por frame
                k = int(np.argmin(d))
                if d[k] < self.assoc_dist:
                    j = k
            if j < 0:
                self.pos = np.vstack([self.pos, z])
                self.wsum = np.append(self.wsum, w[i])
                v = np.zeros((1, N_CLASSES)); v[0, cls[i]] = 1
                self.votes = np.vstack([self.votes, v])
                self.hits = np.append(self.hits, 1)
                self.last_t = np.append(self.last_t, t)
                self.frame_cls = np.append(self.frame_cls, cls[i])
                used = np.append(used, True)
            else:
                W = self.wsum[j] + w[i]
                self.pos[j] = (self.pos[j] * self.wsum[j] + z * w[i]) / W
                self.wsum[j] = W
                self.votes[j, cls[i]] += 1
                self.hits[j] += 1
                self.last_t[j] = t
                self.frame_cls[j] = cls[i]
                used[j] = True
        return reset

    # ------------------------------------------------------------------
    def _classes(self):
        """Cor pelo voto; empate -> cor da deteccao deste frame, ou -1 (fora)."""
        if not len(self.votes):
            return np.empty(0, dtype=int)
        best = self.votes.argmax(axis=1)
        top = self.votes.max(axis=1)
        tie = (self.votes == top[:, None]).sum(axis=1) > 1
        seen = self.frame_cls >= 0
        return np.where(tie, np.where(seen, self.frame_cls, -1), best)

    def plan_cones(self, cones_frame, pose_meas, pose_now, t):
        """Cones [lateral, frente, classe] para o PathPlanner na pose odom
        ATUAL, e (n_mem, n_far). Sem pose_now -> o frame cru, como hoje."""
        c = np.asarray(cones_frame, dtype=float).reshape(-1, 3) if np.size(cones_frame) else np.empty((0, 3))
        if pose_now is None:
            return c, 0, 0
        out = np.empty((0, 3))
        n_mem = 0
        if len(self.pos):
            cls = self._classes()
            seen = self.frame_cls >= 0
            fresh = self.last_t >= t - self.window_s
            ok_mem = (~seen) & fresh & (self.hits >= self.min_hits)
            sel = (seen | ok_mem) & (cls >= 0)
            if sel.any():
                loc = world_to_car(self.pos[sel], pose_now)
                ahead = loc[:, 1] > 0.0
                close = np.hypot(loc[:, 0], loc[:, 1]) < self.max_range
                keep = ahead & (seen[sel] | close)
                out = np.column_stack([loc[keep], cls[sel][keep]])
                n_mem = int((keep & ~seen[sel]).sum())
        # (c) deteccoes do frame alem do alcance da memoria: captura -> agora
        n_far = 0
        if len(c):
            far = c[np.hypot(c[:, 0], c[:, 1]) > self.max_range]
            if len(far):
                if pose_meas is not None:
                    far = np.column_stack([world_to_car(car_to_world(far[:, :2], pose_meas), pose_now),
                                           far[:, 2]])
                if len(out):
                    d = np.hypot(far[:, None, 0] - out[None, :, 0], far[:, None, 1] - out[None, :, 1])
                    far = far[d.min(axis=1) >= self.assoc_dist]
                n_far = len(far)
                out = np.vstack([out, far]) if len(far) else out
        return out, n_mem, n_far
