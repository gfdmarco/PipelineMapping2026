"""Modelo do SBG Ellipse2-D (sem ROS): geodesia, UTM do driver, quaternions e
erros da INS. Usado pelo sbg_mock.py; testavel sem ROS.

O QUE E FATO E O QUE E HIPOTESE
-------------------------------
Fato (fonte do sbg_ros2_driver 3.4.0, message_wrapper.cpp / sbg_utm.cpp):
  * UTM: mesma formula (Chuck Gantz, WGS84) e mesma escolha de zona do driver
    -> utm_easting_northing() abaixo e uma traducao linha a linha.
  * /imu/odometry: posicao = UTM(lat, lon) - UTM(1o fix), orientacao = atitude
    do EKF em ENU com heading VERDADEIRO (nao em grade UTM).
Fato (SBG, "Performance specifications", Ellipse firmware v2.x, RMS, INS com
GNSS single point, terrestre):
  roll/pitch 0.1 deg | heading 0.2 deg | posicao horizontal 1.2 m |
  vertical 1.5 m | velocidade 0.05 m/s | GNSS 5 Hz |
  giro: bias in-run 8 deg/h, ARW 0.18 deg/sqrt(h) |
  acel: bias in-run 14 ug, ruido 57 ug/sqrt(Hz)
Hipotese (NAO esta no datasheet, parametros ajustaveis no YAML):
  * tempos de correlacao: erro de GNSS single point varia em minutos
    (POS_TAU_S = 60 s) e o EKF suaviza as correcoes (POS_SMOOTH_S = 10 s na
    horizontal, 15 s na vertical);
    atitude 30 s; bias do IMU 300 s.
  * como o EKF divide 1.2 m "horizontal" entre os eixos: 1.2/sqrt(2) por eixo.
Com POS_TAU_S = 60 e POS_SMOOTH_S = 10, a DERIVADA do erro de posicao da
~0.05 m/s (horizontal e vertical), que bate com o datasheet de velocidade: o erro de
velocidade e a derivada do erro de posicao (coerente, como num EKF real).
"""
import math

import numpy as np

# ---------------------------------------------------------------- WGS84 / UTM
WGS84_A = 6378137.0
WGS84_E = 0.0818191908
WGS84_E2 = WGS84_E * WGS84_E
UTM_K0 = 0.9996
GRAVITY = 9.80665


def utm_zone(lat, lon):
    """Igual a Utm::computeZoneNumber do driver."""
    lt = (lon + 180) - int((lon + 180) / 360) * 360 - 180
    z = int((lt + 180) / 6) + 1
    if 56.0 <= lat < 64.0 and 3.0 <= lt < 12.0:
        z = 32
    if 72.0 <= lat < 84.0:
        if 0.0 <= lt < 9.0:
            z = 31
        elif 9.0 <= lt < 21.0:
            z = 33
        elif 21.0 <= lt < 33.0:
            z = 35
        elif 33.0 <= lt < 42.0:
            z = 37
    return z


def utm_meridian_deg(zone):
    return (zone - 1) * 6 - 180 + 3


def utm_easting_northing(lat, lon, zone):
    """Traducao de Utm::computeEastingNorthing (sbg_utm.cpp)."""
    d2r = math.pi / 180.0
    lt = (lon + 180) - int((lon + 180) / 360) * 360 - 180
    lat_r, lon_r = lat * d2r, lt * d2r
    lon0_r = utm_meridian_deg(zone) * d2r
    ep2 = WGS84_E2 / (1 - WGS84_E2)
    n = WGS84_A / math.sqrt(1 - WGS84_E2 * math.sin(lat_r) ** 2)
    t = math.tan(lat_r) ** 2
    c = ep2 * math.cos(lat_r) ** 2
    a = math.cos(lat_r) * (lon_r - lon0_r)
    e2 = WGS84_E2
    m = WGS84_A * ((1 - e2 / 4 - 3 * e2 * e2 / 64 - 5 * e2 ** 3 / 256) * lat_r
                   - (3 * e2 / 8 + 3 * e2 * e2 / 32 + 45 * e2 ** 3 / 1024) * math.sin(2 * lat_r)
                   + (15 * e2 * e2 / 256 + 45 * e2 ** 3 / 1024) * math.sin(4 * lat_r)
                   - (35 * e2 ** 3 / 3072) * math.sin(6 * lat_r))
    east = UTM_K0 * n * (a + (1 - t + c) * a ** 3 / 6
                         + (5 - 18 * t + t * t + 72 * c - 58 * ep2) * a ** 5 / 120) + 500000.0
    north = UTM_K0 * (m + n * math.tan(lat_r) * (a * a / 2 + (5 - t + 9 * c + 4 * c * c) * a ** 4 / 24
                                                  + (61 - 58 * t + t * t + 600 * c - 330 * ep2) * a ** 6 / 720))
    if lat < 0:
        north += 10000000.0
    return east, north


def convergence_angle(lat, lon, zone):
    """Mesma formula do driver (rad)."""
    lr, lo = math.radians(lat), math.radians(lon)
    return math.atan(math.tan(lo - math.radians(utm_meridian_deg(zone))) * math.sin(lr))


def enu_to_geodetic(e, n, u, lat0, lon0, alt0):
    """ENU local (m) -> lat, lon (graus), alt (m). Plano tangente com os raios
    WGS84 de (lat0, lon0): erro << 1 mm numa pista de FS (< 1 km)."""
    s = math.sin(math.radians(lat0))
    rn = WGS84_A / math.sqrt(1 - WGS84_E2 * s * s)
    rm = WGS84_A * (1 - WGS84_E2) / (1 - WGS84_E2 * s * s) ** 1.5
    lat = lat0 + math.degrees(n / (rm + alt0))
    lon = lon0 + math.degrees(e / ((rn + alt0) * math.cos(math.radians(lat0))))
    return lat, lon, alt0 + u


# ---------------------------------------------------------------- quaternions
# convencao (x, y, z, w), como o geometry_msgs

def q_mul(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return np.array([aw * bx + ax * bw + ay * bz - az * by,
                     aw * by - ax * bz + ay * bw + az * bx,
                     aw * bz + ax * by - ay * bx + az * bw,
                     aw * bw - ax * bx - ay * by - az * bz])


def q_conj(q):
    return np.array([-q[0], -q[1], -q[2], q[3]])


def q_norm(q):
    q = np.asarray(q, float)
    return q / np.linalg.norm(q)


def q_to_R(q):
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def q_from_rpy(r, p, y):
    """Mesma convencao do tf2::Quaternion::setRPY (Z-Y-X)."""
    cr, sr = math.cos(r / 2), math.sin(r / 2)
    cp, sp = math.cos(p / 2), math.sin(p / 2)
    cy, sy = math.cos(y / 2), math.sin(y / 2)
    return np.array([sr * cp * cy - cr * sp * sy,
                     cr * sp * cy + sr * cp * sy,
                     cr * cp * sy - sr * sp * cy,
                     cr * cp * cy + sr * sp * sy])


def rpy_from_q(q):
    x, y, z, w = q
    r = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    p = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    yw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return r, p, yw


def body_rate(q_prev, q_now, dt):
    """Velocidade angular MEDIA no corpo entre duas atitudes (rad/s). E o que
    o SBG entrega como delta_angle (giro integrado no periodo, em rad/s)."""
    dq = q_mul(q_conj(q_prev), q_now)
    if dq[3] < 0:
        dq = -dq
    v = dq[:3]
    s = np.linalg.norm(v)
    if s < 1e-12:
        return np.zeros(3)
    return (2.0 * math.atan2(s, dq[3]) / dt) * v / s


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


# ---------------------------------------------------------------- erros
class GaussMarkov:
    """Processo de 1a ordem (OU) com desvio estacionario sigma e tempo tau,
    discretizado exato para dt variavel. Nasce na distribuicao estacionaria."""

    def __init__(self, sigma, tau, rng, n=1):
        self.sigma, self.tau, self.rng = float(sigma), float(tau), rng
        self.x = rng.normal(0.0, self.sigma, n) if self.sigma > 0 else np.zeros(n)

    def step(self, dt):
        if self.sigma <= 0:
            return self.x
        a = math.exp(-dt / self.tau)
        self.x = a * self.x + self.rng.normal(0.0, self.sigma * math.sqrt(1 - a * a), self.x.shape)
        return self.x


class SmoothError:
    """Erro de posicao do EKF com GNSS: OU (tau1, 'erro do GNSS') filtrado por
    um passa-baixa (tau2, 'suavizacao do EKF'). Limitado (nao deriva), suave
    e com derivada finita -> o erro de velocidade e a derivada deste erro.
    sigma = desvio estacionario de SAIDA (por eixo)."""

    def __init__(self, sigma, tau1, tau2, rng, n):
        self.tau2 = float(tau2)
        s1 = sigma * math.sqrt((tau1 + tau2) / tau1) if sigma > 0 else 0.0
        self.src = GaussMarkov(s1, tau1, rng, n)
        # comeca perto do regime (sem transitorio de ~tau2 na largada)
        self.e = self.src.x * (tau1 / (tau1 + tau2)) if sigma > 0 else np.zeros(n)
        self.rate = np.zeros(n)

    def step(self, dt):
        x = self.src.step(dt)
        a = math.exp(-dt / self.tau2)
        e_new = a * self.e + (1 - a) * x
        self.rate = (e_new - self.e) / dt if dt > 0 else np.zeros_like(self.e)
        self.e = e_new
        return self.e

    @staticmethod
    def rate_sigma(sigma, tau1, tau2):
        """Desvio da derivada do erro (= erro de velocidade), em regime."""
        s1 = sigma * math.sqrt((tau1 + tau2) / tau1)
        return s1 * math.sqrt(tau2 / (tau1 + tau2)) / tau2


class InsErrorModel:
    """Erros da saida do EKF (posicao, velocidade, atitude) e do IMU bruto."""

    def __init__(self, p, rng):
        self.p = p
        sh = p['pos_sigma_h_m'] / math.sqrt(2.0)          # horizontal RMS -> por eixo
        self.sig_pos = np.array([sh, sh, p['pos_sigma_v_m']])
        self.pos_h = SmoothError(sh, p['pos_tau_s'], p['pos_smooth_s'], rng, 2)
        self.pos_v = SmoothError(p['pos_sigma_v_m'], p['pos_tau_s'], p['pos_smooth_v_s'], rng, 1)
        d2r = math.pi / 180.0
        self.att = GaussMarkov(1.0, p['att_tau_s'], rng, 3)   # escala por eixo abaixo
        self.sig_att = np.array([p['roll_pitch_sigma_deg'], p['roll_pitch_sigma_deg'],
                                 p['heading_sigma_deg']]) * d2r
        self.gyro_bias = GaussMarkov(p['gyro_bias_dph'] * d2r / 3600.0, p['imu_bias_tau_s'], rng, 3)
        self.acc_bias = GaussMarkov(p['acc_bias_ug'] * 1e-6 * GRAVITY, p['imu_bias_tau_s'], rng, 3)
        self.arw = p['gyro_arw_dpsh'] * d2r / 60.0            # rad/sqrt(s)
        self.acc_nd = p['acc_noise_ug_rthz'] * 1e-6 * GRAVITY  # (m/s^2)/sqrt(Hz)
        self.rng = rng
        sv = SmoothError.rate_sigma(sh, p['pos_tau_s'], p['pos_smooth_s'])
        svz = SmoothError.rate_sigma(p['pos_sigma_v_m'], p['pos_tau_s'], p['pos_smooth_v_s'])
        self.sig_vel = np.array([sv, sv, svz])                # o que o EKF "reporta"

    def step(self, dt):
        eh = self.pos_h.step(dt)
        ev = self.pos_v.step(dt)
        e_pos = np.array([eh[0], eh[1], ev[0]])
        e_vel = np.array([self.pos_h.rate[0], self.pos_h.rate[1], self.pos_v.rate[0]])
        e_att = self.att.step(dt) * self.sig_att
        return e_pos, e_vel, e_att

    def imu(self, gyro_true, acc_true, dt):
        bg = self.gyro_bias.step(dt)
        ba = self.acc_bias.step(dt)
        rate = 1.0 / dt
        g = gyro_true + bg + self.rng.normal(0.0, self.arw * math.sqrt(rate), 3)
        a = acc_true + ba + self.rng.normal(0.0, self.acc_nd * math.sqrt(rate), 3)
        return g, a


class DriftModel:
    """Modelo ANTIGO do bridge (odometria de roda com deriva), mantido so para
    comparar com runs antigos. NAO e o comportamento do Ellipse."""

    def __init__(self, p, rng):
        self.p, self.rng = p, rng
        self.pose = None       # (x, y, yaw) estimada
        self.last = None       # (x, y, yaw) real anterior

    def step(self, x, y, yaw, dt):
        if self.pose is None or self.last is None:
            self.pose = (x, y, yaw)
        else:
            px, py, pyaw = self.last
            cp, sp = math.cos(pyaw), math.sin(pyaw)
            dxw, dyw = x - px, y - py
            d_fwd = cp * dxw + sp * dyw
            d_lat = -sp * dxw + cp * dyw
            d_yaw = wrap(yaw - pyaw)
            moved = abs(d_fwd) + abs(d_lat) > 1e-4
            if moved:
                d_fwd = d_fwd * (1.0 + self.p['drift_speed_scale_err']) + self.rng.normal(
                    0, self.p['drift_speed_noise'] * dt)
                d_yaw = d_yaw + math.radians(self.p['drift_gyro_bias_dps']) * dt + self.rng.normal(
                    0, math.radians(self.p['drift_gyro_noise_dps']) * dt)
            ox, oy, oyaw = self.pose
            mid = oyaw + 0.5 * d_yaw
            ox += d_fwd * math.cos(mid) - d_lat * math.sin(mid)
            oy += d_fwd * math.sin(mid) + d_lat * math.cos(mid)
            self.pose = (ox, oy, oyaw + d_yaw)
        self.last = (x, y, yaw)
        return self.pose
