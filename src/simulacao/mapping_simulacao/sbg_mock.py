"""sbg_mock.py -- faz o papel do driver do SBG Ellipse2-D (sbg_ros2_driver) na
simulacao, lendo o estado do carro do FSDS.

Ideia: o pipeline (autonomous_vehicle, Cartographer) NAO sabe se a INS e real
ou simulada. No carro roda o `sbg_device` (driver oficial); no FSDS roda este
no, com o MESMO nome de no, os MESMOS parametros (YAML no formato do driver),
os MESMOS topicos, frames, convencoes e regras de publicacao.

Contrato reproduzido (lido no fonte do sbg_ros2_driver 3.4.0):
  /imu/data       sensor_msgs/Imu: orientacao do EKF (ENU, heading verdadeiro),
                  angular_velocity = delta_angle, linear_acceleration =
                  delta_vel (forca especifica, z ~ +9.8 parado), covariancia de
                  giro/acel ZERADA (o driver nao preenche)
  /imu/velocity   geometry_msgs/TwistStamped: velocidade NO CORPO (R^T * v_nav)
  /imu/odometry   nav_msgs/Odometry (so com odometry.enable): frame odomFrameId,
                  child_frame_id = output.frame_id (o frame da IMU, NAO o
                  baseFrameId), posicao = UTM - UTM do 1o fix (grade UTM),
                  orientacao = heading VERDADEIRO, twist.linear no frame de
                  NAVEGACAO (E, N, U) -- nao no corpo --, twist.angular = giro
  /imu/nav_sat_fix sensor_msgs/NavSatFix a 5 Hz (posicao do GNSS, frame gps_frame_id)
  TF odom->base_link (odometry.publishTf), carimbo = AGORA (fillTransform usa
                  rclcpp::Clock().now(), mesmo com time_reference ins_unix)
  TF ESTATICA initFrameId->odomFrameId com easting/northing/alt do 1o fix
  Regras: com output.use_enu = false os topicos /imu/* nao sao criados; com
  output.ros_standard = false tambem nao; /imu/odometry e a TF so saem depois
  que o EKF entra em NAV_POSITION (aqui: mock.nav_position_delay_s).
  time_reference 'ros' = carimbo na chegada (medida + mock.device_latency_ms);
  'ins_unix' = horario da medida.

NAO reproduzido: topicos /sbg/* (mensagens do pacote sbg_driver, que nao esta
compilado no PC e o pipeline nao usa), /imu/temp, /imu/mag, /imu/pos_ecef,
/imu/utc_ref; taxa acima da do FSDS (o FSDS so atualiza o estado a ~35 Hz).

Extra so do mock (ferramentas de teste; o carro nao tem):
  /sbg_mock/odom_in_world  estimativa da INS no frame do MUNDO do FSDS (o mesmo
                           do /gt/odom), para medir o erro da INS contra o GT

Modelo de erro (mock.error_model): 'ins' (Ellipse2-D, ver sbg_model.py),
'drift' (odometria com deriva antiga, so para comparar com runs velhos),
'gt' (perfeito, depuracao).

Telemetria: <MAPPING_RUN_DIR>/sbgMock.jsonl (evento 'odom' com gt/od no frame
do mundo, o mesmo formato que o analyze_runs.py lia do fsdsBridge).

Uso (o rodar_simulacao.sh ja faz):
  python3 sbg_mock.py --ros-args --params-file sbg_mock.yaml
"""
import math
import os
import sys
import time

import numpy as np
import rclpy
import rclpy.duration
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped, TwistStamped
from sensor_msgs.msg import Imu, NavSatFix, NavSatStatus
from tf2_ros import TransformBroadcaster, StaticTransformBroadcaster

from autonomous_vehicle.telemetry import Telemetry
from mapping_simulacao import sbg_model as M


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
fsds_lib_path = os.path.join(ENGINE, "fsds_python")
sys.path.insert(0, fsds_lib_path)
import fsds  # noqa: E402

# Parametros com o MESMO nome e default do driver (config_store.cpp), para
# o YAML do carro poder ser usado aqui sem mudar nada.
DRIVER_PARAMS = {
    'driver.frequency': 400,
    'odometry.enable': False,
    'odometry.publishTf': False,
    'odometry.odomFrameId': 'odom',
    'odometry.baseFrameId': 'base_link',
    'odometry.initFrameId': 'map',
    'output.ros_standard': False,
    'output.use_enu': False,
    'output.frame_id': '',             # vazio = default do driver (imu_link / imu_link_ned)
    'output.gps_frame_id': 'gps_link',
    'output.time_reference': 'ros',
}
# So do mock
MOCK_PARAMS = {
    'mock.error_model': 'ins',          # 'ins' | 'drift' | 'gt'
    'mock.output_rate_hz': 50.0,        # taxa de consulta ao FSDS (estado repetido e descartado)
    'mock.device_latency_ms': 5.0,      # medida -> driver no PC (hipotese: serial 230400 + processamento)
    'mock.nav_position_delay_s': 5.0,   # tempo ate o EKF entrar em NAV_POSITION
    'mock.track_heading_deg': 0.0,      # rumo VERDADEIRO do eixo x do FSDS (ENU: 0 = leste, 90 = norte)
    'mock.origin_lat': -22.8184,        # onde fica a origem do mundo do FSDS (Unicamp)
    'mock.origin_lon': -47.0647,
    'mock.origin_alt': 600.0,
    'mock.attitude_3d': True,           # roll/pitch reais na atitude (como o Ellipse); False = so yaw
    'mock.seed': -1,                    # -1 = aleatorio
    # GNSS bruto (/imu/nav_sat_fix)
    'mock.gnss_hz': 5.0,                # Ellipse: saida do GNSS a 5 Hz (datasheet)
    'mock.gnss_raw_noise_m': 0.3,       # ruido branco extra da posicao bruta do GNSS (hipotese)
    # Ellipse2-D (datasheet, RMS, GNSS single point, terrestre)
    'mock.pos_sigma_h_m': 1.2,
    'mock.pos_sigma_v_m': 1.5,
    'mock.roll_pitch_sigma_deg': 0.1,
    'mock.heading_sigma_deg': 0.2,
    'mock.gyro_bias_dph': 8.0,
    'mock.gyro_arw_dpsh': 0.18,
    'mock.acc_bias_ug': 14.0,
    'mock.acc_noise_ug_rthz': 57.0,
    # hipoteses de correlacao (nao estao no datasheet)
    'mock.pos_tau_s': 60.0,
    'mock.pos_smooth_s': 10.0,
    'mock.pos_smooth_v_s': 15.0,
    'mock.att_tau_s': 30.0,
    'mock.imu_bias_tau_s': 300.0,
    # modelo 'drift' (antigo bridge)
    'mock.drift_speed_scale_err': 0.01,
    'mock.drift_speed_noise': 0.05,
    'mock.drift_gyro_bias_dps': 0.10,
    'mock.drift_gyro_noise_dps': 0.20,
}


def Rz(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def set_q(dst, q):
    dst.x, dst.y, dst.z, dst.w = float(q[0]), float(q[1]), float(q[2]), float(q[3])


def set_v(dst, v):
    dst.x, dst.y, dst.z = float(v[0]), float(v[1]), float(v[2])


class SbgMock(Node):
    def __init__(self):
        super().__init__('sbg_device')          # mesmo nome do no do driver
        for k, v in {**DRIVER_PARAMS, **MOCK_PARAMS}.items():
            self.declare_parameter(k, v)
        g = lambda k: self.get_parameter(k).value
        self.d = {k: g(k) for k in DRIVER_PARAMS}
        self.p = {k[5:]: g(k) for k in MOCK_PARAMS}
        if not self.d['output.frame_id']:
            self.d['output.frame_id'] = 'imu_link' if self.d['output.use_enu'] else 'imu_link_ned'
        self.frame_id = self.d['output.frame_id']
        if self.d['output.time_reference'] not in ('ros', 'ins_unix'):
            raise RuntimeError(f"unknown time reference: {self.d['output.time_reference']}")

        if not self.p['gnss_hz'] > 0:
            # 1/gnss_hz roda no tick: com 0 o mock cairia no meio do run, depois do alinhamento
            raise RuntimeError(f"mock.gnss_hz tem que ser > 0 (veio {self.p['gnss_hz']})")
        self.tele = Telemetry("sbgMock", logger=self.get_logger())
        seed = int(self.p['seed'])
        self.rng = np.random.default_rng(None if seed < 0 else seed)
        self.model = self.p['error_model']
        if self.model not in ('ins', 'drift', 'gt'):
            raise RuntimeError(f"mock.error_model invalido: {self.model}")
        self.ins = M.InsErrorModel(self.p, self.rng)
        self.drift = M.DriftModel(self.p, self.rng)
        self.h = math.radians(self.p['track_heading_deg'])
        self.Rh = Rz(self.h)
        self.qh = M.q_from_rpy(0.0, 0.0, self.h)

        # ---- publishers, com as MESMAS regras do driver (message_publisher.cpp)
        self.pub_imu = self.pub_vel = self.pub_odom = self.pub_fix = None
        if self.d['output.ros_standard']:
            if not self.d['output.use_enu']:
                self.get_logger().warn("SBG_DRIVER - [Publisher] Driver is configured in NED frame "
                                       "convention, ROS standard message are disabled.")
            else:
                self.pub_imu = self.create_publisher(Imu, 'imu/data', 10)
                self.pub_vel = self.create_publisher(TwistStamped, 'imu/velocity', 10)
                self.pub_fix = self.create_publisher(NavSatFix, 'imu/nav_sat_fix', 10)
                if self.d['odometry.enable']:
                    self.pub_odom = self.create_publisher(Odometry, 'imu/odometry', 10)
        else:
            self.get_logger().warn("mock: output.ros_standard = false -> nenhum topico /imu/* "
                                   "(igual ao driver). O pipeline precisa de ros_standard: true.")
        self.pub_world = self.create_publisher(Odometry, '/sbg_mock/odom_in_world', 10)
        self.tf = TransformBroadcaster(self) if self.d['odometry.publishTf'] else None
        self.tf_static = StaticTransformBroadcaster(self) if self.d['odometry.publishTf'] else None

        self.client = fsds.FSDSClient()
        self.client.confirmConnection()

        self.t0 = time.monotonic()
        self.prev = None                 # (ts_ns, p_enu, v_enu, q_enu)
        self.repeats = 0
        self.nav_ok = False
        self.utm0 = None                 # (zona, E0, N0, alt0) do 1o fix
        self.last_stamp = None
        self.last_fix_t = -1e9
        self.acc_z = []
        self.create_timer(1.0 / self.p['output_rate_hz'], self.tick)
        self.tele.event("run_start", **{k.replace('.', '_'): v for k, v in self.d.items()},
                        **self.p, frame_id=self.frame_id,
                        vel_sigma_model=list(np.round(self.ins.sig_vel, 4)))

    # ------------------------------------------------------------------
    def _capture(self, ts_ns, now):
        """Horario em que o FSDS mediu o estado (relogio de parede, ClockSpeed 1),
        ou None se o timestamp do FSDS for invalido."""
        if not ts_ns:
            return None
        age = time.time_ns() - ts_ns
        if not 0 <= age < 300_000_000:
            return None
        return now - rclpy.duration.Duration(nanoseconds=int(age))

    def _stamp(self, ts_ns):
        """(header.stamp, horario de 'chegada ao PC') conforme output.time_reference.

        No carro, 'ros' = horario em que o driver decodifica a mensagem: a
        medida + a latencia da INS e da serial (alguns ms, estavel). Aqui a
        'chegada' do getCarState NAO e isso: e a idade do estado no FSDS, de
        dezenas de ms e variavel (run 20261023_105905: velocidade aparente entre
        0.7x e 1.5x da real e o Cartographer girando o mapa 35 graus numa curva).
        Por isso a chegada e modelada como captura + mock.device_latency_ms.
        'ins_unix' = horario da medida (so depois do 1o UTC valido do GNSS)."""
        now = self.get_clock().now()
        cap = self._capture(ts_ns, now)
        if cap is None:
            return now, now
        arrival = cap + rclpy.duration.Duration(nanoseconds=int(self.p['device_latency_ms'] * 1e6))
        if arrival > now:
            arrival = now
        if self.d['output.time_reference'] == 'ins_unix' and self.nav_ok:
            return cap, arrival
        return arrival, arrival

    def tick(self):
        try:
            st = self.client.getCarState()
        except Exception as e:
            self.tele.periodic("warn", 2.0, msg=f"FSDS getCarState falhou: {e}")
            return
        ts = int(getattr(st, 'timestamp', 0) or 0)
        if self.prev is not None and ts and ts == self.prev[0]:
            self.repeats += 1                       # FSDS ainda nao atualizou
            self.tele.periodic("state_repeat", 5.0, n=self.repeats)
            return
        k = st.kinematics_estimated
        # verdade no ENU "geografico" (mundo do FSDS girado pelo rumo da pista)
        p_w = np.array([k.position.x_val, k.position.y_val, k.position.z_val])
        v_w = np.array([k.linear_velocity.x_val, k.linear_velocity.y_val, k.linear_velocity.z_val])
        q_w = M.q_norm([k.orientation.x_val, k.orientation.y_val, k.orientation.z_val,
                        k.orientation.w_val])
        if not self.p['attitude_3d']:
            q_w = M.q_from_rpy(0.0, 0.0, M.rpy_from_q(q_w)[2])
        p, v = self.Rh @ p_w, self.Rh @ v_w
        q = M.q_norm(M.q_mul(self.qh, q_w))
        if self.prev is None:
            self.prev = (ts, p, v, q)
            return
        dt = (ts - self.prev[0]) * 1e-9 if ts else 1.0 / self.p['output_rate_hz']
        if dt <= 0.0:
            return
        _, _, v0, q0 = self.prev
        self.prev = (ts, p, v, q)

        # IMU "verdadeiro" = o que o SBG entrega como delta_angle / delta_vel:
        # medias no periodo (giro pela variacao de atitude, forca especifica
        # pela variacao de velocidade + gravidade, no corpo FLU)
        gyro_t = M.body_rate(q0, q, dt)
        acc_t = M.q_to_R(q).T @ ((v - v0) / dt + np.array([0.0, 0.0, M.GRAVITY]))
        r_t, pi_t, y_t = M.rpy_from_q(q)

        # ---- saida do EKF
        if self.model == 'ins':
            e_pos, e_vel, e_att = self.ins.step(dt)
            p_e, v_e = p + e_pos, v + e_vel
            q_e = M.q_from_rpy(r_t + e_att[0], pi_t + e_att[1], y_t + e_att[2])
            gyro, acc = self.ins.imu(gyro_t, acc_t, dt)
        elif self.model == 'drift':
            x, y, yaw = self.drift.step(p[0], p[1], y_t, dt)
            p_e, v_e = np.array([x, y, p[2]]), v
            q_e = M.q_from_rpy(r_t, pi_t, yaw)
            gyro, acc = gyro_t, acc_t
        else:
            p_e, v_e, q_e, gyro, acc = p, v, q, gyro_t, acc_t
        q_e = M.q_norm(q_e)

        if not self.nav_ok and time.monotonic() - self.t0 >= self.p['nav_position_delay_s']:
            self.nav_ok = True
            self.tele.event("ins_status", solution_mode="NAV_POSITION",
                            t_s=time.monotonic() - self.t0)

        stamp, arrival = self._stamp(ts)
        if self.last_stamp is not None and stamp <= self.last_stamp:
            return                                   # nunca publica fora de ordem
        self.last_stamp = stamp
        smsg = stamp.to_msg()
        self.arrival_msg = arrival.to_msg()          # carimbo da TF (driver: Clock().now())
        sig_att, sig_pos = self.ins.sig_att, self.ins.sig_pos

        if self.pub_imu is not None:
            m = Imu()
            m.header.stamp, m.header.frame_id = smsg, self.frame_id
            set_q(m.orientation, q_e)
            m.orientation_covariance[0] = float(sig_att[0] ** 2)
            m.orientation_covariance[4] = float(sig_att[1] ** 2)
            m.orientation_covariance[8] = float(sig_att[2] ** 2)
            set_v(m.angular_velocity, gyro)
            set_v(m.linear_acceleration, acc)
            self.pub_imu.publish(m)
            if len(self.acc_z) < 120:
                self.acc_z.append(acc[2])
                if len(self.acc_z) == 120:
                    mz = float(np.mean(self.acc_z))
                    self.tele.event("imu_check", acc_z_mean=mz, ok=bool(8.5 < mz < 11.0))

        if self.pub_vel is not None:
            m = TwistStamped()
            m.header.stamp, m.header.frame_id = smsg, self.frame_id
            set_v(m.twist.linear, M.q_to_R(q_e).T @ v_e)   # driver: tdcm^T * v_nav
            set_v(m.twist.angular, gyro)
            self.pub_vel.publish(m)

        if self.pub_fix is not None and self.nav_ok and time.monotonic() - self.last_fix_t >= 1.0 / self.p['gnss_hz']:
            self.last_fix_t = time.monotonic()
            pr = p_e + self.rng.normal(0.0, self.p['gnss_raw_noise_m'], 3) if self.model == 'ins' else p_e
            lat, lon, alt = M.enu_to_geodetic(*pr, self.p['origin_lat'], self.p['origin_lon'],
                                              self.p['origin_alt'])
            m = NavSatFix()
            m.header.stamp, m.header.frame_id = smsg, self.d['output.gps_frame_id']
            m.status.status, m.status.service = NavSatStatus.STATUS_FIX, NavSatStatus.SERVICE_GPS
            m.latitude, m.longitude, m.altitude = lat, lon, alt
            sg = np.hypot(sig_pos, self.p['gnss_raw_noise_m'])
            m.position_covariance[0], m.position_covariance[4], m.position_covariance[8] = (
                float(sg[0] ** 2), float(sg[1] ** 2), float(sg[2] ** 2))
            m.position_covariance_type = NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN
            self.pub_fix.publish(m)

        if self.nav_ok and self.pub_odom is not None:
            self._publish_odometry(smsg, p_e, v_e, q_e, gyro)

        # ---- so do mock: estimativa no frame do mundo do FSDS (erro puro da INS)
        if self.nav_ok:
            pw = self.Rh.T @ p_e
            yw = M.wrap(M.rpy_from_q(q_e)[2] - self.h)
            m = Odometry()
            m.header.stamp, m.header.frame_id = smsg, 'gt_world'
            m.child_frame_id = 'ins_estimate'
            set_v(m.pose.pose.position, pw)
            set_q(m.pose.pose.orientation, M.q_from_rpy(0.0, 0.0, yw))
            set_v(m.twist.twist.linear, self.Rh.T @ v_e)
            self.pub_world.publish(m)
            self.tele.periodic("odom", 0.1, gt=[p_w[0], p_w[1], M.wrap(y_t - self.h)],
                               od=[pw[0], pw[1], yw], v=float(math.hypot(v_e[0], v_e[1])),
                               wz=float(gyro[2]), model=self.model)

    def _publish_odometry(self, smsg, p_e, v_e, q_e, gyro):
        """createRosOdoMessage (message_wrapper.cpp), linha a linha."""
        lat, lon, alt = M.enu_to_geodetic(*p_e, self.p['origin_lat'], self.p['origin_lon'],
                                          self.p['origin_alt'])
        if self.utm0 is None:
            zone = M.utm_zone(lat, lon)
            e0, n0 = M.utm_easting_northing(lat, lon, zone)
            self.utm0 = (zone, e0, n0, alt)
            gamma = M.convergence_angle(lat, lon, zone)
            self.get_logger().info(
                f"initialized from lat:{lat:f} long:{lon:f} UTM zone {zone}: easting:{e0:f}m "
                f"northing:{n0:f}m (convergencia {math.degrees(gamma):+.3f} graus)")
            self.tele.event("utm_init", zone=zone, easting=e0, northing=n0, alt=alt,
                            convergence_deg=math.degrees(gamma))
            if self.tf_static is not None:
                t = TransformStamped()
                t.header.stamp = self.get_clock().now().to_msg()
                t.header.frame_id = self.d['odometry.initFrameId']
                t.child_frame_id = self.d['odometry.odomFrameId']
                t.transform.translation.x, t.transform.translation.y = e0, n0
                t.transform.translation.z = alt
                t.transform.rotation.w = 1.0
                self.tf_static.sendTransform(t)
        zone, e0, n0, a0 = self.utm0
        e, n = M.utm_easting_northing(lat, lon, zone)
        gamma = M.convergence_angle(lat, lon, zone)

        o = Odometry()
        o.header.stamp, o.header.frame_id = smsg, self.d['odometry.odomFrameId']
        o.pose.pose.position.x, o.pose.pose.position.y = e - e0, n - n0
        o.pose.pose.position.z = alt - a0
        set_q(o.pose.pose.orientation, q_e)
        s_e, s_n = self.ins.sig_pos[0], self.ins.sig_pos[1]
        sx = s_n * math.cos(gamma) - s_e * math.sin(gamma)
        sy = s_n * math.sin(gamma) + s_e * math.cos(gamma)
        o.pose.covariance[0], o.pose.covariance[7] = sx * sx, sy * sy
        o.pose.covariance[14] = float(self.ins.sig_pos[2] ** 2)
        o.pose.covariance[21], o.pose.covariance[28], o.pose.covariance[35] = (
            float(a ** 2) for a in self.ins.sig_att)
        o.child_frame_id = self.frame_id                 # (sic) frame da IMU, como no driver
        set_v(o.twist.twist.linear, v_e)                 # frame de NAVEGACAO (E, N, U)
        set_v(o.twist.twist.angular, gyro)
        o.twist.covariance[0], o.twist.covariance[7], o.twist.covariance[14] = (
            float(s ** 2) for s in self.ins.sig_vel)
        self.pub_odom.publish(o)

        if self.tf is not None:
            t = TransformStamped()
            # driver: Clock().now() na hora de processar = chegada da medida
            t.header.stamp = self.arrival_msg
            t.header.frame_id = o.header.frame_id
            t.child_frame_id = self.d['odometry.baseFrameId']
            t.transform.translation.x = o.pose.pose.position.x
            t.transform.translation.y = o.pose.pose.position.y
            t.transform.translation.z = o.pose.pose.position.z
            t.transform.rotation = o.pose.pose.orientation
            self.tf.sendTransform(t)

    def destroy_node(self):
        self.tele.event("run_end", state_repeats=self.repeats, nav_ok=self.nav_ok)
        self.tele.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = SbgMock()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
