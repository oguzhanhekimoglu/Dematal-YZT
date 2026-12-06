#!/usr/bin/env python3
"""GERCEKCI SENSOR MODELI (sadece SIM): Gazebo'nun neredeyse kusursuz sensorlerine gercek hatalari ekler.

  /imu          -> /real/imu           jiroskop z: sabit sapma + sapma rastgele yuruyusu + olcek + gurultu
  /joint_states -> /real/joint_states  arka teker: sol/sag yaricap (olcek) hatasi + enkoder adim (PPR) nicemlemesi
  /gps/fix      -> /real/gps/fix       RTK durumu (FIX/FLOAT/SINGLE/NORTK/NONE) zaman tablosuyla, ilintili (yavas)
                                        hata + beyaz gurultu, gercekci kovaryans, surucu gecikmesi

Lokalizasyon dugumleri (wheel_odometry, EKF, navsat, gps_heading) degismez; launch'ta
'realistic:=true' ile tum sensorler /real/... topic'lerine baglanir. 'gps_only:=true'
iken (ornek realistic:=false varsayilani) YALNIZ GPS /gps/fix -> /real/gps/fix
bozulur, IMU ve teker kusursuz kalir (simde hicbir varsayilan RTK olmamasi icin).
Gercek aracta bu dugum CALISMAZ: hatalar zaten sensorun kendisinde.

Varsayilan degerler TAHMIN (veri sayfasi / tipik deger). Gercek olculer gelince parametreden degistir:
  - jiroskop sapmasi: arac dururken /imu angular_velocity.z ortalamasi
  - teker olcek hatasi: 100 m duz yolda enkoder mesafesi / gercek mesafe
  - enkoder: E6B2-CWZ6C 2000 PPR; STM32 x4 sayiyorsa 8000

GPS zaman tablosu (gps_schedule): "sim_saniyesi:DURUM,..."  varsayilan "0:NORTK"
  NORTK  RTK yok     ~0.8 m   ilintili (STATUS_FIX; aracimizdaki gercek durum, VARSAYILAN)
  FIX    RTK sabit   ~2 cm    (GBAS_FIX; RTK aracimizda YOK, yalniz eski kosularla karsilastirma)
  FLOAT  RTK yuzer   ~0.3 m   (GBAS_FIX; u-blox surucusu ikisini ayirmaz)
  SINGLE duzeltmesiz ~1.5 m   (STATUS_FIX)
  NONE   sinyal yok  (mesaj yayinlanmaz)
Ilintili hata: Gauss-Markov surec (sigma, tau). Gercek GPS hatasi beyaz degil; dakikalar boyu ayni yone kayar.
"""
import math
import random
from collections import deque

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import Imu, JointState, NavSatFix, NavSatStatus

import os
import sys
sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from geo_utils import radii  # noqa: E402

# durum: (beyaz sigma [m], ilintili sigma [m], ilintili tau [s], NavSatStatus)
GPS_MODES = {
    'FIX': (0.01, 0.015, 30.0, NavSatStatus.STATUS_GBAS_FIX),
    'FLOAT': (0.05, 0.30, 60.0, NavSatStatus.STATUS_GBAS_FIX),
    'SINGLE': (0.30, 1.50, 120.0, NavSatStatus.STATUS_FIX),
    # Bizim arac (28.11.2026): RTK yok, ~0.8 m sapma. Eksen basina ilintili 0.55 m -> 2B ~0.78 m.
    # tau 300 s: hata dakikalarca ayni yone kayar (atmosfer/uydu geometrisi yavas degisir).
    'NORTK': (0.10, 0.55, 300.0, NavSatStatus.STATUS_FIX),
    'NONE': None,
}


class GaussMarkov:
    """Birinci dereceden Gauss-Markov: x' = -x/tau + gurultu. Duragan std = sigma."""

    def __init__(self, sigma, tau, rng):
        self.sigma, self.tau, self.rng = sigma, tau, rng
        self.x = rng.gauss(0.0, sigma)

    def step(self, dt):
        a = math.exp(-dt / self.tau)
        self.x = a * self.x + self.sigma * math.sqrt(1.0 - a * a) * self.rng.gauss(0.0, 1.0)
        return self.x


def parse_schedule(s):
    out = []
    for item in s.split(','):
        t, mode = item.strip().split(':')
        mode = mode.strip().upper()
        if mode not in GPS_MODES:
            raise ValueError(f'gps_schedule: bilinmeyen durum {mode!r} (FIX/FLOAT/SINGLE/NORTK/NONE)')
        out.append((float(t), mode))
    return sorted(out)


class SensorModel(Node):
    def __init__(self):
        super().__init__('sensor_model')
        p = self.declare_parameter
        p('seed', 1)
        # IMU (WT901, manyetometresiz). rad/s
        p('gyro_bias', 0.005)            # sabit sapma (0.29 deg/s; kalibre edilmemis MEMS icin tipik)
        p('gyro_bias_rw', 0.0002)        # sapma rastgele yuruyusu [rad/s/sqrt(s)] (sicaklikla kayma)
        p('gyro_noise', 0.003)           # beyaz gurultu 1-sigma (100 Hz ornekte)
        p('gyro_scale', 0.005)           # olcek hatasi (%0.5): virajda donusu eksik/fazla olcer
        # Teker / enkoder
        p('left_joint', 'rear_left_wheel_joint')
        p('right_joint', 'rear_right_wheel_joint')
        p('wheel_scale_left', 0.005)     # yaricap hatasi: lastik basinci/asinma (%0.5)
        p('wheel_scale_right', 0.002)    # sol-sag farki %0.3 -> duzde sahte donus
        p('encoder_cpr', 2000)           # devir basina sayim (0 = nicemleme yok)
        # GPS (varsayilan NORTK: aracimizda RTK yok; FIX yalniz karsilastirma icin)
        p('gps_only', False)             # true: yalniz GPS bozulur, IMU/teker topic'lerine dokunulmaz
        p('gps_schedule', '0:NORTK')
        p('gps_latency', 0.05)           # surucu mesaji gelince damgalar -> olcum bu kadar eski [s]
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.gps_only = bool(g('gps_only'))
        self.rng = random.Random(g('seed'))
        self.bias = g('gyro_bias')
        self.bias_rw, self.gnoise, self.gscale = g('gyro_bias_rw'), g('gyro_noise'), g('gyro_scale')
        self.lj, self.rj = g('left_joint'), g('right_joint')
        self.ws = {self.lj: g('wheel_scale_left'), self.rj: g('wheel_scale_right')}
        self.cpr = g('encoder_cpr')
        self.sched = parse_schedule(g('gps_schedule'))
        self.lat_s = g('gps_latency')
        self.gm = {m: (GaussMarkov(v[1], v[2], self.rng), GaussMarkov(v[1], v[2], self.rng))
                   for m, v in GPS_MODES.items() if v}
        self.last_imu_t = None
        self.enc = {}                    # joint -> (gercek aci birikimi, son sayim, son t)
        self.last_gps_t = None
        self.queue = deque()
        self.mode = None

        self.pub_gps = self.create_publisher(NavSatFix, '/real/gps/fix', 10)
        self.create_subscription(NavSatFix, '/gps/fix', self.on_gps, 10)
        self.create_timer(0.005, self.flush_gps)
        if not self.gps_only:
            self.pub_imu = self.create_publisher(Imu, '/real/imu', 50)
            self.pub_js = self.create_publisher(JointState, '/real/joint_states', 50)
            self.create_subscription(Imu, '/imu', self.on_imu, 50)
            self.create_subscription(JointState, '/joint_states', self.on_js, 50)
            self.get_logger().info(
                f'Gercekci sensor: jiro sapma {self.bias:+.4f} rad/s ({math.degrees(self.bias):+.2f} deg/s), '
                f'olcek {self.gscale:+.1%}, gurultu {self.gnoise}; teker olcek sol {self.ws[self.lj]:+.1%} '
                f'sag {self.ws[self.rj]:+.1%}, enkoder {self.cpr} cpr; GPS {g("gps_schedule")}, '
                f'gecikme {self.lat_s * 1000:.0f} ms')
        else:
            self.get_logger().info(
                f'Gercekci GPS (teker/IMU kusursuz): GPS {g("gps_schedule")}, gecikme {self.lat_s * 1000:.0f} ms')

    @staticmethod
    def t_of(h):
        return h.stamp.sec + h.stamp.nanosec * 1e-9

    # ---------------- IMU ----------------
    def on_imu(self, m):
        t = self.t_of(m.header)
        if self.last_imu_t is not None and t > self.last_imu_t:
            self.bias += self.bias_rw * math.sqrt(t - self.last_imu_t) * self.rng.gauss(0.0, 1.0)
        self.last_imu_t = t
        w = m.angular_velocity.z
        m.angular_velocity.z = w * (1.0 + self.gscale) + self.bias + self.rng.gauss(0.0, self.gnoise)
        cov = list(m.angular_velocity_covariance)
        cov[8] = self.gnoise ** 2       # gercek surucu de sadece gurultuyu bildirir, sapmayi bilmez
        m.angular_velocity_covariance = cov
        self.pub_imu.publish(m)

    # ---------------- Teker / enkoder ----------------
    def on_js(self, m):
        t = self.t_of(m.header)
        vel = list(m.velocity)
        for j, s in self.ws.items():
            if j not in m.name:
                continue
            i = m.name.index(j)
            if i >= len(vel):
                continue
            w = vel[i] * (1.0 + s)          # yaricap hatasi = olculen hiz olcegi
            if self.cpr <= 0:
                vel[i] = w
                continue
            ang, cnt, t0 = self.enc.get(j, (0.0, 0, None))
            if t0 is None or t <= t0:
                self.enc[j] = (ang, cnt, t)
                vel[i] = 0.0 if t0 is None else vel[i]
                continue
            ang += w * (t - t0)                       # tekerin (olcekli) donus acisi
            c = math.floor(ang / (2 * math.pi) * self.cpr)
            vel[i] = (c - cnt) * 2 * math.pi / self.cpr / (t - t0)   # enkoder: sayim farki / sure
            self.enc[j] = (ang, c, t)
        m.velocity = vel
        self.pub_js.publish(m)

    # ---------------- GPS ----------------
    def mode_at(self, t):
        mode = self.sched[0][1]
        for ts, md in self.sched:
            if t >= ts:
                mode = md
        return mode

    def on_gps(self, m):
        t = self.t_of(m.header)
        dt = 0.1 if self.last_gps_t is None else max(t - self.last_gps_t, 1e-3)
        self.last_gps_t = t
        for e, n in self.gm.values():       # tum surecler hep ilerler (durum degisince sicramasin diye)
            e.step(dt)
            n.step(dt)
        mode = self.mode_at(t)
        if mode != self.mode:
            self.get_logger().warn(f'GPS durumu: {self.mode} -> {mode} (t={t:.1f} s)')
            self.mode = mode
        if mode == 'NONE':
            return
        white, cs, _, status = GPS_MODES[mode]
        de = self.gm[mode][0].x + self.rng.gauss(0.0, white)
        dn = self.gm[mode][1].x + self.rng.gauss(0.0, white)
        mr, nr = radii(m.latitude)
        m.latitude += math.degrees(dn / mr)
        m.longitude += math.degrees(de / (nr * math.cos(math.radians(m.latitude))))
        var = white ** 2 + cs ** 2
        m.position_covariance = [var, 0.0, 0.0, 0.0, var, 0.0, 0.0, 0.0, 4.0 * var]
        m.position_covariance_type = NavSatFix.COVARIANCE_TYPE_APPROXIMATED
        m.status.status = status
        self.queue.append((t + self.lat_s, m))

    def flush_gps(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        while self.queue and self.queue[0][0] <= now:
            _, m = self.queue.popleft()
            m.header.stamp = self.get_clock().now().to_msg()   # surucu: GELIS anini damgalar
            self.pub_gps.publish(m)


def main():
    rclpy.init()
    node = SensorModel()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
        except Exception:  # noqa: BLE001
            pass


if __name__ == '__main__':
    main()
