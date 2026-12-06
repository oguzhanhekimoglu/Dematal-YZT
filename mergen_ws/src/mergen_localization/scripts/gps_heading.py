#!/usr/bin/env python3
"""Manyetometre olmadan mutlak yon (ENU heading): GPS hareketinden.

Problem: navsat_transform GPS'i haritaya yerlestirmek icin aracin GERCEK yonunu
(dogu = 0 rad, saat yonu tersine pozitif; ENU) bilmek ister. Manyetometremiz yok.

Fikir: Arac duz bir hatta giderken
    GPS'te gittigi yon   = atan2(dKuzey, dDogu)         (dunyaya gore)
    odometride gittigi yon = atan2(dy, dx)              (odometri cercevesine gore)
    fark  theta0 = GPS yonu - odometri yonu
Bu fark, odometri cercevesinin dunyaya gore ne kadar donuk oldugudur.
Sonra her an:  mutlak_yon = odometri_yaw + theta0

Yer degistirme YONU kullanildigi icin aracin yaw'ina degil, gittigi yone bakiyoruz;
duz hatta ikisi ayni (arka teker yanal kaymaz). Anten ofseti duz hatta etkisizdir.

Girdi : /gps/fix (NavSatFix), odom_topic (Odometry; navsat_transform'a giden ayni odometri)

Iki mod (parametre `mode`):
  datum (varsayilan): Arac BASLANGICTA DURURKEN GPS ortalamasi alinir. Yon bulununca
        navsat_transform'un /datum servisine (baslangic konumu + ENU yonu) verilir.
        -> map orijini = aracin basladigi nokta; harita hareket halinde kurulmadigi icin
           GPS/odometri zaman farkindan (10 Hz GPS -> 0-100 ms, 4 m/s'de 0-0.4 m) kayma olmaz.
  imu : /imu/heading (sensor_msgs/Imu) surekli yayinlanir; navsat haritayi yon geldigi anda,
        HAREKET HALINDE kurar (yaw 0 testinde 0.41 m sabit kayma olculdu).
theta0 bulunana kadar navsat'a hicbir sey gitmez -> navsat bekler.
"""
import math
import os
import sys
from collections import deque

import rclpy
import rclpy.time
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix, Imu
from nav_msgs.msg import Odometry
from robot_localization.srv import SetDatum
from tf2_ros import Buffer, TransformListener

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from geo_utils import enu_to_ll, ll_to_enu, yaw_of  # noqa: E402


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class GpsHeading(Node):
    def __init__(self):
        super().__init__('gps_heading')
        p = self.declare_parameter
        p('odom_topic', '/odometry/global')
        p('min_distance', 15.0)       # bu kadar duz yol gidilince yon hesaplanir [m]
        # (6 m'de 0.56 deg hata -> datumdan 85 m'de 0.83 m kayma olculdu; 15 m ile azalir)
        p('min_speed', 1.0)           # bundan yavasken ornek alma [m/s]
        p('max_yaw_change_deg', 1.5)  # pencere icinde odometri yaw'i bundan fazla degisirse duz degil
        p('heading_sigma_deg', 1.0)   # yayinlanan yonun belirsizligi
        p('mode', 'datum')            # 'datum' veya 'imu' (yukaridaki aciklama)
        p('datum_service', '/datum')
        g = lambda n: self.get_parameter(n).value
        self.min_dist, self.min_speed = g('min_distance'), g('min_speed')
        self.max_dyaw = math.radians(g('max_yaw_change_deg'))
        self.var = math.radians(g('heading_sigma_deg')) ** 2

        self.lat0 = self.lon0 = None
        self.odom = None              # (x, y, yaw, speed)
        self.win = deque()            # (E, N, x, y, yaw)
        self.theta0 = None
        self.mode = g('mode')
        # datum modu: duran aracin GPS ortalamasi
        self.still = []               # (lat, lon, alt)
        self.start = None             # (lat, lon, alt, odom_yaw)  -- hareket baslayinca donar
        self.datum_cli = self.create_client(SetDatum, g('datum_service'))
        self.tf_buf = Buffer()
        self.tf_lis = TransformListener(self.tf_buf, self)
        self.gps_frame = None
        self.pub = self.create_publisher(Imu, '/imu/heading', 10)
        self.create_subscription(NavSatFix, '/gps/fix', self.on_fix, 10)
        self.create_subscription(Odometry, g('odom_topic'), self.on_odom, 50)
        self.get_logger().info('GPS yon tespiti: duz hatta en az %.0f m surun...' % self.min_dist)

    def enu(self, lat, lon):
        """Ilk fix etrafinda yerel Dogu/Kuzey (WGS84 elipsoidi)."""
        if self.lat0 is None:
            self.lat0, self.lon0 = lat, lon
        return ll_to_enu(lat, lon, self.lat0, self.lon0)

    def on_odom(self, m):
        q = m.pose.pose.orientation
        v = m.twist.twist.linear
        self.odom = (m.pose.pose.position.x, m.pose.pose.position.y, yaw_of(q), math.hypot(v.x, v.y))
        if self.theta0 is not None and self.mode == 'imu':
            out = Imu()
            out.header.stamp = m.header.stamp
            out.header.frame_id = 'base_link'
            yaw = wrap(self.odom[2] + self.theta0)
            out.orientation.z, out.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            out.orientation_covariance = [1e-2, 0.0, 0.0, 0.0, 1e-2, 0.0, 0.0, 0.0, self.var]
            out.angular_velocity_covariance[0] = -1.0     # "bu alan yok" demek (REP-145)
            out.linear_acceleration_covariance[0] = -1.0
            self.pub.publish(out)

    def on_fix(self, f):
        if self.theta0 is not None or self.odom is None or f.status.status < 0:
            return
        x, y, yaw, speed = self.odom
        self.gps_frame = f.header.frame_id
        if self.mode == 'datum' and self.start is None:
            if speed < 0.05:
                self.still.append((f.latitude, f.longitude, f.altitude))
                self.still = self.still[-50:]          # son 5 s
            elif speed > 0.3 and self.still:
                k = len(self.still)
                self.start = tuple(sum(v[i] for v in self.still) / k for i in range(3)) + (yaw,)
                self.get_logger().info(f'Baslangic konumu: {k} duran GPS ornegi ortalandi')
        if speed < self.min_speed:
            self.win.clear()
            return
        e, n = self.enu(f.latitude, f.longitude)
        self.win.append((e, n, x, y, yaw))
        # pencere duz degilse bastan kirp
        while len(self.win) > 1 and abs(wrap(self.win[-1][4] - self.win[0][4])) > self.max_dyaw:
            self.win.popleft()
        e0, n0, x0, y0, _ = self.win[0]
        if math.hypot(x - x0, y - y0) < self.min_dist:
            return
        # Gurultuyu azaltmak icin uc noktalar yerine pencerenin ilk ve son ucte birinin ortalamasi
        k = max(1, len(self.win) // 3)
        head = list(self.win)[:k]
        tail = list(self.win)[-k:]
        avg = lambda pts, i: sum(q[i] for q in pts) / len(pts)
        gps_course = math.atan2(avg(tail, 1) - avg(head, 1), avg(tail, 0) - avg(head, 0))
        odom_course = math.atan2(avg(tail, 3) - avg(head, 3), avg(tail, 2) - avg(head, 2))
        self.theta0 = wrap(gps_course - odom_course)
        self.get_logger().info(
            f'Yon bulundu: theta0 = {math.degrees(self.theta0):+.2f} deg '
            f'({len(self.win)} GPS ornegi, {math.hypot(x - x0, y - y0):.1f} m). '
            f'Su anki mutlak yon (ENU, dogu=0): {math.degrees(wrap(yaw + self.theta0)):+.1f} deg')
        if self.mode == 'datum':
            self.send_datum()

    def send_datum(self):
        if self.start is None:
            self.get_logger().error('Duran GPS ornegi yok (arac baslangicta durmadi?) -> mode:=imu kullanin')
            return
        lat, lon, alt, yaw_s = self.start
        # navsat datum'u "map orijinindeki robot pozu" sayar (map'te yaw = 0).
        # Yani datum yonu = map x ekseninin ENU yonu = theta0. (Baslangic yaw'i ~0; yaw_s sadece bilgi.)
        heading = self.theta0
        if abs(yaw_s) > math.radians(1.0):
            self.get_logger().warn(f'Baslangicta odometri yaw = {math.degrees(yaw_s):.1f} deg (beklenen ~0)')
        # Duran GPS ortalamasi ANTENIN konumu; navsat datum'u base_link konumu sayiyor
        # (olculdu: ofset kadar, +0.33 m kayma). Anten ofsetini TF'ten alip cikar.
        try:
            tf = self.tf_buf.lookup_transform('base_link', self.gps_frame, rclpy.time.Time())
            ax, ay = tf.transform.translation.x, tf.transform.translation.y
        except Exception as ex:  # noqa: BLE001
            self.get_logger().warn(f'Anten ofseti TF yok ({ex}); ofsetsiz gonderiliyor')
            ax = ay = 0.0
        de = ax * math.cos(heading) - ay * math.sin(heading)   # ofsetin ENU karsiligi
        dn = ax * math.sin(heading) + ay * math.cos(heading)
        lat, lon = enu_to_ll(-de, -dn, lat, lon)
        req = SetDatum.Request()
        req.geo_pose.position.latitude, req.geo_pose.position.longitude = lat, lon
        req.geo_pose.position.altitude = alt
        req.geo_pose.orientation.z, req.geo_pose.orientation.w = math.sin(heading / 2), math.cos(heading / 2)
        if not self.datum_cli.wait_for_service(timeout_sec=2.0):
            self.get_logger().error('datum servisi yok (navsat_transform calisiyor mu?)')
            return
        fut = self.datum_cli.call_async(req)
        fut.add_done_callback(lambda r: self.get_logger().info(
            f'Datum gonderildi (base_link): ({lat:.7f}, {lon:.7f}), map x ekseni {math.degrees(heading):+.2f} deg ENU, '
            f'anten ofseti ({ax:.2f}, {ay:.2f}) m cikarildi'))


def main():
    rclpy.init()
    node = GpsHeading()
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
