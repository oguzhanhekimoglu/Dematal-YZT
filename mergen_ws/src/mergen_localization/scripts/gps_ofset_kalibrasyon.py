#!/usr/bin/env python3
"""Bilinen noktada GPS ofset kalibrasyonu: start'ta dururken GPS'in sabit kaymasini olc, sonra cikar.

  /gps/fix (girdi, RTK'siz)  ->  /gps/fix_kal (kaymasi cikarilmis)

Neden: RTK'siz GPS hatasinin buyuk kismi ILINTILI (dakikalarca ayni yone, ~0,7 m). Kalman bunu silemez
(rastgele degil); global EKF bu kaymaya kilitlenir (CARLA olcumu: EKF ort kayma ~ GPS kaymasi).
Aracin start konumu BILINIYORSA kayma = bilinen - olculen ortalamasi. Kayma yavas degistigi icin
(tau ~ dakikalar) bir tur boyunca buyuk kismi gecerli kalir; zamanla eskir.

Akis:
  1. Arac duruyorken (teker hizi ~0) GPS ornekleri biriktirilir. Bu surede HICBIR GPS yayinlanmaz
     (datum/yon tespiti kaymali ornekle kurulmasin).
  2. min_samples dolunca: ofset = referans - ortalama(GPS)  (enlem/boylam derecesi)
  3. Sonra her mesaja ofset eklenip yayinlanir.
Referans (ANTEN konumu, base_link degil):
  - gercek arac: ref_lat / ref_lon parametresi (start noktasinin olculmus/verilmis koordinati + anten ofseti)
  - sim: ref_topic (ornek /gnss: CARLA'nin gurultusuz GPS'i = "olculmus nokta"), ayni pencerede ortalanir
"""
import math

import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix


class GpsOfsetKalibrasyon(Node):
    def __init__(self):
        super().__init__('gps_ofset_kalibrasyon')
        p = self.declare_parameter
        p('ref_lat', 0.0)
        p('ref_lon', 0.0)
        p('ref_topic', '')               # bos degilse referans bu topic'in ortalamasi (sim)
        p('min_samples', 40)             # 10 Hz GPS'te 4 s
        p('still_speed', 0.02)           # m/s
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.min_n, self.still_v = g('min_samples'), g('still_speed')
        ref_topic = g('ref_topic')
        ref_lat, ref_lon = float(g('ref_lat')), float(g('ref_lon'))
        self.ref_sabit = (ref_lat, ref_lon) if not ref_topic else None
        self.gps, self.ref = [], []
        self.duruyor = False
        self.ofset = None                # (dlat, dlon) derece
        self.pub = self.create_publisher(NavSatFix, '/gps/fix_kal', 10)
        self.create_subscription(NavSatFix, '/gps/fix', self.on_gps, 10)
        self.create_subscription(Odometry, '/wheel/odometry', self.on_wheel, 20)
        if not ref_topic and ref_lat == 0.0 and ref_lon == 0.0:
            self.ofset = (0.0, 0.0)
            self.get_logger().error(
                'Referans yok (ref_topic bos ve ref_lat/ref_lon = (0.0, 0.0)): '
                'kalibrasyon YAPILMIYOR, GPS ham aktariliyor.')
        elif ref_topic:
            self.create_subscription(NavSatFix, ref_topic, self.on_ref, 10)
            self.get_logger().info(f'GPS ofset kalibrasyonu: referans {ref_topic}; start\'ta {self.min_n} ornek bekleniyor')
        else:
            self.get_logger().info(
                f'GPS ofset kalibrasyonu: referans ref_lat/ref_lon ({ref_lat:.7f}, {ref_lon:.7f}); '
                f'start\'ta {self.min_n} ornek bekleniyor')

    def on_wheel(self, m):
        self.duruyor = abs(m.twist.twist.linear.x) < self.still_v

    def on_ref(self, m):
        if self.ofset is None and self.duruyor:
            self.ref.append((m.latitude, m.longitude))

    def on_gps(self, m):
        if self.ofset is None:
            if not self.duruyor:
                return                                   # hareket basladi ama kalibrasyon yok: yayinlama
            self.gps.append((m.latitude, m.longitude))
            if len(self.gps) < self.min_n or (self.ref_sabit is None and len(self.ref) < self.min_n // 2):
                return
            glat = sum(x[0] for x in self.gps) / len(self.gps)
            glon = sum(x[1] for x in self.gps) / len(self.gps)
            if self.ref_sabit is not None:
                rlat, rlon = self.ref_sabit
            else:
                rlat = sum(x[0] for x in self.ref) / len(self.ref)
                rlon = sum(x[1] for x in self.ref) / len(self.ref)
            self.ofset = (rlat - glat, rlon - glon)
            kuzey = math.radians(self.ofset[0]) * 6371000.0
            dogu = math.radians(self.ofset[1]) * 6371000.0 * math.cos(math.radians(rlat))
            self.get_logger().info(f'GPS kaymasi olculdu ({len(self.gps)} ornek): GPS dogru konumdan '
                                   f'{-dogu:+.2f} m dogu, {-kuzey:+.2f} m kuzey kaymis -> bundan sonra duzeltiliyor')
        m.latitude += self.ofset[0]
        m.longitude += self.ofset[1]
        self.pub.publish(m)


def main():
    rclpy.init()
    n = GpsOfsetKalibrasyon()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            n.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
        except Exception:  # noqa: BLE001
            pass


if __name__ == '__main__':
    main()
