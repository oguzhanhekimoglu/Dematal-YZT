#!/usr/bin/env python3
"""Jiroskop sapmasi (bias) kalibrasyonu: ARAC DURURKEN jiroskobun olctugu donus = sapma.

  /imu (girdi) + /wheel/odometry (duruyor mu?)  ->  /imu/corrected  (yaw hizi - sapma)

Neden: robot_localization jiroskop sapmasini tahmin ETMEZ. 0.3 deg/s'lik sapma GPS'siz
1 dakikada 18 derece yon hatasi demek. Arac her durdugunda (start, isik, durak) sapma yeniden olculur:
  - teker hizi |v| < still_speed ve |w_teker| ~ 0, en az settle_s suredir -> "duruyor"
  - duruyorken jiroskop z ornekleri biriktirilir; min_samples dolunca sapma = ortalama
  - yeni durusta yeni olcum eskisiyle karistirilir (blend): sicaklikla yavas kaymayi izler
Gercek aracta da ayni dugum calisir (teker odometrisi + IMU yeter).
"""
import math

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu


class ImuBias(Node):
    def __init__(self):
        super().__init__('imu_bias')
        p = self.declare_parameter
        p('still_speed', 0.01)       # m/s; enkoder nicemlemesinde durunca tam 0
        p('settle_s', 0.5)           # durduktan sonra bu kadar bekle (fren titresimi gecsin)
        p('min_samples', 100)        # 100 Hz'de 1 s
        p('blend', 0.5)              # yeni olcumun agirligi (1 = eskisini unut)
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.still_v, self.settle = g('still_speed'), g('settle_s')
        self.min_n, self.blend = g('min_samples'), g('blend')
        self.bias = 0.0
        self.calibrated = False
        self.still_since = None
        self.acc, self.n = 0.0, 0
        self.pub = self.create_publisher(Imu, '/imu/corrected', 50)
        self.create_subscription(Odometry, '/wheel/odometry', self.on_wheel, 50)
        self.create_subscription(Imu, '/imu', self.on_imu, 50)

    @staticmethod
    def t_of(h):
        return h.stamp.sec + h.stamp.nanosec * 1e-9

    def on_wheel(self, m):
        still = abs(m.twist.twist.linear.x) < self.still_v and abs(m.twist.twist.angular.z) < 0.01
        if still:
            if self.still_since is None:
                self.still_since = self.t_of(m.header)
        else:
            self.finish_window()
            self.still_since = None

    def finish_window(self):
        """Durus bitti: yeterli ornek varsa sapmayi guncelle."""
        if self.n >= self.min_n:
            new = self.acc / self.n
            self.bias = new if not self.calibrated else (1 - self.blend) * self.bias + self.blend * new
            self.calibrated = True
            self.get_logger().info(f'jiroskop sapmasi: {new:+.5f} rad/s ({math.degrees(new):+.3f} deg/s, '
                                   f'{self.n} ornek) -> kullanilan {math.degrees(self.bias):+.3f} deg/s')
        self.acc, self.n = 0.0, 0

    def on_imu(self, m):
        t = self.t_of(m.header)
        if self.still_since is not None and t - self.still_since >= self.settle:
            self.acc += m.angular_velocity.z
            self.n += 1
            # uzun durusta (start'ta datum beklerken) ilk tahmini erken ver, sonra bitince guncelle
            if not self.calibrated and self.n == self.min_n:
                self.bias = self.acc / self.n
                self.calibrated = True
                self.get_logger().info(f'ilk jiroskop sapmasi: {math.degrees(self.bias):+.3f} deg/s')
                self.acc, self.n = 0.0, 0
        m.angular_velocity.z -= self.bias
        self.pub.publish(m)


def main():
    rclpy.init()
    node = ImuBias()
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
