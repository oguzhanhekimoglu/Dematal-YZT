#!/usr/bin/env python3
"""GPS zaman damgasi duzeltmesi: /gps/fix (girdi) -> /gps/fix_corrected  (stamp - latency)

Neden: surucu (u-blox) mesaji GELDIGI an damgalar. Olcum aslinda ~latency once yapilmistir.
5 m/s'de 50 ms = 25 cm: EKF araci surekli ileride/geride sanir (sim'de olculdu: ileri/geri -16 cm).
Damga duzeltilince EKF (smooth_lagged_data: true) olcumu gecmisteki dogru ana yerlestirir.

latency nasil bulunur: err_analyze.py'deki "en iyi dt" (sim) ya da gercek aracta duz yolda
sabit hizda GPS konumu ile teker odometrisinin karsilastirilmasi. 0 -> sadece aktarir.
"""
import rclpy
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import NavSatFix


class GpsStampFix(Node):
    def __init__(self):
        super().__init__('gps_stamp_fix')
        self.declare_parameter('latency', 0.0)
        self.lat = Duration(seconds=self.get_parameter('latency').value)
        self.pub = self.create_publisher(NavSatFix, '/gps/fix_corrected', 10)
        self.create_subscription(NavSatFix, '/gps/fix', self.cb, 10)
        self.get_logger().info(f'GPS damga duzeltmesi: -{self.get_parameter("latency").value * 1000:.0f} ms')

    def cb(self, m):
        m.header.stamp = (Time.from_msg(m.header.stamp) - self.lat).to_msg()
        self.pub.publish(m)


def main():
    rclpy.init()
    node = GpsStampFix()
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
