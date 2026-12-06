#!/usr/bin/env python3
"""Tekrarlanabilir test surusu: /cart'a zamanlanmis komutlar yollar (sim saati ile).

  ros2 run mergen_localization drive_pattern.py --ros-args -p use_sim_time:=true

Rota: duz -> sola donus -> duz -> saga donus -> duz -> fren.
Sabit gaz yerine HIZ HEDEFI var (P kontrolcu, hiz olcumu ground truth'tan):
sabit gazda golf arabasi 40 km/h'e cikip virajda kayiyordu.
Her calistirmada ayni rota oldugu icin ayar degisikliklerini adil karsilastirmayi saglar.
"""
import math

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from cart_sim_msgs.msg import CartControl
from nav_msgs.msg import Odometry

# (sure [s], hedef hiz [m/s], direksiyon [-1..1]) ; hedef 0 -> tam fren
PATTERN = [
    (2.0, 0.0, 0.0),     # bekle (sim otursun)
    (10.0, 5.0, 0.0),    # duz, 18 km/h
    (12.0, 3.0, 0.6),    # sola don, 11 km/h
    (6.0, 5.0, 0.0),     # duz
    (12.0, 3.0, -0.6),   # saga don
    (8.0, 5.0, 0.0),     # duz
    (4.0, 0.0, 0.0),     # fren
]
KP = 0.25  # gaz / (m/s hata)
THR_MAX = 0.4  # ustu kalkista teker patinajina yol aciyor (test edildi)


class DrivePattern(Node):
    def __init__(self):
        super().__init__('drive_pattern')
        self.pub = self.create_publisher(CartControl, '/cart', 10)
        self.t0 = None
        self.step = -1
        self.speed = 0.0
        self.create_subscription(Odometry, '/base_pose_ground_truth', self.on_gt, 10)
        self.create_timer(0.05, self.tick)

    def on_gt(self, m):
        v = m.twist.twist.linear
        self.speed = math.hypot(v.x, v.y)

    def tick(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        if now == 0.0:           # /clock henuz gelmedi
            return
        if self.t0 is None:
            self.t0 = now
        el, acc = now - self.t0, 0.0
        for i, (dur, v_ref, st) in enumerate(PATTERN):
            acc += dur
            if el < acc:
                if i != self.step:
                    self.step = i
                    self.get_logger().info(
                        f'adim {i + 1}/{len(PATTERN)}: hedef={v_ref} m/s dir={st} (su an {self.speed:.1f} m/s)')
                if v_ref <= 0.0:
                    thr, brk = 0.0, 1.0
                else:
                    u = KP * (v_ref - self.speed)
                    thr, brk = (min(u, THR_MAX), 0.0) if u >= 0 else (0.0, min(-u, 1.0))
                m = CartControl()
                m.header.stamp = self.get_clock().now().to_msg()
                m.throttle, m.brake, m.steer = thr, brk, st
                m.shift_gears = CartControl.FORWARD
                self.pub.publish(m)
                return
        self.get_logger().info('Rota bitti.')
        raise SystemExit


def main():
    rclpy.init()
    node = DrivePattern()
    try:
        rclpy.spin(node)
    except (SystemExit, KeyboardInterrupt, ExternalShutdownException):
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
