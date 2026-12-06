#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Gazebo (cart_sim) adaptoru: /arac/komut -> /cart (cart_sim_msgs/CartControl).

CartPlugin 0.3 s komut gelmezse pedali sifirladigi icin /cart 20 Hz yayinlanir.
Direksiyon isareti: CartControl.steer (-1..+1, +1 sol) ile REP-103 (+ sol) aynidir.
"""
from ackermann_msgs.msg import AckermannDriveStamped
from cart_sim_msgs.msg import CartControl
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node

from mergen_kontrol.hiz_pid import HizPID, aci_to_steer, yonlu_hiz_hesapla


class GazeboAdaptor(Node):
    """Standart /arac/komut mesajini Gazebo CartControl mesajina cevirir."""

    def __init__(self):
        super().__init__('gazebo_adaptor')
        self.declare_parameter('max_steer_rad', 0.6458)
        self.declare_parameter('cmd_timeout', 0.5)
        self.declare_parameter('odom_topic', '/odometry/local')
        self.declare_parameter('kontrol_hz', 20.0)
        self.declare_parameter('hiz_kp', 0.25)
        self.declare_parameter('hiz_ki', 0.05)
        self.declare_parameter('hiz_kd', 0.0)
        self.declare_parameter('max_throttle', 0.6)
        self.declare_parameter('max_brake', 1.0)
        self.declare_parameter('integral_sinir', 5.0)
        self.declare_parameter('fren_esigi', 0.0)

        p = lambda ad: self.get_parameter(ad).value
        self.max_steer_rad = float(p('max_steer_rad'))
        self.cmd_timeout = float(p('cmd_timeout'))
        self.odom_topic = str(p('odom_topic'))
        self.kontrol_hz = max(10.0, float(p('kontrol_hz')))

        self.hiz_pid = HizPID(
            kp=float(p('hiz_kp')),
            ki=float(p('hiz_ki')),
            kd=float(p('hiz_kd')),
            max_throttle=float(p('max_throttle')),
            max_brake=float(p('max_brake')),
            integral_sinir=float(p('integral_sinir')),
            fren_esigi=float(p('fren_esigi')),
        )

        self.mevcut_hiz = 0.0
        self.hedef_aci = 0.0
        self.hedef_hiz = 0.0
        self.onceki_geri = False
        self.son_cmd_t = None
        self.son_tick_t = None

        self.cart_pub = self.create_publisher(CartControl, '/cart', 10)
        self.create_subscription(AckermannDriveStamped, '/arac/komut', self.on_komut, 10)
        self.create_subscription(Odometry, self.odom_topic, self.on_odom, 20)
        self.create_timer(1.0 / self.kontrol_hz, self.tick)

        self.get_logger().info(
            'gazebo_adaptor hazir: max_steer=%.4f rad, odom=%s, %.1f Hz'
            % (self.max_steer_rad, self.odom_topic, self.kontrol_hz)
        )

    def _sim_now_s(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def on_komut(self, msg: AckermannDriveStamped):
        self.hedef_aci = float(msg.drive.steering_angle)
        self.hedef_hiz = float(msg.drive.speed)
        now_s = self._sim_now_s()
        if now_s > 0.0:
            self.son_cmd_t = now_s

    def on_odom(self, msg: Odometry):
        self.mevcut_hiz = float(msg.twist.twist.linear.x)

    def tick(self):
        now_ros = self.get_clock().now()
        now_s = now_ros.nanoseconds * 1e-9
        if now_s <= 0.0:
            return

        if self.son_tick_t is None or now_s < self.son_tick_t:
            dt = 1.0 / self.kontrol_hz
        else:
            dt = max(1e-3, now_s - self.son_tick_t)
        self.son_tick_t = now_s

        komut_yok = self.son_cmd_t is None or (now_s - self.son_cmd_t) > self.cmd_timeout

        m = CartControl()
        m.header.stamp = now_ros.to_msg()
        m.shift_gears = CartControl.FORWARD

        if komut_yok:
            self.hiz_pid.sifirla()
            self.onceki_geri = False
            m.throttle = 0.0
            m.brake = 1.0
            m.steer = 0.0
        elif abs(self.hedef_hiz) <= 1e-3:
            self.hiz_pid.sifirla()
            self.onceki_geri = False
            m.throttle = 0.0
            m.brake = 1.0
            m.steer = aci_to_steer(self.hedef_aci, self.max_steer_rad, ters_isaret=False)
        else:
            thr, brk, geri, self.onceki_geri = yonlu_hiz_hesapla(
                self.hiz_pid, self.hedef_hiz, self.mevcut_hiz, dt, self.onceki_geri
            )
            m.shift_gears = CartControl.REVERSE if geri else CartControl.FORWARD
            m.throttle = float(thr)
            m.brake = float(brk)
            m.steer = aci_to_steer(self.hedef_aci, self.max_steer_rad, ters_isaret=False)

        self.cart_pub.publish(m)


def main(args=None):
    rclpy.init(args=args)
    node = GazeboAdaptor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
