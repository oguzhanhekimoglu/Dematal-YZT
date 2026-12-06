#!/usr/bin/env python3
"""CARLA -> bizim lokalizasyon zinciri: sanal arka teker enkoderleri (JointState).

  /demetal/odom (koprunun KUSURSUZ konum+hiz, sim saati)  ->  /joint_states (arka sol/sag teker acisi + hizi)

Neden: CARLA'da enkoder sensoru yok. Gazebo'daki zinciri (sensor_model.py -> wheel_odometry.py) degistirmeden
kullanmak icin gercek hiz ve donus hizindan "tekerlerin ne kadar dondugunu" uretiriz:
    v_sol = v - w * iz/2 ,  v_sag = v + w * iz/2 ,  teker acisal hizi = v_teker / r
Hatalar (yaricap olcegi, enkoder adimi) burada DEGIL, sensor_model.py'de eklenir (Gazebo ile ayni).
Sinir: tekerler govde hizindan turetildigi icin PATINAJ yok (gercek enkoder kayinca govdeden farkli olcer).
r ve iz wheel_odometry.py ile AYNI olmali (ikisi birbirinin tersi; CARLA'nin gercek degeri onemli degil).
Donus hizi gercek yon farkindan (w = d(yaw)/dt): tek adimlik fark, sim adimi 50 ms.
"""
import math
import os
import sys

import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from geo_utils import yaw_of  # noqa: E402


class CarlaAdaptor(Node):
    def __init__(self):
        super().__init__('carla_adaptor')
        p = self.declare_parameter
        p('left_joint', 'rear_left_wheel_joint')
        p('right_joint', 'rear_right_wheel_joint')
        p('wheel_radius', 0.2575)        # wheel_odometry.py varsayilani ile ayni
        p('track_width', 1.07112)
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.lj, self.rj, self.r, self.iz = g('left_joint'), g('right_joint'), g('wheel_radius'), g('track_width')
        self.aci = [0.0, 0.0]            # birikmis teker acisi (rad)
        self.son = None                  # (t, yaw)
        self.pub = self.create_publisher(JointState, '/joint_states', 50)
        self.create_subscription(Odometry, '/demetal/odom', self.cb, 50)
        self.get_logger().info(f'sanal enkoder: r={self.r} m, iz={self.iz} m  (/demetal/odom -> /joint_states)')

    def cb(self, m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        yaw = yaw_of(m.pose.pose.orientation)
        v = m.twist.twist.linear.x
        if self.son is None or t <= self.son[0]:
            self.son = (t, yaw)
            return
        dt = t - self.son[0]
        w = ((yaw - self.son[1] + math.pi) % (2 * math.pi) - math.pi) / dt
        self.son = (t, yaw)
        hiz = [(v - w * self.iz / 2.0) / self.r, (v + w * self.iz / 2.0) / self.r]   # rad/s
        for i in range(2):
            self.aci[i] += hiz[i] * dt
        js = JointState()
        js.header = m.header
        js.header.frame_id = ''
        js.name = [self.lj, self.rj]
        js.position = list(self.aci)
        js.velocity = hiz
        self.pub.publish(js)


def main():
    rclpy.init()
    n = CarlaAdaptor()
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
