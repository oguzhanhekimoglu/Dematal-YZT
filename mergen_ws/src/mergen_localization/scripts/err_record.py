#!/usr/bin/env python3
"""Lokalizasyon hatasinin ZAMAN SERISI icin ham kayit (tam hiz, seyreltme yok).

  ros2 run mergen_localization err_record.py --ros-args -p use_sim_time:=true \
      -p out:=<dosya.csv> -p duration:=88.0

Her mesaj icin bir satir:  topic, stamp, recv, x, y, yaw, vx, wz
  stamp = mesajin header zamani (olcumun/tahminin AIT OLDUGU an)
  recv  = dugumun mesaji aldigi an (sim saati). recv - stamp = iletim gecikmesi.
/gps/fix icin x,y bos (sadece zamanlama: GPS guncellemelerinin fazi).
Analiz: err_analyze.py <dosya.csv>
"""
import math
import os

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import NavSatFix

TOPICS = ['/odometry/global', '/odometry/local', '/odometry/gps', '/wheel/odometry',
          '/base_pose_ground_truth']


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def st(h):
    return h.stamp.sec + h.stamp.nanosec * 1e-9


class ErrRecord(Node):
    def __init__(self):
        super().__init__('err_record')
        self.declare_parameter('out', 'err_record.csv')
        self.declare_parameter('duration', 0.0)
        self.out = self.get_parameter('out').value
        self.duration = self.get_parameter('duration').value
        os.makedirs(os.path.dirname(os.path.abspath(self.out)), exist_ok=True)
        self.f = open(self.out, 'w')
        self.f.write('topic,stamp,recv,x,y,yaw,vx,wz\n')
        self.t0 = None
        self.n = 0
        for t in TOPICS:
            self.create_subscription(Odometry, t, lambda m, t=t: self.on_odom(t, m), 200)
        self.create_subscription(NavSatFix, '/gps/fix', self.on_fix, 50)
        self.get_logger().info(f'kayit -> {self.out}')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_odom(self, topic, m):
        p, tw = m.pose.pose, m.twist.twist
        r = self.now()
        self.f.write(f'{topic},{st(m.header):.4f},{r:.4f},{p.position.x:.4f},{p.position.y:.4f},'
                     f'{yaw_of(p.orientation):.6f},{tw.linear.x:.4f},{tw.angular.z:.5f}\n')
        self.n += 1
        if self.t0 is None and topic == '/base_pose_ground_truth':
            self.t0 = r
        if self.duration > 0 and self.t0 is not None and r - self.t0 >= self.duration:
            self.f.close()
            self.get_logger().info(f'{self.n} satir yazildi: {self.out}')
            raise SystemExit

    def on_fix(self, m):
        self.f.write(f'/gps/fix,{st(m.header):.4f},{self.now():.4f},,,,,\n')


def main():
    rclpy.init()
    node = ErrRecord()
    try:
        rclpy.spin(node)
    except (SystemExit, KeyboardInterrupt):
        pass
    finally:
        if not node.f.closed:
            node.f.close()


if __name__ == '__main__':
    main()
