#!/usr/bin/env python3
"""Kullanim: ros2 run mergen_localization gps_fit.py <saniye>  (sim + surus calisirken)
GPS (lat/lon -> yerel E,N, gps_heading.py ile ayni formul) ile Gazebo GT antenin
konumu (x,y) arasindaki afin iliskiyi en kucuk kareler ile cikarir.
GT base_link konumuna anten ofseti (0.3018, 0, ...) base_link yaw'i ile eklenir."""
import math, sys
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix
from nav_msgs.msg import Odometry

R = 6378137.0
ANT_X = 0.301769


class Fit(Node):
    def __init__(self):
        super().__init__('gps_fit')
        self.gt = None
        self.rows = []
        self.lat0 = None
        self.create_subscription(Odometry, '/base_pose_ground_truth', self.on_gt, 50)
        self.create_subscription(NavSatFix, '/gps/fix', self.on_fix, 10)

    def on_gt(self, m):
        q = m.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))
        p = m.pose.pose.position
        self.gt = (p.x + ANT_X * math.cos(yaw), p.y + ANT_X * math.sin(yaw))

    def on_fix(self, f):
        if self.gt is None:
            return
        if self.lat0 is None:
            self.lat0, self.lon0 = f.latitude, f.longitude
        e = math.radians(f.longitude - self.lon0) * R * math.cos(math.radians(self.lat0))
        n = math.radians(f.latitude - self.lat0) * R
        self.rows.append((self.gt[0], self.gt[1], e, n))


def main():
    rclpy.init()
    n = Fit()
    end = n.get_clock().now().nanoseconds + int(float(sys.argv[1]) * 1e9)
    while rclpy.ok() and n.get_clock().now().nanoseconds < end:
        rclpy.spin_once(n, timeout_sec=0.1)
    a = np.array(n.rows)
    x, y, e, nn = a.T
    span = math.hypot(x.max() - x.min(), y.max() - y.min())
    A = np.c_[x, y, np.ones_like(x)]
    ce, *_ = np.linalg.lstsq(A, e, rcond=None)
    cn, *_ = np.linalg.lstsq(A, nn, rcond=None)
    M = np.array([[ce[0], ce[1]], [cn[0], cn[1]]])
    U, S, Vt = np.linalg.svd(M)
    rot = U @ Vt
    print(f'{len(a)} ornek, kapsanan alan ~{span:.0f} m')
    print('[E;N] = M [x;y] + t,  M =\n', np.round(M, 5))
    print('tekil degerler (eksen olcekleri):', np.round(S, 5), ' det(M) =', round(float(np.linalg.det(M)), 5))
    print('dondurme acisi:', round(math.degrees(math.atan2(rot[1, 0], rot[0, 0])), 3), 'deg')
    res = np.hypot(A @ ce - e, A @ cn - nn)
    print('artik hata: ort %.3f m, max %.3f m' % (res.mean(), res.max()))


if __name__ == '__main__':
    main()
