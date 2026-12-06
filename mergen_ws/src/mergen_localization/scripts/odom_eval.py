#!/usr/bin/env python3
"""Bir odometri tahminini Gazebo ground truth ile karsilastirir.

  ros2 run mergen_localization odom_eval.py --ros-args -p estimate_topic:=/wheel/odometry

Hizalama: ilk eslesen anda iki yorunge de (0,0,0)'a cekilir; sonra
"baslangica gore" konumlar karsilastirilir (2D: x, y, yaw).
Her saniye: kat edilen yol, konum hatasi (m ve yolun %'si), yaw hatasi.
Cikti: <out_dir>/gt_<label>.tum ve <out_dir>/<label>.tum (varsayilan mergen_ws/results/eval_<zaman>/)
  evo icin:  evo_ape tum gt_wheel.tum wheel.tum -p
"""
import math
import os
import sys
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from nav_msgs.msg import Odometry

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from geo_utils import results_dir, yaw_of  # noqa: E402


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def relative(origin, pose):
    """pose'u origin'in frame'ine tasir (2D)."""
    ox, oy, oth = origin
    x, y, th = pose
    dx, dy = x - ox, y - oy
    c, s = math.cos(-oth), math.sin(-oth)
    return (c * dx - s * dy, s * dx + c * dy, wrap(th - oth))


class OdomEval(Node):
    def __init__(self):
        super().__init__('odom_eval')
        self.declare_parameter('estimate_topic', '/wheel/odometry')
        self.declare_parameter('gt_topic', '/base_pose_ground_truth')
        self.declare_parameter('label', 'est')   # loglarda ve dosya adinda kullanilir
        self.declare_parameter('out_dir', os.path.join(
            results_dir(), time.strftime('eval_%Y%m%d_%H%M')))
        est_topic = self.get_parameter('estimate_topic').value
        self.label = self.get_parameter('label').value
        self.out_dir = self.get_parameter('out_dir').value
        os.makedirs(self.out_dir, exist_ok=True)
        self.f_gt = open(os.path.join(self.out_dir, f'gt_{self.label}.tum'), 'w')
        self.f_est = open(os.path.join(self.out_dir, f'{self.label}.tum'), 'w')

        self.gt = None          # son GT (t, x, y, th)
        self.gt0 = self.est0 = None
        self.dist = 0.0
        self.prev_gt_xy = None
        self.max_err = 0.0
        self.last = None
        self.create_subscription(Odometry, self.get_parameter('gt_topic').value, self.on_gt, 50)
        self.create_subscription(Odometry, est_topic, self.on_est, 50)
        self.create_timer(1.0, self.report)
        self.get_logger().info(f'Karsilastirma: {est_topic} vs ground truth -> {self.out_dir}')

    @staticmethod
    def unpack(m):
        p = m.pose.pose
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        return t, (p.position.x, p.position.y, yaw_of(p.orientation))

    def on_gt(self, m):
        self.gt = self.unpack(m)
        xy = self.gt[1][:2]
        if self.prev_gt_xy is not None and self.gt0 is not None:
            self.dist += math.hypot(xy[0] - self.prev_gt_xy[0], xy[1] - self.prev_gt_xy[1])
        self.prev_gt_xy = xy

    def on_est(self, m):
        if self.gt is None:
            return
        t, est = self.unpack(m)
        if self.gt0 is None:
            self.gt0, self.est0 = self.gt[1], est
        g = relative(self.gt0, self.gt[1])
        e = relative(self.est0, est)
        err = math.hypot(g[0] - e[0], g[1] - e[1])
        self.max_err = max(self.max_err, err)
        self.last = (g, e, err, wrap(e[2] - g[2]))
        for f, p in ((self.f_gt, g), (self.f_est, e)):
            f.write(f'{t:.6f} {p[0]:.4f} {p[1]:.4f} 0 0 0 {math.sin(p[2] / 2):.6f} {math.cos(p[2] / 2):.6f}\n')

    def report(self):
        if self.last is None:
            self.get_logger().info('Veri bekleniyor...', throttle_duration_sec=5.0)
            return
        g, e, err, eyaw = self.last
        pct = 100.0 * err / self.dist if self.dist > 1.0 else float('nan')
        self.get_logger().info(
            f'[{self.label:>5}] yol={self.dist:6.1f} m | konum hatasi={err:5.2f} m ({pct:4.1f}%) '
            f'max={self.max_err:5.2f} m | yaw hatasi={math.degrees(eyaw):+6.2f} deg')

    def destroy_node(self):
        self.f_gt.close()
        self.f_est.close()
        super().destroy_node()


def main():
    rclpy.init()
    n = OdomEval()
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
