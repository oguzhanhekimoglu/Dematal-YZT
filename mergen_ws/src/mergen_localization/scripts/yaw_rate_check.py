#!/usr/bin/env python3
"""Yaw hizi kaynaklarini ground truth ile karsilastirir: IMU, teker odometrisi, EKF.

  ros2 run mergen_localization yaw_rate_check.py --ros-args -p use_sim_time:=true -p duration:=90

Soru: EKF yaw hizini gercekten IMU'dan mi aliyor, ve IMU'nun kendisi dogru mu?

Her kaynak icin:
  - DURURKEN ortalama yaw hizi  -> bias (arac durdugu icin gercek deger 0)
  - HAREKETTE ortalama hata ve std (GT'ye gore, en yakin GT ornegiyle eslestirilerek)
  - KUMULATIF yon hatasi: kaynagin yaw hizini zamanla topla, GT'nin yon degisimiyle kiyasla.
    Kayma (drift) tam olarak budur; anlik gurultu birbirini goturur, bias birikir.
Sonuclar <workspace>/results/yaw_check_<zaman>.csv dosyasina da yazilir.
"""
import bisect
import math
import os
import sys
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from geo_utils import results_dir, yaw_of  # noqa: E402


def stamp(h):
    return h.stamp.sec + h.stamp.nanosec * 1e-9


class YawRateCheck(Node):
    def __init__(self):
        super().__init__('yaw_rate_check')
        self.declare_parameter('duration', 90.0)
        self.declare_parameter('ekf_topic', '/odometry/filtered')
        self.duration = self.get_parameter('duration').value
        # kaynak adi -> [(t, wz)]
        # p3d = Gazebo'nun fizik motorundaki govde hizi (ground truth mesajinin twist'i).
        # GT ise KONUMDAN (yon acisinin turevi) hesaplanir. Ikisi farkliysa sorun sim fiziginde.
        self.data = {'imu': [], 'wheel': [], 'ekf': [], 'p3d': []}
        self.gt = []          # (t, yaw, wz, speed)
        self.create_subscription(Odometry, '/base_pose_ground_truth', self.on_gt, 100)
        self.create_subscription(Imu, '/imu', lambda m: self.data['imu'].append(
            (stamp(m.header), m.angular_velocity.z)), 200)
        self.create_subscription(Odometry, '/wheel/odometry', lambda m: self.data['wheel'].append(
            (stamp(m.header), m.twist.twist.angular.z)), 200)
        self.create_subscription(Odometry, self.get_parameter('ekf_topic').value,
                                 lambda m: self.data['ekf'].append(
                                     (stamp(m.header), m.twist.twist.angular.z)), 200)
        self.t0 = None
        self.get_logger().info(f'{self.duration:.0f} s kayit (sim saati)...')

    def on_gt(self, m):
        t = stamp(m.header)
        v = m.twist.twist.linear
        self.gt.append((t, yaw_of(m.pose.pose.orientation), m.twist.twist.angular.z, math.hypot(v.x, v.y)))
        self.data['p3d'].append((t, m.twist.twist.angular.z))
        if self.t0 is None:
            self.t0 = t

    def done(self):
        return self.t0 is not None and self.gt and self.gt[-1][0] - self.t0 >= self.duration

    def report(self):
        gt_t = [g[0] for g in self.gt]
        # GT yonunu sar-ac (unwrap): kumulatif aci
        unwrapped, off = [], 0.0
        for i, g in enumerate(self.gt):
            if i:
                d = g[1] - self.gt[i - 1][1]
                if d > math.pi:
                    off -= 2 * math.pi
                elif d < -math.pi:
                    off += 2 * math.pi
            unwrapped.append(g[1] + off)
        # GT yaw hizini konumdan turet (p3d twist'ine guvenmeden): merkezi fark
        gt_w = [0.0] * len(self.gt)
        for i in range(1, len(self.gt) - 1):
            dt = self.gt[i + 1][0] - self.gt[i - 1][0]
            if dt > 0:
                gt_w[i] = (unwrapped[i + 1] - unwrapped[i - 1]) / dt

        def gt_at(t):
            i = min(max(bisect.bisect_left(gt_t, t), 0), len(gt_t) - 1)
            return i

        t_end = self.gt[-1][0]
        gt_total = math.degrees(unwrapped[-1] - unwrapped[0])
        self.get_logger().info(f'GT: {len(self.gt)} ornek, {t_end - self.t0:.0f} s, toplam yon degisimi {gt_total:+.1f} deg')
        rows = []
        hdr = f"{'kaynak':6} | {'dururken ort (bias)':>20} | {'harekette hata ort/std':>24} | {'kumulatif yon hatasi':>21}"
        lines = [hdr, '-' * len(hdr)]
        for name, ser in self.data.items():
            ser = [s for s in ser if self.t0 <= s[0] <= t_end]
            if len(ser) < 10:
                lines.append(f'{name:6} | VERI YOK ({len(ser)} ornek)')
                continue
            rest, err, integ, prev_t = [], [], 0.0, None
            for t, w in ser:
                i = gt_at(t)
                if self.gt[i][3] < 0.02:
                    rest.append(w)
                else:
                    err.append(w - gt_w[i])
                if prev_t is not None:
                    integ += w * (t - prev_t)
                prev_t = t
                rows.append((name, t - self.t0, w, gt_w[i], self.gt[i][3]))
            i0, i1 = gt_at(ser[0][0]), gt_at(ser[-1][0])
            gt_change = unwrapped[i1] - unwrapped[i0]
            mean = lambda x: sum(x) / len(x) if x else float('nan')
            std = lambda x: math.sqrt(sum((v - mean(x)) ** 2 for v in x) / len(x)) if x else float('nan')
            lines.append(
                f'{name:6} | {math.degrees(mean(rest)):+8.3f} deg/s (n={len(rest):4d}) | '
                f'{math.degrees(mean(err)):+7.3f} / {math.degrees(std(err)):6.3f} deg/s | '
                f'{math.degrees(integ - gt_change):+8.2f} deg / {math.degrees(gt_change):+.0f}')
        # Evre bazinda: dururken / duz / sola / saga. Virajda hata, GT donus hizinin yuzdesi (olcek hatasi).
        def phase(w, v):
            if v < 0.02:
                return 'dururken'
            if abs(w) < 0.02:
                return 'duz'
            return 'sola' if w > 0 else 'saga'
        ph = {}
        for name, t, w, gw, v in rows:
            ph.setdefault((name, phase(gw, v)), []).append((w - gw, gw))
        lines.append('')
        lines.append(f"{'kaynak':6} | {'dururken':>10} | {'duz':>10} | {'sola':>8} | {'saga':>8}   (deg/s; virajda %)")
        for name in self.data:
            cells = []
            for p_ in ('dururken', 'duz', 'sola', 'saga'):
                L = ph.get((name, p_), [])
                if not L:
                    cells.append('-')
                    continue
                me = sum(x[0] for x in L) / len(L)
                mw = sum(x[1] for x in L) / len(L)
                cells.append(f'{100 * me / mw:+.2f}%' if p_ in ('sola', 'saga') else f'{math.degrees(me):+.3f}')
            lines.append(f'{name:6} | {cells[0]:>10} | {cells[1]:>10} | {cells[2]:>8} | {cells[3]:>8}')
        for ln in lines:
            self.get_logger().info(ln)
        os.makedirs(results_dir(), exist_ok=True)
        path = os.path.join(results_dir(), time.strftime('yaw_check_%Y%m%d_%H%M%S.csv'))
        with open(path, 'w') as f:
            f.write('kaynak,t,wz,gt_wz,gt_hiz\n')
            for r in rows:
                f.write('%s,%.4f,%.6f,%.6f,%.3f\n' % r)
        self.get_logger().info(f'CSV: {path}')


def main():
    rclpy.init()
    n = YawRateCheck()
    try:
        while rclpy.ok() and not n.done():
            rclpy.spin_once(n, timeout_sec=0.1)
        if n.gt:
            n.report()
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
