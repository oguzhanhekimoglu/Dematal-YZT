#!/usr/bin/env python3
"""GEOJSON hedeflerine gore lokalizasyonu degerlendirir (SIM; gercek yerler GEOJSON'daki sim_world_x/y).

  ros2 run mergen_localization goal_eval.py --ros-args -p geojson_file:=<dosya> -p use_sim_time:=true

Iki olcu:
 1) GOVDE CERCEVESINDE HEDEF HATASI. Hedef, aracin on ucuna gore "ne kadar ileride / solda":
       tahmin : v_est = R(psi_est)^T (g_map   - on_uc_est)
       gercek : v_gt  = R(psi_gt)^T  (g_dunya - on_uc_gt)
    hata = v_est - v_gt  (x: ileri/geri, y: yanal). map ile Gazebo dunyasi arasindaki cerceve
    farkindan bagimsizdir; kontrolcunun kullandigi bilgi tam olarak budur.
    Her hedef icin, araç hedefe GERCEKTEN en yakinken raporlanir.
 2) YARISMA SORUSU: arac, KENDI TAHMININE gore hedefe en yakin oldugu anda gercekte ne kadar uzak?
    (Kontrolcu tahmine gore durur; puan gercek on ucun hedefe uzakligina gore verilir.)

Tahmin (50 Hz) ile GT (100 Hz) ayni ana interpolasyonla esitlenir (5 m/s'de 10 ms = 5 cm).
"""
import bisect
from collections import deque
import json
import math
import os
import sys
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from geometry_msgs.msg import PoseArray
from nav_msgs.msg import Odometry
from tf2_ros import Buffer, TransformListener

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from geo_utils import results_dir, yaw_of  # noqa: E402

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=ReliabilityPolicy.RELIABLE)


def stamp(h):
    return h.stamp.sec + h.stamp.nanosec * 1e-9


def body_vec(px, py, yaw, gx, gy):
    dx, dy = gx - px, gy - py
    c, s = math.cos(yaw), math.sin(yaw)
    return c * dx + s * dy, -s * dx + c * dy


class GoalEval(Node):
    def __init__(self):
        super().__init__('goal_eval')
        self.declare_parameter('geojson_file', '')
        self.declare_parameter('estimate_topic', '/odometry/global')
        self.declare_parameter('duration', 0.0)        # >0: bu kadar sim saniyesi sonra raporla ve cik
        self.declare_parameter('near_m', 5.0)          # "hedefe yakin" sayilan gercek mesafe
        with open(self.get_parameter('geojson_file').value) as f:
            gj = json.load(f)
        feats_raw = gj['features'] if gj.get('type') == 'FeatureCollection' else [gj]
        feats = [ft for ft in feats_raw if (ft.get('geometry') or {}).get('type') == 'Point']
        self.names = [(ft.get('properties') or {}).get('name', f'hedef_{i + 1}') for i, ft in enumerate(feats)]
        self.truth = [
            (props['sim_world_x'], props['sim_world_y'])
            if ('sim_world_x' in props and 'sim_world_y' in props) else None
            for props in ((ft.get('properties') or {}) for ft in feats)
        ]
        self.duration = self.get_parameter('duration').value
        self.near = self.get_parameter('near_m').value
        n = len(self.names)
        self.goals_map = None
        self.front = None                      # (fx, fy) base_link -> front_tip
        self.gt = []                           # (t, x, y, yaw)
        self.best_true = [None] * n            # gercek mesafe min aninda: (d_true, d_est, ex, ey, t)
        self.best_est = [None] * n             # tahmini mesafe min aninda: (d_est, d_true, t)
        self.worst_near = [(0.0, 0.0, 0.0, 0.0)] * n  # near_m icinde en buyuk |hata|: (|h|, ileri, yanal, o anki d_true)
        self.t0 = None
        self.miss = {'once': 0, 'tamam': 0}   # 'once': tahmin GT penceresinden eski (atilir)
        self.pending = deque()               # GT'den once gelen tahminler: (t, x, y, yaw)
        self.tf_buf = Buffer()
        self.tf_lis = TransformListener(self.tf_buf, self)
        self.create_subscription(PoseArray, '/goals', self.on_goals, LATCHED)
        self.create_subscription(Odometry, '/base_pose_ground_truth', self.on_gt, 100)
        self.create_subscription(Odometry, self.get_parameter('estimate_topic').value, self.on_est, 50)
        self.create_timer(10.0, self.report)
        self.get_logger().info(f'{n} hedef, gercek yerler GEOJSON sim_world_x/y alanlarindan')

    def on_goals(self, m):
        self.goals_map = [(p.position.x, p.position.y) for p in m.poses]
        self.get_logger().info(f'/goals alindi ({len(self.goals_map)} hedef, map)')

    def on_gt(self, m):
        p = m.pose.pose
        self.gt.append((stamp(m.header), p.position.x, p.position.y, yaw_of(p.orientation)))
        if self.t0 is None:
            self.t0 = self.gt[-1][0]
        if len(self.gt) > 400:
            del self.gt[:200]
        # bekleyen tahminler: artik GT ile kapsananlar islenir (tahmin GT'den once gelebiliyor)
        while self.pending and self.pending[0][0] <= self.gt[-1][0]:
            self.process(*self.pending.popleft())

    def gt_at(self, t):
        ts = [g[0] for g in self.gt]
        i = bisect.bisect_left(ts, t)
        if i == 0 or i >= len(ts):
            self.miss['once'] += 1
            if self.miss['once'] % 500 == 1:
                self.get_logger().warn(f'GT eslesmedi: tahmin t={t:.3f}, GT [{ts[0] if ts else 0:.3f}, '
                                       f'{ts[-1] if ts else 0:.3f}] {self.miss}')
            return None
        self.miss['tamam'] += 1
        a, b = self.gt[i - 1], self.gt[i]
        w = (t - a[0]) / (b[0] - a[0]) if b[0] > a[0] else 0.0
        dyaw = math.atan2(math.sin(b[3] - a[3]), math.cos(b[3] - a[3]))
        return a[1] + w * (b[1] - a[1]), a[2] + w * (b[2] - a[2]), a[3] + w * dyaw

    def on_est(self, m):
        if self.goals_map is None:
            return
        if self.front is None:
            try:
                tr = self.tf_buf.lookup_transform('base_link', 'front_tip', rclpy.time.Time()).transform
                self.front = (tr.translation.x, tr.translation.y)
                self.get_logger().info(f'front_tip ofseti (TF): ({self.front[0]:.3f}, {self.front[1]:.3f}) m')
            except Exception:  # noqa: BLE001
                return
        p = m.pose.pose
        self.pending.append((stamp(m.header), p.position.x, p.position.y, yaw_of(p.orientation)))
        if self.gt and self.pending[0][0] <= self.gt[-1][0]:
            self.process(*self.pending.popleft())

    def process(self, t, px, py, ye):
        g = self.gt_at(t)
        if g is None:
            return
        fx, fy = self.front
        fex = px + fx * math.cos(ye) - fy * math.sin(ye)
        fey = py + fx * math.sin(ye) + fy * math.cos(ye)
        gx, gy, yg = g
        fgx = gx + fx * math.cos(yg) - fy * math.sin(yg)
        fgy = gy + fx * math.sin(yg) + fy * math.cos(yg)
        for i, ((mx, my), tr) in enumerate(zip(self.goals_map, self.truth)):
            if tr is None:
                continue
            wx, wy = tr
            ve = body_vec(fex, fey, ye, mx, my)
            vg = body_vec(fgx, fgy, yg, wx, wy)
            d_est, d_true = math.hypot(*ve), math.hypot(*vg)
            ex, ey = ve[0] - vg[0], ve[1] - vg[1]
            if self.best_true[i] is None or d_true < self.best_true[i][0]:
                self.best_true[i] = (d_true, d_est, ex, ey, t)
            if self.best_est[i] is None or d_est < self.best_est[i][0]:
                self.best_est[i] = (d_est, d_true, t)
            if d_true < self.near and math.hypot(ex, ey) > self.worst_near[i][0]:
                self.worst_near[i] = (math.hypot(ex, ey), ex, ey, d_true)
        if self.duration > 0 and self.t0 is not None and t - self.t0 >= self.duration:
            self.report(final=True)
            raise SystemExit

    def report(self, final=False):
        if self.goals_map is None:
            self.get_logger().info('/goals bekleniyor (harita henuz kurulmadi?)')
            return
        lines = [f"{'hedef':8} | {'gercekte en yakin':>17} | {'o anki hata ileri/yanal':>24} | {'5 m icinde max (ileri/yanal @mesafe)':>36} | "
                 f"{'tahmine gore en yakin -> gercek':>32}"]
        rows = []
        for i, name in enumerate(self.names):
            bt, be = self.best_true[i], self.best_est[i]
            if bt is None:
                lines.append(f'{name:8} | veri yok')
                continue
            ok = 'OK' if be[1] <= 1.0 else 'KACIRDI'
            wn = self.worst_near[i]
            lines.append(f'{name:8} | {bt[0]:15.2f} m | {bt[2]:+9.3f} / {bt[3]:+7.3f} m | '
                         f'{wn[0]:5.3f} m ({wn[1]:+.3f}/{wn[2]:+.3f} @{wn[3]:.1f} m) | '
                         f'{be[0]:6.2f} m -> {be[1]:6.2f} m  {ok}')
            rows.append((name, bt[0], bt[1], bt[2], bt[3], wn[0], wn[1], wn[2], wn[3], be[0], be[1]))
        for ln in lines:
            self.get_logger().info(ln)
        if final:
            os.makedirs(results_dir(), exist_ok=True)
            path = os.path.join(results_dir(), time.strftime('goal_eval_%Y%m%d_%H%M%S.csv'))
            with open(path, 'w') as f:
                f.write('hedef,gercek_min_m,o_an_tahmini_m,hata_ileri_m,hata_yanal_m,yakinda_max_hata_m,'
                        'yakinda_max_ileri_m,yakinda_max_yanal_m,yakinda_max_mesafe_m,'
                        'tahmin_min_m,tahmin_min_aninda_gercek_m\n')
                for r in rows:
                    f.write('%s' % r[0] + ''.join(',%.3f' % v for v in r[1:]) + '\n')
            self.get_logger().info(f'CSV: {path}')


def main():
    rclpy.init()
    node = GoalEval()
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
