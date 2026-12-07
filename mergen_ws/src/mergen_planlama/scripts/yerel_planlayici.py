#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Rota kaydirma tabanli yerel yol planlayici dugumu (simulator bagimsiz).

Girdiler:
  /plan                  (nav_msgs/Path, transient_local, map)
  <konum_topic>          (nav_msgs/Odometry, varsayilan /odometry/global)
  <engel_topic>          (vision_msgs/Detection3DArray, varsayilan /algi/engeller, base_link)
  /demetal/arac_olculeri (std_msgs/String JSON, transient_local)

Ciktilar (10 Hz):
  /plan_yerel            (nav_msgs/Path, transient_local, map)
  /planlama/yerel_durum  (std_msgs/String JSON: durum, taraf, kaydirma_m, engel_s_m)
"""
import json
import math

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener
from vision_msgs.msg import Detection3DArray

from mergen_planlama.park_planlayici import ayak_izi_carpisma_var_mi
from mergen_planlama.yerel_kaydirma import (
    YerelKaydirmaPlanlayici,
    _yol_yay_ve_yon,
    engel_hiz_coz,
)


LATCHED = QoSProfile(
    depth=1,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
    reliability=ReliabilityPolicy.RELIABLE,
)


def _quat_to_yaw(qx: float, qy: float, qz: float, qw: float) -> float:
    return math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))


def _yaw_to_quat(yaw_rad: float):
    return 0.0, 0.0, math.sin(yaw_rad * 0.5), math.cos(yaw_rad * 0.5)


def _pose_2d_donustur(px, py, pyaw, tx, ty, tyaw):
    c, s = math.cos(tyaw), math.sin(tyaw)
    nx = tx + c * px - s * py
    ny = ty + s * px + c * py
    nyaw = math.atan2(math.sin(tyaw + pyaw), math.cos(tyaw + pyaw))
    return nx, ny, nyaw


class YerelPlanlayiciDugumu(Node):
    """/plan uzerinde sabit engellerden yumusak yanal kaydirma ile /plan_yerel uretir."""

    def __init__(self):
        super().__init__('yerel_planlayici')
        self.declare_parameter('plan_topic', '/plan')
        self.declare_parameter('plan_durum_topic', '/planlama/durum')
        self.declare_parameter('yerel_plan_topic', '/plan_yerel')
        self.declare_parameter('yerel_durum_topic', '/planlama/yerel_durum')
        self.declare_parameter('konum_topic', '/odometry/global')
        self.declare_parameter('engel_topic', '/algi/engeller')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('arac_genislik_m', 1.22)
        self.declare_parameter('arac_uzunluk_m', 2.08)
        self.declare_parameter('on_uc_m', 1.8)
        self.declare_parameter('guvenlik_payi_m', 0.6)
        self.declare_parameter('cikis_m', 8.0)
        self.declare_parameter('engel_hafiza_s', 2.0)
        self.declare_parameter('konum_histerezis_m', 0.5)
        self.declare_parameter('min_score', 0.5)
        self.declare_parameter('yayin_hz', 10.0)

        p = lambda ad: self.get_parameter(ad).value
        self.map_frame = str(p('map_frame')).strip() or 'map'
        self.min_score = float(p('min_score'))
        self.yayin_hz = max(1.0, float(p('yayin_hz')))

        self.planlayici = YerelKaydirmaPlanlayici(
            arac_genislik_m=float(p('arac_genislik_m')),
            arac_uzunluk_m=float(p('arac_uzunluk_m')),
            on_uc_m=float(p('on_uc_m')),
            guvenlik_payi_m=float(p('guvenlik_payi_m')),
            cikis_m=float(p('cikis_m')),
            engel_hafiza_s=float(p('engel_hafiza_s')),
            konum_histerezis_m=float(p('konum_histerezis_m')),
        )

        self.plan_xy = []
        self.plan_msg_frame = self.map_frame
        self.park_modu = False
        self.park_hedef_indeks = None
        self.son_odom = None   # (x_map, y_map, yaw_rad, hiz_ms)
        self.bekleyen_gozlemler = []
        self._son_durum = None

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.yerel_plan_pub = self.create_publisher(Path, str(p('yerel_plan_topic')), LATCHED)
        self.yerel_durum_pub = self.create_publisher(String, str(p('yerel_durum_topic')), 10)

        self.create_subscription(Path, str(p('plan_topic')), self.on_plan, LATCHED)
        self.create_subscription(String, str(p('plan_durum_topic')), self.on_plan_durum, LATCHED)
        self.create_subscription(Odometry, str(p('konum_topic')), self.on_odom, 20)
        self.create_subscription(Detection3DArray, str(p('engel_topic')), self.on_engeller, 10)
        self.create_subscription(String, '/demetal/arac_olculeri', self.on_olculer, LATCHED)

        self.create_timer(1.0 / self.yayin_hz, self.tick)
        self.get_logger().info(
            'yerel_planlayici hazir: girdi=%s, cikti=%s, engel=%s'
            % (p('plan_topic'), p('yerel_plan_topic'), p('engel_topic'))
        )

    def _sim_now_s(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def on_olculer(self, msg: String):
        try:
            d = json.loads(msg.data)
        except ValueError:
            return
        self.planlayici.arac_olculeri_guncelle(
            uzunluk_m=d.get('uzunluk_m'),
            on_uc_m=d.get('on_uc_m'),
            genislik_m=d.get('genislik_m'),
        )

    def on_plan(self, msg: Path):
        self.plan_msg_frame = msg.header.frame_id or self.map_frame
        self.plan_xy = [(float(ps.pose.position.x), float(ps.pose.position.y)) for ps in msg.poses]
        if not self.park_modu:
            self.park_hedef_indeks = None

    def on_plan_durum(self, msg: String):
        try:
            d = json.loads(msg.data)
        except ValueError:
            return
        if isinstance(d, dict) and 'park_modu' in d:
            self.park_modu = bool(d.get('park_modu'))
            if self.park_modu and 'park_hedef_indeks' in d and d['park_hedef_indeks'] is not None:
                try:
                    self.park_hedef_indeks = int(d['park_hedef_indeks'])
                except (TypeError, ValueError):
                    self.park_hedef_indeks = None
            elif not self.park_modu:
                self.park_hedef_indeks = None

    def on_odom(self, msg: Odometry):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        frame = msg.header.frame_id or self.map_frame
        px, py = float(p.x), float(p.y)
        pyaw = _quat_to_yaw(float(q.x), float(q.y), float(q.z), float(q.w))
        if frame != self.map_frame:
            try:
                tf = self.tf_buffer.lookup_transform(self.map_frame, frame, rclpy.time.Time())
            except TransformException:
                return
            tr = tf.transform.translation
            rot = tf.transform.rotation
            tyaw = _quat_to_yaw(float(rot.x), float(rot.y), float(rot.z), float(rot.w))
            px, py, pyaw = _pose_2d_donustur(px, py, pyaw, float(tr.x), float(tr.y), tyaw)
        lin = msg.twist.twist.linear
        hiz = float(lin.x) if msg.child_frame_id in ('', 'base_link') else math.hypot(float(lin.x), float(lin.y))
        self.son_odom = (px, py, pyaw, hiz)

    def _frame_to_map(self, frame_id: str):
        frm = (frame_id or 'base_link').strip()
        if frm == self.map_frame:
            return 0.0, 0.0, 0.0
        try:
            tf = self.tf_buffer.lookup_transform(self.map_frame, frm, rclpy.time.Time())
            tr = tf.transform.translation
            rot = tf.transform.rotation
            return float(tr.x), float(tr.y), _quat_to_yaw(
                float(rot.x), float(rot.y), float(rot.z), float(rot.w)
            )
        except TransformException:
            if frm == 'base_link' and self.son_odom is not None:
                return self.son_odom[0], self.son_odom[1], self.son_odom[2]
            return None

    def on_engeller(self, msg: Detection3DArray):
        stamp_s = float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9
        if stamp_s <= 0.0:
            return
        tf_2d = self._frame_to_map(msg.header.frame_id)
        if tf_2d is None:
            return
        tx, ty, tyaw = tf_2d

        gozlemler = []
        for det in msg.detections:
            en_iyi_cid = None
            en_iyi_sc = -1.0
            en_iyi_poz = None
            for res in det.results:
                sc = float(res.hypothesis.score)
                if not math.isfinite(sc) or sc < self.min_score:
                    continue
                cid = str(res.hypothesis.class_id or '').strip().lower()
                if not cid:
                    continue
                if sc > en_iyi_sc:
                    en_iyi_sc = sc
                    en_iyi_cid = cid
                    en_iyi_poz = res.pose.pose
            if en_iyi_cid is None:
                continue

            p = en_iyi_poz.position
            q = en_iyi_poz.orientation
            if abs(p.x) < 1e-6 and abs(p.y) < 1e-6 and abs(p.z) < 1e-6:
                p = det.bbox.center.position
                q = det.bbox.center.orientation
            if not (math.isfinite(p.x) and math.isfinite(p.y)):
                continue

            pyaw = _quat_to_yaw(float(q.x), float(q.y), float(q.z), float(q.w))
            mx, my, myaw = _pose_2d_donustur(float(p.x), float(p.y), pyaw, tx, ty, tyaw)
            gozlemler.append({
                'class_id': en_iyi_cid,
                'x': mx,
                'y': my,
                'yaw': myaw,
                'sx': float(det.bbox.size.x) if det.bbox.size.x > 0.0 else 0.8,
                'sy': float(det.bbox.size.y) if det.bbox.size.y > 0.0 else 0.8,
                'hiz_ms': engel_hiz_coz(det.id),
            })

        self.bekleyen_gozlemler = gozlemler

    def tick(self):
        now_ros = self.get_clock().now()
        now_s = now_ros.nanoseconds * 1e-9
        if now_s <= 0.0:
            return
        stamp_msg = now_ros.to_msg()

        if not self.plan_xy:
            durum_json = {
                'durum': 'serbest',
                'taraf': 'yok',
                'kaydirma_m': 0.0,
                'engel_s_m': None,
            }
            self.yerel_durum_pub.publish(String(data=json.dumps(durum_json, ensure_ascii=False)))
            return

        if self.son_odom is None:
            ax, ay, ayaw, ahiz = self.plan_xy[0][0], self.plan_xy[0][1], 0.0, 0.0
        else:
            ax, ay, ayaw, ahiz = self.son_odom

        if self.park_modu:
            pts = np.asarray(self.plan_xy, dtype=float)
            _s_arr, yaw_arr = _yol_yay_ve_yon(pts)
            self.planlayici._engelleri_guncelle(self.bekleyen_gozlemler, now_s)
            self.bekleyen_gozlemler = []
            engeller_list = [
                {
                    'x': iz['plan_x'],
                    'y': iz['plan_y'],
                    'yaw': iz['plan_yaw'],
                    'sx': iz['plan_sx'],
                    'sy': iz['plan_sy'],
                }
                for iz in self.planlayici._izler
            ]
            # Park yolunu koru (kaydirma ekleme); park_planlayici ile tek tutarli ayak izi kontrolu
            durum_str = 'serbest'
            if len(pts) >= 2 and engeller_list:
                bas_i = 0
                if self.son_odom is not None:
                    d_arac = np.hypot(pts[:, 0] - ax, pts[:, 1] - ay)
                    bas_i = int(np.argmin(d_arac))
                son_i = (
                    min(len(pts) - 1, int(self.park_hedef_indeks))
                    if self.park_hedef_indeks is not None
                    else len(pts) - 1
                )
                if bas_i < son_i and ayak_izi_carpisma_var_mi(
                    pts,
                    yaw_arr,
                    engeller_list,
                    arac_uzunluk_m=self.planlayici.arac_uzunluk_m,
                    arac_genislik_m=self.planlayici.arac_genislik_m,
                    on_uc_m=self.planlayici.on_uc_m,
                    baslangic_indeks=bas_i,
                    bitis_indeks=son_i,
                    yan_pay_m=0.30,
                ):
                    durum_str = 'kapali'
            sonuc = {
                'xy': pts,
                'yaw': yaw_arr,
                'durum': durum_str,
                'taraf': 'yok',
                'kaydirma_m': 0.0,
                'engel_s_m': None,
            }
        else:
            sonuc = self.planlayici.guncelle(
                self.plan_xy, ax, ay, ayaw, ahiz, self.bekleyen_gozlemler, now_s
            )
            self.bekleyen_gozlemler = []

        path = Path()
        path.header.stamp = stamp_msg
        path.header.frame_id = self.plan_msg_frame or self.map_frame
        xy = sonuc['xy']
        yaws = sonuc['yaw']
        for i in range(len(xy)):
            ps = PoseStamped()
            ps.header = path.header
            ps.pose.position.x = float(xy[i, 0])
            ps.pose.position.y = float(xy[i, 1])
            qx, qy, qz, qw = _yaw_to_quat(float(yaws[i]))
            ps.pose.orientation.x = qx
            ps.pose.orientation.y = qy
            ps.pose.orientation.z = qz
            ps.pose.orientation.w = qw
            path.poses.append(ps)
        self.yerel_plan_pub.publish(path)

        durum_json = {
            'durum': sonuc['durum'],
            'taraf': sonuc['taraf'],
            'kaydirma_m': sonuc['kaydirma_m'],
            'engel_s_m': sonuc['engel_s_m'],
        }
        self.yerel_durum_pub.publish(String(data=json.dumps(durum_json, ensure_ascii=False)))

        if sonuc['durum'] != self._son_durum:
            self._son_durum = sonuc['durum']
            self.get_logger().info(
                'Yerel planlama durumu: %s (taraf=%s, kaydirma=%.2f m, engel_s=%s)'
                % (sonuc['durum'], sonuc['taraf'], sonuc['kaydirma_m'], sonuc['engel_s_m'])
            )


def main(args=None):
    rclpy.init(args=args)
    node = YerelPlanlayiciDugumu()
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
