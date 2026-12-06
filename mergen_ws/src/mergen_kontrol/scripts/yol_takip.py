#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Ortak Pure Pursuit yol takip dugumu (simulator ve arac bagimsiz).

Girdiler:
  /plan                  (nav_msgs/Path, transient_local)
  <konum_topic>          (nav_msgs/Odometry, varsayilan /odometry/global; base_link pozu)
  /karar/komut           (std_msgs/String JSON: {mod, hedef_hiz, neden})
  /demetal/arac_olculeri (std_msgs/String JSON: {dingil_m}, dingil_m=='auto' iken)

Ciktilar (sim saatinde 20 Hz):
  /arac/komut            (ackermann_msgs/AckermannDriveStamped)
  /kontrol/durum         (std_msgs/String JSON: kalan_m, bakma_noktasi, egrilik, hedef_hiz, bitti)
"""
import json
import math

from ackermann_msgs.msg import AckermannDriveStamped
from nav_msgs.msg import Odometry, Path
from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

from mergen_kontrol.pure_pursuit import PurePursuitKontrolcu, plan_yok_komutu, pose_donustur, quat_to_yaw


LATCHED = QoSProfile(
    depth=1,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
    reliability=ReliabilityPolicy.RELIABLE,
)


class YolTakipDugumu(Node):
    """Standart /plan ve Odometry'den /arac/komut ureten kontrol dugumu."""

    def __init__(self):
        super().__init__('yol_takip')
        self.declare_parameter('konum_topic', '/odometry/global')
        self.declare_parameter(
            'dingil_m', 'auto', ParameterDescriptor(dynamic_typing=True)
        )
        self.declare_parameter('varsayilan_hiz', 3.0)
        self.declare_parameter('wp_lookahead_min', 3.0)
        self.declare_parameter('wp_lookahead_k', 0.8)
        self.declare_parameter('wp_yanal_ivme', 1.5)
        self.declare_parameter('wp_fren_ivme', 1.0)
        self.declare_parameter('wp_min_hiz', 0.8)
        self.declare_parameter('wp_bitis_m', 0.0)  # durma karari agacta (hiz 0); plan sonu kesin hedef
        self.declare_parameter('kontrol_hz', 20.0)
        self.declare_parameter('odom_zaman_asimi_s', 1.0)
        self.declare_parameter('karar_zaman_asimi_s', 2.0)

        p = lambda ad: self.get_parameter(ad).value
        self.konum_topic = str(p('konum_topic'))
        self.kontrol_hz = max(1.0, float(p('kontrol_hz')))
        self.odom_timeout = float(p('odom_zaman_asimi_s'))
        self.karar_timeout = float(p('karar_zaman_asimi_s'))

        dingil_ham = p('dingil_m')
        self.dingil_oto = isinstance(dingil_ham, str) and dingil_ham.strip().lower() in ('', 'auto')
        if self.dingil_oto:
            dingil_val = 1.50
        else:
            dingil_val = float(dingil_ham)

        self.pp = PurePursuitKontrolcu(
            dingil_m=dingil_val,
            varsayilan_hiz=float(p('varsayilan_hiz')),
            wp_lookahead_min=float(p('wp_lookahead_min')),
            wp_lookahead_k=float(p('wp_lookahead_k')),
            wp_yanal_ivme=float(p('wp_yanal_ivme')),
            wp_fren_ivme=float(p('wp_fren_ivme')),
            wp_min_hiz=float(p('wp_min_hiz')),
            wp_bitis_m=float(p('wp_bitis_m')),
        )

        self.plan_frame = None
        self.odom_msg = None
        self.odom_t = -1.0
        self.child_frame_uyari = False

        self.karar_alindi = False
        self.karar_mod = ''
        self.karar_hiz = 0.0
        self.karar_t = -1.0

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.komut_pub = self.create_publisher(AckermannDriveStamped, '/arac/komut', 10)
        self.durum_pub = self.create_publisher(String, '/kontrol/durum', 10)

        self.create_subscription(Path, '/plan', self.on_plan, LATCHED)
        self.create_subscription(Odometry, self.konum_topic, self.on_odom, 20)
        self.create_subscription(String, '/karar/komut', self.on_karar, 10)
        if self.dingil_oto:
            self.create_subscription(String, '/demetal/arac_olculeri', self.on_olculer, LATCHED)

        self.create_timer(1.0 / self.kontrol_hz, self.tick)
        self.get_logger().info(
            'yol_takip hazir: konum=%s, dingil=%s (%.2f m), varsayilan_hiz=%.2f m/s, %.1f Hz'
            % (self.konum_topic, 'auto' if self.dingil_oto else 'sabit', self.pp.L,
               self.pp.varsayilan_hiz, self.kontrol_hz)
        )

    def _sim_now_s(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def on_olculer(self, msg: String):
        try:
            d = json.loads(msg.data)
        except ValueError:
            return
        if 'dingil_m' in d:
            yeni_l = float(d['dingil_m'])
            if yeni_l > 0.0:
                self.pp.dingil_ayarla(yeni_l)
                self.get_logger().info('Arac olculerinden dingil_m=%.3f m alindi' % yeni_l)

    def on_plan(self, msg: Path):
        n = len(msg.poses)
        if n == 0:
            self.plan_frame = None
            self.pp.rota_guncelle([])
            self.get_logger().warn('Bos /plan mesaji alindi')
            return

        xy = []
        yaws = []
        hepsi_birim = True
        for ps in msg.poses:
            pos = ps.pose.position
            q = ps.pose.orientation
            xy.append((float(pos.x), float(pos.y)))
            yaws.append(quat_to_yaw(float(q.x), float(q.y), float(q.z), float(q.w)))
            if abs(q.x) > 1e-4 or abs(q.y) > 1e-4 or abs(q.z) > 1e-4 or abs(q.w - 1.0) > 1e-4:
                hepsi_birim = False

        yeni_frame = msg.header.frame_id or 'map'
        if yeni_frame == self.plan_frame and xy == getattr(self, '_son_plan_xy', None):
            return  # ayni plan tekrar geldi: rota ilerlemesini sifirlama (kesisen rotada geri sapma olur)
        self._son_plan_xy = xy
        self.plan_frame = yeni_frame
        self.pp.rota_guncelle(xy, yaw=None if hepsi_birim else yaws)
        self.get_logger().info(
            '/plan guncellendi: %d nokta, uzunluk %.1f m, cerceve=%s'
            % (n, self.pp.uzunluk, self.plan_frame)
        )

    def on_odom(self, msg: Odometry):
        self.odom_msg = msg
        now_s = self._sim_now_s()
        if now_s > 0.0:
            self.odom_t = now_s
        if not self.child_frame_uyari and msg.child_frame_id and msg.child_frame_id != 'base_link':
            self.child_frame_uyari = True
            self.get_logger().warn(
                "Odometry child_frame_id='%s' ('base_link' bekleniyordu)" % msg.child_frame_id
            )

    def on_karar(self, msg: String):
        try:
            d = json.loads(msg.data)
        except ValueError:
            return
        self.karar_mod = str(d.get('mod', '')).strip().lower()
        self.karar_neden = str(d.get('neden', '')).strip().lower()
        self.karar_hiz = max(0.0, float(d.get('hedef_hiz', 0.0)))
        self.karar_alindi = True
        now_s = self._sim_now_s()
        if now_s > 0.0:
            self.karar_t = now_s

    def _komut_yayinla(self, stamp_msg, aci_rad: float, hiz: float, durum: dict):
        cmd = AckermannDriveStamped()
        cmd.header.stamp = stamp_msg
        cmd.header.frame_id = 'base_link'
        cmd.drive.steering_angle = float(aci_rad)
        cmd.drive.speed = max(0.0, float(hiz))
        cmd.drive.acceleration = 0.0
        self.komut_pub.publish(cmd)
        self.durum_pub.publish(String(data=json.dumps(durum, ensure_ascii=False)))

    def tick(self):
        now_ros = self.get_clock().now()
        now_s = now_ros.nanoseconds * 1e-9
        if now_s <= 0.0:
            return
        stamp_msg = now_ros.to_msg()

        bos_durum = {
            'kalan_m': round(float(self.pp.kalan), 2),
            'bakma_noktasi': None,
            'egrilik': 0.0,
            'hedef_hiz': 0.0,
            'bitti': bool(self.pp.bitti),
        }

        if self.odom_msg is not None and self.odom_t > 0.0 and (now_s - self.odom_t) > self.odom_timeout:
            self.get_logger().warn(
                'Konum verisi bayat (%.2f s) — arac durduruluyor' % (now_s - self.odom_t),
                throttle_duration_sec=2.0,
            )
            self._komut_yayinla(stamp_msg, 0.0, 0.0, bos_durum)
            return

        if self.plan_frame is None or len(self.pp.xy) == 0:
            # Plansiz duz ilerleme YALNIZ yon aramada (GPS yonu icin 15 m duz surus; datum yokken plan da yok).
            # Baska durumda plan yoksa dur: CARLA testi 06.12'de planlayici coktu, arac plansiz 50 m duz gitti.
            if getattr(self, 'karar_neden', '') != 'yon_arama':
                self.get_logger().warn('/plan yok ve yon aramasi degil — arac durduruluyor', throttle_duration_sec=5.0)
                self._komut_yayinla(stamp_msg, 0.0, 0.0, bos_durum)
                return
            karar_bayat = self.karar_t > 0.0 and (now_s - self.karar_t) > self.karar_timeout
            aci_duz, v_duz, durum_etiket = plan_yok_komutu(
                self.karar_alindi, karar_bayat, self.karar_mod, self.karar_hiz, max_hiz=2.0
            )
            if durum_etiket is not None:
                duz_durum = dict(bos_durum)
                duz_durum['hedef_hiz'] = round(v_duz, 2)
                duz_durum['durum'] = durum_etiket
                self._komut_yayinla(stamp_msg, aci_duz, v_duz, duz_durum)
            else:
                self._komut_yayinla(stamp_msg, 0.0, 0.0, bos_durum)
            return

        if self.odom_msg is None:
            self._komut_yayinla(stamp_msg, 0.0, 0.0, bos_durum)
            return

        odom = self.odom_msg
        odom_frame = odom.header.frame_id or self.plan_frame
        p = odom.pose.pose.position
        q = odom.pose.pose.orientation

        if odom_frame == self.plan_frame:
            x = float(p.x)
            y = float(p.y)
            yaw_rad = quat_to_yaw(float(q.x), float(q.y), float(q.z), float(q.w))
        else:
            try:
                tf = self.tf_buffer.lookup_transform(
                    self.plan_frame, odom_frame, rclpy.time.Time()
                )
            except TransformException as ex:
                self.get_logger().warn(
                    'TF donusumu yok (%s -> %s): %s — arac durduruluyor'
                    % (odom_frame, self.plan_frame, ex),
                    throttle_duration_sec=2.0,
                )
                self._komut_yayinla(stamp_msg, 0.0, 0.0, bos_durum)
                return
            tr = tf.transform.translation
            rot = tf.transform.rotation
            x, y, yaw_rad = pose_donustur(
                float(p.x), float(p.y), float(p.z),
                float(q.x), float(q.y), float(q.z), float(q.w),
                float(tr.x), float(tr.y), float(tr.z),
                float(rot.x), float(rot.y), float(rot.z), float(rot.w),
            )

        lin = odom.twist.twist.linear
        if odom.child_frame_id in ('', 'base_link'):
            hiz = max(0.0, float(lin.x))
        else:
            hiz = math.hypot(float(lin.x), float(lin.y))

        dur = False
        hedef_hiz_ust = None
        if self.karar_alindi:
            if self.karar_t > 0.0 and (now_s - self.karar_t) > self.karar_timeout:
                self.get_logger().warn(
                    '/karar/komut zaman asimi (%.2f s) — arac durduruluyor'
                    % (now_s - self.karar_t),
                    throttle_duration_sec=2.0,
                )
                dur = True
            elif self.karar_mod == 'dur':
                dur = True
            else:
                hedef_hiz_ust = self.karar_hiz

        delta_rad, v_hedef, durum = self.pp.adim(
            x, y, yaw_rad, hiz, hedef_hiz_ust=hedef_hiz_ust
        )
        if dur:
            v_hedef = 0.0
            durum['hedef_hiz'] = 0.0

        self._komut_yayinla(stamp_msg, delta_rad, v_hedef, durum)


def main(args=None):
    rclpy.init(args=args)
    node = YolTakipDugumu()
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
