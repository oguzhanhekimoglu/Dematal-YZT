#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Ortak yol takip dugumu (Pure Pursuit + serit + hibrit, simulator ve arac bagimsiz).

Girdiler:
  /plan                  (nav_msgs/Path, transient_local)
  <konum_topic>          (nav_msgs/Odometry, varsayilan /odometry/global; base_link pozu)
  /karar/komut           (std_msgs/String JSON: {mod, hedef_hiz, neden})
  /serit/durum           (std_msgs/String JSON: {aci_rad, guven, kaynak})
  /kontrol/kaynak        (std_msgs/String: 'rota' | 'serit' | 'hibrit')
  /kontrol/ayar          (std_msgs/String JSON: {hedef_hiz, serit_agirlik})
  /demetal/arac_olculeri (std_msgs/String JSON: {dingil_m}, dingil_m=='auto' iken)

Ciktilar (sim saatinde 20 Hz):
  /arac/komut            (ackermann_msgs/AckermannDriveStamped)
  /kontrol/durum         (std_msgs/String JSON: surus_kaynagi, kaynak, kalan_m, hedef_hiz, ...)
"""
import json
import math

from ackermann_msgs.msg import AckermannDriveStamped
from nav_msgs.msg import Odometry, Path
from rcl_interfaces.msg import ParameterDescriptor, SetParametersResult
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

from mergen_kontrol.kaynak_secici import hibrit_karistir, kaynak_coz, serit_modu_komutu
from mergen_kontrol.pure_pursuit import (
    PurePursuitKontrolcu,
    geri_hizalama_acisi,
    plan_yok_komutu,
    pose_donustur,
    quat_to_yaw,
)


LATCHED = QoSProfile(
    depth=1,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
    reliability=ReliabilityPolicy.RELIABLE,
)


class YolTakipDugumu(Node):
    """Standart /plan, Odometry ve /serit/durum'dan /arac/komut ureten kontrol dugumu."""

    def __init__(self):
        super().__init__('yol_takip')
        self.declare_parameter('konum_topic', '/odometry/global')
        self.declare_parameter('plan_topic', '/plan_yerel')
        self.declare_parameter('yedek_plan_topic', '/plan')
        self.declare_parameter('yerel_plan_zaman_asimi_s', 1.0)
        self.declare_parameter(
            'dingil_m', 'auto', ParameterDescriptor(dynamic_typing=True)
        )
        self.declare_parameter('varsayilan_hiz', 3.0)
        self.declare_parameter('wp_lookahead_min', 3.0)
        self.declare_parameter('wp_lookahead_k', 0.8)
        self.declare_parameter('wp_yanal_ivme', 1.0)  # 07.12 CARLA: 1.5 ile R~5 m virajda 2.8 m/s, bordure carpti
        self.declare_parameter('wp_fren_ivme', 1.0)
        self.declare_parameter('wp_min_hiz', 1.5)
        self.declare_parameter('wp_bitis_m', 0.0)  # durma karari agacta (hiz 0); plan sonu kesin hedef
        self.declare_parameter('kontrol_hz', 20.0)
        self.declare_parameter('odom_zaman_asimi_s', 1.0)
        self.declare_parameter('karar_zaman_asimi_s', 2.0)
        self.declare_parameter('surus_kaynagi', 'rota')
        self.declare_parameter('serit_agirlik', 0.6)
        self.declare_parameter('serit_guven_esik', 0.4)
        self.declare_parameter('serit_zaman_asimi_s', 0.5)
        self.declare_parameter('hibrit_max_fark_deg', 12.0)

        p = lambda ad: self.get_parameter(ad).value
        self.konum_topic = str(p('konum_topic'))
        self.plan_topic = str(p('plan_topic')).strip() or '/plan_yerel'
        self.yedek_plan_topic = str(p('yedek_plan_topic')).strip()
        self.yerel_plan_timeout = max(0.1, float(p('yerel_plan_zaman_asimi_s')))
        self.kontrol_hz = max(1.0, float(p('kontrol_hz')))
        self.odom_timeout = float(p('odom_zaman_asimi_s'))
        self.karar_timeout = float(p('karar_zaman_asimi_s'))

        ilk_kaynak = kaynak_coz(p('surus_kaynagi'))
        if ilk_kaynak is None:
            raise RuntimeError("Gecersiz surus_kaynagi: %r (beklenen: rota | serit | hibrit)" % p('surus_kaynagi'))
        self.surus_kaynagi = ilk_kaynak
        self.serit_agirlik = max(0.0, min(1.0, float(p('serit_agirlik'))))
        self.serit_guven_esik = max(0.0, min(1.0, float(p('serit_guven_esik'))))
        self.serit_timeout = max(0.05, float(p('serit_zaman_asimi_s')))
        self.hibrit_max_fark_deg = max(1.0, float(p('hibrit_max_fark_deg')))

        dingil_ham = p('dingil_m')
        self.dingil_oto = isinstance(dingil_ham, str) and dingil_ham.strip().lower() in ('', 'auto')
        dingil_val = 1.50 if self.dingil_oto else float(dingil_ham)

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
        self._yerel_plan_msg = None
        self._yerel_plan_t = -1.0
        self._yedek_plan_msg = None
        self._yedek_plan_t = -1.0
        self._aktif_yedek = False
        self.odom_msg = None
        self.odom_t = -1.0
        self.child_frame_uyari = False

        self.karar_alindi = False
        self.karar_mod = ''
        self.karar_neden = ''
        self.karar_hiz = 0.0
        self.karar_t = -1.0

        self.serit_alindi = False
        self.serit_aci_rad = 0.0
        self.serit_guven = 0.0
        self.serit_kaynak = ''
        self.serit_t = -1.0

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.komut_pub = self.create_publisher(AckermannDriveStamped, '/arac/komut', 10)
        self.durum_pub = self.create_publisher(String, '/kontrol/durum', 10)

        self.create_subscription(Path, self.plan_topic, self.on_yerel_plan, LATCHED)
        if self.yedek_plan_topic and self.yedek_plan_topic != self.plan_topic:
            self.create_subscription(Path, self.yedek_plan_topic, self.on_yedek_plan, LATCHED)
        self.create_subscription(Odometry, self.konum_topic, self.on_odom, 20)
        self.create_subscription(String, '/karar/komut', self.on_karar, 10)
        self.create_subscription(String, '/serit/durum', self.on_serit_durum, 10)
        self.create_subscription(String, '/kontrol/kaynak', self.on_kaynak, 10)
        self.create_subscription(String, '/kontrol/ayar', self.on_ayar, 10)
        if self.dingil_oto:
            self.create_subscription(String, '/demetal/arac_olculeri', self.on_olculer, LATCHED)

        self.add_on_set_parameters_callback(self.on_params)
        self.create_timer(1.0 / self.kontrol_hz, self.tick)
        self.get_logger().info(
            'yol_takip hazir: plan=%s (yedek=%s), kaynak=%s, konum=%s, dingil=%s (%.2f m), varsayilan_hiz=%.2f m/s, %.1f Hz'
            % (self.plan_topic, self.yedek_plan_topic or '-', self.surus_kaynagi, self.konum_topic,
               'auto' if self.dingil_oto else 'sabit', self.pp.L, self.pp.varsayilan_hiz, self.kontrol_hz)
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

    def on_yerel_plan(self, msg: Path):
        self._yerel_plan_msg = msg
        now_s = self._sim_now_s()
        if now_s > 0.0:
            self._yerel_plan_t = now_s
        if self._aktif_yedek:
            self._aktif_yedek = False
            self.get_logger().info('%s geri geldi — yerel plana geciliyor' % self.plan_topic)
        self.on_plan(msg)

    def on_yedek_plan(self, msg: Path):
        self._yedek_plan_msg = msg
        now_s = self._sim_now_s()
        if now_s > 0.0 and self._yedek_plan_t < 0.0:
            self._yedek_plan_t = now_s
        if self._aktif_yedek:
            self.on_plan(msg)

    def _mevcut_poz_frame(self, hedef_frame: str):
        if self.odom_msg is None:
            return None, None, None
        odom = self.odom_msg
        odom_frame = odom.header.frame_id or hedef_frame
        p = odom.pose.pose.position
        q = odom.pose.pose.orientation
        if odom_frame == hedef_frame:
            return float(p.x), float(p.y), quat_to_yaw(float(q.x), float(q.y), float(q.z), float(q.w))
        try:
            tf = self.tf_buffer.lookup_transform(hedef_frame, odom_frame, rclpy.time.Time())
        except TransformException:
            return None, None, None
        tr = tf.transform.translation
        rot = tf.transform.rotation
        return pose_donustur(
            float(p.x), float(p.y), float(p.z),
            float(q.x), float(q.y), float(q.z), float(q.w),
            float(tr.x), float(tr.y), float(tr.z),
            float(rot.x), float(rot.y), float(rot.z), float(rot.w),
        )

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
        ax, ay, ayaw = self._mevcut_poz_frame(self.plan_frame)
        self.pp.rota_guncelle(xy, yaw=None if hepsi_birim else yaws, x=ax, y=ay, yaw_rad=ayaw)
        self.get_logger().info(
            'Plan guncellendi: %d nokta, uzunluk %.1f m, cerceve=%s (i=%d)'
            % (n, self.pp.uzunluk, self.plan_frame, self.pp.i)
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
        self.karar_hiz = float(d.get('hedef_hiz', 0.0))
        self.karar_alindi = True
        now_s = self._sim_now_s()
        if now_s > 0.0:
            self.karar_t = now_s

    def on_serit_durum(self, msg: String):
        try:
            d = json.loads(msg.data)
        except ValueError:
            return
        if not isinstance(d, dict):
            return
        try:
            self.serit_aci_rad = float(d.get('aci_rad', 0.0))
            self.serit_guven = max(0.0, min(1.0, float(d.get('guven', 0.0))))
        except (TypeError, ValueError):
            return
        self.serit_kaynak = str(d.get('kaynak', '')).strip()
        self.serit_alindi = True
        now_s = self._sim_now_s()
        if now_s > 0.0:
            self.serit_t = now_s

    def on_kaynak(self, msg: String):
        yeni = kaynak_coz(msg.data)
        if yeni is None:
            self.get_logger().warn('Gecersiz /kontrol/kaynak istegi: %r' % msg.data)
            return
        if yeni != self.surus_kaynagi:
            self.surus_kaynagi = yeni
            self.get_logger().info('SURUS KAYNAGI: %s' % self.surus_kaynagi)

    def on_ayar(self, msg: String):
        try:
            d = json.loads(msg.data)
        except ValueError:
            return
        if not isinstance(d, dict):
            return
        if 'hedef_hiz' in d:
            v = max(0.0, float(d['hedef_hiz']))
            self.pp.varsayilan_hiz = v
            self.get_logger().info('AYAR: hedef_hiz = %.2f m/s' % v)
        if 'serit_agirlik' in d:
            w = max(0.0, min(1.0, float(d['serit_agirlik'])))
            self.serit_agirlik = w
            self.get_logger().info('AYAR: serit_agirlik = %.2f' % w)

    def on_params(self, params):
        for param in params:
            if param.name == 'surus_kaynagi':
                yeni = kaynak_coz(param.value)
                if yeni is None:
                    return SetParametersResult(successful=False, reason='Gecersiz surus_kaynagi: %r' % param.value)
                self.surus_kaynagi = yeni
            elif param.name == 'varsayilan_hiz':
                self.pp.varsayilan_hiz = max(0.0, float(param.value))
            elif param.name == 'serit_agirlik':
                self.serit_agirlik = max(0.0, min(1.0, float(param.value)))
            elif param.name == 'serit_guven_esik':
                self.serit_guven_esik = max(0.0, min(1.0, float(param.value)))
            elif param.name == 'serit_zaman_asimi_s':
                self.serit_timeout = max(0.05, float(param.value))
            elif param.name == 'hibrit_max_fark_deg':
                self.hibrit_max_fark_deg = max(1.0, float(param.value))
        return SetParametersResult(successful=True)

    def _serit_yas(self, now_s: float):
        if not self.serit_alindi or self.serit_t < 0.0 or now_s < self.serit_t:
            return False, float('inf')
        return True, now_s - self.serit_t

    def _karar_degerlendir(self, now_s: float):
        """-> (dur: bool, hedef_hiz_ust: float | None)"""
        if not self.karar_alindi:
            return False, None
        if self.karar_t > 0.0 and (now_s - self.karar_t) > self.karar_timeout:
            self.get_logger().warn(
                '/karar/komut zaman asimi (%.2f s) — arac durduruluyor' % (now_s - self.karar_t),
                throttle_duration_sec=2.0,
            )
            return True, 0.0
        if self.karar_mod == 'dur':
            return True, 0.0
        if self.karar_mod == 'geri' or self.karar_hiz < 0.0:
            return False, self.karar_hiz if self.karar_hiz < 0.0 else -0.8
        return False, self.karar_hiz

    def _durum_olustur(self, now_s: float, kaynak: str, aci_rad: float, v_hedef: float, temel=None, w=None):
        serit_gecerli, serit_yas = self._serit_yas(now_s)
        serit_taze = serit_gecerli and serit_yas <= self.serit_timeout
        t = temel or {}
        durum = {
            'surus_kaynagi': self.surus_kaynagi,
            'kaynak': kaynak,
            'aci_rad': round(float(aci_rad), 4),
            'aci_deg': round(math.degrees(float(aci_rad)), 2),
            'kalan_m': round(float(t.get('kalan_m', self.pp.kalan)), 2),
            'yanal_hata_m': round(float(self.pp.yanal_hata), 2),
            'bakma_noktasi': t.get('bakma_noktasi'),
            'egrilik': t.get('egrilik', 0.0),
            'hedef_hiz': round(float(v_hedef), 2),
            'bitti': bool(t.get('bitti', self.pp.bitti)),
            'serit_guven': round(float(self.serit_guven), 3) if serit_taze else None,
            'serit_agirlik': None if w is None else round(float(w), 3),
            'serit_kaynak': self.serit_kaynak if serit_taze else '',
        }
        if 'durum' in t:
            durum['durum'] = t['durum']
        return durum

    def _komut_yayinla(self, stamp_msg, aci_rad: float, hiz: float, durum: dict):
        cmd = AckermannDriveStamped()
        cmd.header.stamp = stamp_msg
        cmd.header.frame_id = 'base_link'
        cmd.drive.steering_angle = float(aci_rad)
        cmd.drive.speed = float(hiz)
        cmd.drive.acceleration = 0.0
        self.komut_pub.publish(cmd)
        self.durum_pub.publish(String(data=json.dumps(durum, ensure_ascii=False)))

    def tick(self):
        now_ros = self.get_clock().now()
        now_s = now_ros.nanoseconds * 1e-9
        if now_s <= 0.0:
            return
        stamp_msg = now_ros.to_msg()

        dur_karar, hedef_hiz_ust = self._karar_degerlendir(now_s)

        if not dur_karar and (self.karar_mod == 'geri' or (hedef_hiz_ust is not None and hedef_hiz_ust < 0.0)):
            v_geri = hedef_hiz_ust if (hedef_hiz_ust is not None and hedef_hiz_ust < 0.0) else -0.8
            aci_geri = 0.0
            etiket_geri = 'geri (takilma kurtarma)'
            if self.karar_neden == 'park_duzeltme_geri' and self.plan_frame and len(self.pp.yaw) > 0:
                _gx, _gy, gyaw = self._mevcut_poz_frame(self.plan_frame)
                if gyaw is not None:
                    aci_geri = geri_hizalama_acisi(gyaw, float(self.pp.yaw[-1]))
                    etiket_geri = 'geri (park duzeltme)'
            durum = self._durum_olustur(now_s, etiket_geri, aci_geri, v_geri,
                                        temel={'durum': 'geri'})
            self._komut_yayinla(stamp_msg, aci_geri, v_geri, durum)
            return

        if (
            self.yedek_plan_topic
            and self.yedek_plan_topic != self.plan_topic
            and self._yedek_plan_msg is not None
        ):
            yerel_bayat = (
                (self._yerel_plan_t >= 0.0 and (now_s - self._yerel_plan_t) > self.yerel_plan_timeout)
                or (self._yerel_plan_t < 0.0 and self._yedek_plan_t >= 0.0
                    and (now_s - self._yedek_plan_t) > self.yerel_plan_timeout)
            )
            if yerel_bayat and not self._aktif_yedek:
                self._aktif_yedek = True
                self.get_logger().warn(
                    '%s %.2f s gelmedi -> yedek %s planina dusuldu'
                    % (self.plan_topic, self.yerel_plan_timeout, self.yedek_plan_topic)
                )
                self.on_plan(self._yedek_plan_msg)

        if self.surus_kaynagi == 'serit':
            serit_gecerli, serit_yas = self._serit_yas(now_s)
            aci_rad, v_hedef, etiket = serit_modu_komutu(
                serit_gecerli=serit_gecerli,
                serit_yas_s=serit_yas,
                serit_aci_rad=self.serit_aci_rad,
                serit_guven=self.serit_guven,
                hedef_hiz_karar=hedef_hiz_ust,
                varsayilan_hiz=self.pp.varsayilan_hiz,
                karar_dur=dur_karar,
                zaman_asimi_s=self.serit_timeout,
                guven_esik=self.serit_guven_esik,
            )
            durum = self._durum_olustur(now_s, etiket, aci_rad, v_hedef, w=1.0 if etiket == 'serit' else 0.0)
            self._komut_yayinla(stamp_msg, aci_rad, v_hedef, durum)
            return

        if self.odom_msg is not None and self.odom_t > 0.0 and (now_s - self.odom_t) > self.odom_timeout:
            self.get_logger().warn(
                'Konum verisi bayat (%.2f s) — arac durduruluyor' % (now_s - self.odom_t),
                throttle_duration_sec=2.0,
            )
            self._komut_yayinla(stamp_msg, 0.0, 0.0, self._durum_olustur(now_s, 'dur (konum bayat)', 0.0, 0.0))
            return

        if self.plan_frame is None or len(self.pp.xy) == 0:
            # Plansiz duz ilerleme YALNIZ yon aramada (GPS yonu icin 15 m duz surus; datum yokken plan da yok).
            if self.karar_neden != 'yon_arama':
                self.get_logger().warn('/plan yok ve yon aramasi degil — arac durduruluyor', throttle_duration_sec=5.0)
                self._komut_yayinla(stamp_msg, 0.0, 0.0, self._durum_olustur(now_s, 'dur (plan yok)', 0.0, 0.0))
                return
            karar_bayat = self.karar_t > 0.0 and (now_s - self.karar_t) > self.karar_timeout
            aci_duz, v_duz, durum_etiket = plan_yok_komutu(
                self.karar_alindi, karar_bayat, self.karar_mod, self.karar_hiz, max_hiz=2.0
            )
            if durum_etiket is not None:
                temel = {'durum': durum_etiket}
                self._komut_yayinla(
                    stamp_msg, aci_duz, v_duz,
                    self._durum_olustur(now_s, durum_etiket, aci_duz, v_duz, temel=temel),
                )
            else:
                self._komut_yayinla(stamp_msg, 0.0, 0.0, self._durum_olustur(now_s, 'dur (karar)', 0.0, 0.0))
            return

        if self.odom_msg is None:
            self._komut_yayinla(stamp_msg, 0.0, 0.0, self._durum_olustur(now_s, 'dur (konum yok)', 0.0, 0.0))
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
                self._komut_yayinla(stamp_msg, 0.0, 0.0, self._durum_olustur(now_s, 'dur (TF yok)', 0.0, 0.0))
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

        park_manevra_mi = self.karar_neden.startswith('park_')
        lookahead_ust = 1.8 if park_manevra_mi else None
        delta_rad, v_hedef, pp_durum = self.pp.adim(
            x, y, yaw_rad, hiz, hedef_hiz_ust=hedef_hiz_ust, lookahead_ust=lookahead_ust
        )

        if dur_karar:
            v_hedef = 0.0
            kaynak = 'dur (karar)'
            w = None
        elif pp_durum.get('bitti'):
            kaynak = 'rota bitti'
            w = None
        elif park_manevra_mi:
            kaynak = 'rota (park)'
            w = None
        elif self.surus_kaynagi == 'hibrit':
            serit_gecerli, serit_yas = self._serit_yas(now_s)
            delta_rad, v_hedef, w, kaynak = hibrit_karistir(
                aci_rota_rad=delta_rad,
                v_rota=v_hedef,
                serit_gecerli=serit_gecerli,
                serit_yas_s=serit_yas,
                serit_aci_rad=self.serit_aci_rad,
                serit_guven=self.serit_guven,
                serit_agirlik=self.serit_agirlik,
                zaman_asimi_s=self.serit_timeout,
                guven_esik=self.serit_guven_esik,
                max_fark_deg=self.hibrit_max_fark_deg,
            )
        else:
            kaynak = 'rota'
            w = None

        durum = self._durum_olustur(now_s, kaynak, delta_rad, v_hedef, temel=pp_durum, w=w)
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
