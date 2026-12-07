#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Simülatör ve CARLA API'sinden bağımsız küresel yol planlayıcı düğümü.

Girdiler:
  <konum_topic>    (nav_msgs/Odometry, varsayılan /odometry/global, map çerçevesi)
  /odometry/gps    (nav_msgs/Odometry; navsat_transform datum hazır sinyali)
  /gps/fix         (sensor_msgs/NavSatFix; [boylam, enlem] sıra denetimi için)
  /karar/durum     (std_msgs/String JSON; gorev_indeksi yalnızca servis yeniden planında okunur)
  /planlama/yasak  (std_msgs/String JSON: {tur, x, y}; dönüş yasağı / girilmez ekler ve yeniden planlar)
  /fromLL          (robot_localization/srv/FromLL; ENU <-> map tabanı kalibrasyonu, tek seferde 3 çağrı)

Çıktılar:
  /plan            (nav_msgs/Path, map çerçevesi, transient_local, yeniden planlanınca)
  /planlama/durum  (std_msgs/String JSON, transient_local: kaynak, uzunluk, hedef_sayisi, uyarilar)

Servis:
  /planlama/yeniden_planla  (std_srvs/Trigger)
"""
import json
import math
import os

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
from rcl_interfaces.msg import SetParametersResult
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from robot_localization.srv import FromLL
from sensor_msgs.msg import NavSatFix
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener
from vision_msgs.msg import Detection3DArray

from mergen_planlama.duz_planlayici import (
    duz_planla,
    geojson_oku,
    kalan_hedefleri_sec,
    toplam_uzunluk,
)
from mergen_planlama.geo_donusum import (
    MapDonusumu,
    enu_to_ll,
    ll_to_enu,
    ll_to_xy,
    xy_to_ll,
)
from mergen_planlama.graf_planlayici import GrafPlanlayici
from mergen_planlama.park_planlayici import (
    park_alani_map_donustur,
    park_alani_yukle,
    park_yol_olustur,
)
from mergen_planlama.yerel_kaydirma import engel_hiz_coz, statik_engel_mi


LATCHED = QoSProfile(
    depth=1,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
    reliability=ReliabilityPolicy.RELIABLE,
)


def _quat_to_yaw(qx: float, qy: float, qz: float, qw: float) -> float:
    return math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))


def _pose_2d_donustur(px, py, qx, qy, qz, qw, tx, ty, tqx, tqy, tqz, tqw):
    t_yaw = _quat_to_yaw(tqx, tqy, tqz, tqw)
    p_yaw = _quat_to_yaw(qx, qy, qz, qw)
    c, s = math.cos(t_yaw), math.sin(t_yaw)
    nx = tx + c * px - s * py
    ny = ty + s * px + c * py
    return nx, ny, math.atan2(math.sin(t_yaw + p_yaw), math.cos(t_yaw + p_yaw))


class PlanlayiciDugumu(Node):
    """EKF 'map' cercevesinde graf veya duz kuresel rota yayinlayan ROS 2 dugumu."""

    def __init__(self):
        super().__init__('planlayici')
        self.declare_parameter('geojson', '')
        self.declare_parameter('harita_grafi', '')
        self.declare_parameter('park_alani', '')
        self.declare_parameter('uzatma_m', 3.0)
        self.declare_parameter('aralik_m', 0.5)
        self.declare_parameter('konum_topic', '/odometry/global')
        self.declare_parameter('gps_odom_topic', '/odometry/gps')
        self.declare_parameter('gps_fix_topic', '/gps/fix')
        self.declare_parameter('karar_durum_topic', '/karar/durum')
        self.declare_parameter('engel_topic', '/algi/engeller')
        self.declare_parameter('fromll_service', '/fromLL')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('plan_topic', '/plan')
        self.declare_parameter('durum_topic', '/planlama/durum')
        self.declare_parameter('yasak_topic', '/planlama/yasak')
        self.declare_parameter('park_alani_topic', '/planlama/park_alani')
        self.declare_parameter('park_plani_topic', '/planlama/park_plani')
        self.declare_parameter('park_plani_service', '/planlama/park_plani')
        self.declare_parameter('yeniden_planla_service', '/planlama/yeniden_planla')
        self.declare_parameter('max_hedef_uzaklik_m', 20000.0)

        p = lambda ad: self.get_parameter(ad).value
        self.geojson_yolu = str(p('geojson')).strip()
        self.harita_grafi_yolu = str(p('harita_grafi')).strip()
        self.park_alani_yolu = str(p('park_alani')).strip()
        self.uzatma_m = max(0.0, float(p('uzatma_m')))
        self.aralik_m = max(0.05, float(p('aralik_m')))
        self.map_frame = str(p('map_frame')).strip() or 'map'
        self.max_hedef_uzaklik_m = float(p('max_hedef_uzaklik_m'))

        self.graf = None
        if self.harita_grafi_yolu:
            if not os.path.isfile(self.harita_grafi_yolu):
                raise RuntimeError('harita_grafi bulunamadi: %r' % self.harita_grafi_yolu)
            self.graf = GrafPlanlayici.dosyadan(self.harita_grafi_yolu)
            self.kaynak = 'graf'
        else:
            self.kaynak = 'duz'

        self.park_alani_enu = None
        self.park_alani_map = None
        if self.park_alani_yolu and os.path.isfile(self.park_alani_yolu):
            self.park_alani_enu = park_alani_yukle(self.park_alani_yolu)

        self.datum_geojson = None
        self.hedefler = []
        if self.geojson_yolu:
            self._geojson_yukle(self.geojson_yolu)

        self.datum_hazir = False
        self.son_odom = None          # (x_map, y_map, yaw_map_rad)
        self.gorev_indeksi = 0
        self.karar_park_yeri = None
        self.sira_kontrol_edildi = False

        self.arac_on_uc_m = 1.80
        self.arac_uzunluk_m = 2.08
        self.arac_genislik_m = 1.22
        self.arac_dingil_m = 1.50
        self.arac_max_steer_deg = 25.0
        self.son_engeller_map = []    # [{'x', 'y', 'yaw', 'sx', 'sy'}]

        self._map_donusum = None
        self._kalibrasyon_bekleniyor = False
        self._kalibrasyon_noktalari = {}
        self._ilk_plan_yayinlandi = False
        self._park_modu = False
        self._son_durum_etiketi = ''

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.plan_pub = self.create_publisher(Path, str(p('plan_topic')), LATCHED)
        self.durum_pub = self.create_publisher(String, str(p('durum_topic')), LATCHED)
        self.park_alani_pub = self.create_publisher(String, str(p('park_alani_topic')), LATCHED)
        self.fromll_cli = self.create_client(FromLL, str(p('fromll_service')))

        self.create_subscription(
            Odometry, str(p('gps_odom_topic')), self.on_gps_odom, 10
        )
        self.create_subscription(
            Odometry, str(p('konum_topic')), self.on_odom, 20
        )
        self.create_subscription(
            NavSatFix, str(p('gps_fix_topic')), self.on_gps_fix, 10
        )
        self.create_subscription(
            String, str(p('karar_durum_topic')), self.on_karar_durum, 10
        )
        self.create_subscription(
            String, str(p('yasak_topic')), self.on_yasak, 10
        )
        self.create_subscription(
            String, str(p('park_plani_topic')), self.on_park_plani_msg, 10
        )
        self.create_subscription(
            Detection3DArray, str(p('engel_topic')), self.on_engeller, 10
        )
        self.create_subscription(
            String, '/demetal/arac_olculeri', self.on_arac_olculeri, LATCHED
        )

        self.create_service(
            Trigger, str(p('yeniden_planla_service')), self.on_yeniden_planla
        )
        self.create_service(
            Trigger, str(p('park_plani_service')), self.on_park_plani_srv
        )
        self.add_on_set_parameters_callback(self.on_params)
        self.create_timer(0.5, self.tick)

        self.get_logger().info(
            'planlayici hazir: kaynak=%s, hedefler=%d, uzatma=%.1f m, konum=%s'
            % (self.kaynak, len(self.hedefler), self.uzatma_m, p('konum_topic'))
        )

    def _geojson_yukle(self, yol: str):
        if not yol or not os.path.isfile(yol):
            raise FileNotFoundError('geojson bulunamadi: %r' % yol)
        self.datum_geojson, self.hedefler = geojson_oku(yol)
        self.sira_kontrol_edildi = False
        self.get_logger().info(
            'GEOJSON yuklendi: %s (%d hedef, datum=%s)'
            % (os.path.basename(yol), len(self.hedefler), 'var' if self.datum_geojson else 'yok')
        )

    def _referans_ll(self):
        if self.graf is not None:
            return self.graf.proj_params['lat0'], self.graf.proj_params['lon0']
        if self.datum_geojson is not None:
            return self.datum_geojson
        if self.hedefler:
            return self.hedefler[0]['lat'], self.hedefler[0]['lon']
        return None

    def _durum_yayinla(self, durum: str, uzunluk: float = 0.0, hedef_sayisi: int = 0, uyarilar=None, ek=None):
        veri = {
            'durum': durum,
            'kaynak': self.kaynak,
            'uzunluk': round(float(uzunluk), 2),
            'hedef_sayisi': int(hedef_sayisi),
            'uyarilar': list(uyarilar or []),
        }
        if ek:
            veri.update(ek)
        self.durum_pub.publish(String(data=json.dumps(veri, ensure_ascii=False)))

    def on_gps_odom(self, _msg: Odometry):
        if not self.datum_hazir:
            self.datum_hazir = True
            self.get_logger().info('/odometry/gps alindi: navsat datum hazir')

    def on_gps_fix(self, msg: NavSatFix):
        if self.sira_kontrol_edildi or not self.hedefler or msg.status.status < 0:
            return
        self.sira_kontrol_edildi = True
        lat0, lon0 = float(msg.latitude), float(msg.longitude)
        for h in self.hedefler:
            d = math.hypot(*ll_to_enu(h['lat'], h['lon'], lat0, lon0))
            if d > self.max_hedef_uzaklik_m:
                d_ters = (
                    math.hypot(*ll_to_enu(h['lon'], h['lat'], lat0, lon0))
                    if abs(h['lon']) <= 90.0 else float('inf')
                )
                ipucu = (
                    ' -> SIRA TERS olabilir ([enlem, boylam] yazilmis gibi, tersi %.0f m)' % d_ters
                    if d_ters < self.max_hedef_uzaklik_m else ''
                )
                self.get_logger().error(
                    '%s: GPS konumuna %.1f km uzak%s' % (h['ad'], d / 1000.0, ipucu)
                )

    def on_odom(self, msg: Odometry):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        odom_frame = msg.header.frame_id or self.map_frame
        if odom_frame == self.map_frame:
            x, y = float(p.x), float(p.y)
            yaw = _quat_to_yaw(float(q.x), float(q.y), float(q.z), float(q.w))
        else:
            try:
                tf = self.tf_buffer.lookup_transform(
                    self.map_frame, odom_frame, rclpy.time.Time()
                )
            except TransformException:
                return
            tr = tf.transform.translation
            rot = tf.transform.rotation
            x, y, yaw = _pose_2d_donustur(
                float(p.x), float(p.y), float(q.x), float(q.y), float(q.z), float(q.w),
                float(tr.x), float(tr.y), float(rot.x), float(rot.y), float(rot.z), float(rot.w),
            )
        self.son_odom = (x, y, yaw)

    def on_karar_durum(self, msg: String):
        """gorev_indeksi ve secili park_yeri bilgisini izler; ilerleyince yeniden planlama YAPMAZ."""
        try:
            d = json.loads(msg.data)
        except ValueError:
            return
        kt = d.get('kara_tahta') if isinstance(d.get('kara_tahta'), dict) else d
        if 'gorev_indeksi' in kt:
            try:
                self.gorev_indeksi = max(0, int(kt['gorev_indeksi']))
            except (TypeError, ValueError):
                pass
        py = d.get('park_yeri', kt.get('park_yeri'))
        if py is not None:
            try:
                self.karar_park_yeri = int(py)
            except (TypeError, ValueError):
                pass

    def on_arac_olculeri(self, msg: String):
        try:
            d = json.loads(msg.data)
        except ValueError:
            return
        if not isinstance(d, dict):
            return
        for alan, attr, alt in (
            ('on_uc_m', 'arac_on_uc_m', 0.2),
            ('uzunluk_m', 'arac_uzunluk_m', 0.5),
            ('genislik_m', 'arac_genislik_m', 0.3),
            ('dingil_m', 'arac_dingil_m', 0.3),
            ('max_steer_deg', 'arac_max_steer_deg', 5.0),
        ):
            if alan in d:
                try:
                    val = float(d[alan])
                    if math.isfinite(val) and val >= alt:
                        setattr(self, attr, val)
                except (TypeError, ValueError):
                    pass

    def on_engeller(self, msg: Detection3DArray):
        frm = (msg.header.frame_id or 'base_link').strip()
        if frm == self.map_frame:
            tx, ty, tyaw = 0.0, 0.0, 0.0
        else:
            try:
                tf = self.tf_buffer.lookup_transform(self.map_frame, frm, rclpy.time.Time())
                tr = tf.transform.translation
                rot = tf.transform.rotation
                tx = float(tr.x)
                ty = float(tr.y)
                tyaw = _quat_to_yaw(float(rot.x), float(rot.y), float(rot.z), float(rot.w))
            except TransformException:
                if frm == 'base_link' and self.son_odom is not None:
                    tx, ty, tyaw = self.son_odom
                else:
                    return
        c, s = math.cos(tyaw), math.sin(tyaw)
        yeni = []
        for det in msg.detections:
            en_iyi_cid = None
            en_iyi_sc = -1.0
            en_iyi_poz = None
            for res in det.results:
                sc = float(res.hypothesis.score)
                if not math.isfinite(sc) or sc < 0.5:
                    continue
                cid = str(res.hypothesis.class_id or '').strip().lower()
                if cid and sc > en_iyi_sc:
                    en_iyi_sc = sc
                    en_iyi_cid = cid
                    en_iyi_poz = res.pose.pose
            if en_iyi_cid is None:
                continue
            if not statik_engel_mi(en_iyi_cid, engel_hiz_coz(det.id)):
                continue
            p = en_iyi_poz.position
            q = en_iyi_poz.orientation
            if abs(p.x) < 1e-6 and abs(p.y) < 1e-6 and abs(p.z) < 1e-6:
                p = det.bbox.center.position
                q = det.bbox.center.orientation
            if not (math.isfinite(p.x) and math.isfinite(p.y)):
                continue
            pyaw = _quat_to_yaw(float(q.x), float(q.y), float(q.z), float(q.w))
            mx = tx + c * float(p.x) - s * float(p.y)
            my = ty + s * float(p.x) + c * float(p.y)
            myaw = math.atan2(math.sin(tyaw + pyaw), math.cos(tyaw + pyaw))
            yeni.append({
                'x': mx,
                'y': my,
                'yaw': myaw,
                'sx': max(0.2, float(det.bbox.size.x) if det.bbox.size.x > 0.0 else 0.8),
                'sy': max(0.2, float(det.bbox.size.y) if det.bbox.size.y > 0.0 else 0.8),
            })
        self.son_engeller_map = yeni

    def on_params(self, params):
        yeni_geojson = None
        for param in params:
            if param.name == 'geojson':
                yol = str(param.value).strip()
                if not yol or not os.path.isfile(yol):
                    return SetParametersResult(
                        successful=False,
                        reason='geojson bulunamadi: %r' % yol,
                    )
                yeni_geojson = yol
            elif param.name == 'uzatma_m':
                self.uzatma_m = max(0.0, float(param.value))
            elif param.name == 'aralik_m':
                self.aralik_m = max(0.05, float(param.value))

        if yeni_geojson is not None and yeni_geojson != self.geojson_yolu:
            try:
                self._geojson_yukle(yeni_geojson)
                self.geojson_yolu = yeni_geojson
                self._ilk_plan_yayinlandi = False
                if self._map_donusum is not None and self.son_odom is not None:
                    self._planla(tetik='geojson_param')
            except Exception as exc:  # noqa: BLE001
                return SetParametersResult(successful=False, reason=str(exc))

        return SetParametersResult(successful=True)

    def _kalibrasyon_baslat(self):
        ref = self._referans_ll()
        if ref is None:
            return
        if not self.fromll_cli.service_is_ready():
            self.get_logger().warn('/fromLL servisi bekleniyor...', throttle_duration_sec=5.0)
            return

        lat0, lon0 = ref
        baz_m = 100.0
        lat_e, lon_e = enu_to_ll(baz_m, 0.0, lat0, lon0)
        lat_n, lon_n = enu_to_ll(0.0, baz_m, lat0, lon0)
        noktalar = {
            'p0': (lat0, lon0),
            'pE': (lat_e, lon_e),
            'pN': (lat_n, lon_n),
        }
        self._kalibrasyon_bekleniyor = True
        self._kalibrasyon_noktalari = {}
        self._kalibrasyon_ref = (lat0, lon0, baz_m)
        for etiket, (lat, lon) in noktalar.items():
            req = FromLL.Request()
            req.ll_point.latitude = float(lat)
            req.ll_point.longitude = float(lon)
            req.ll_point.altitude = 0.0
            fut = self.fromll_cli.call_async(req)
            fut.add_done_callback(lambda f, k=etiket: self._on_fromll_resp(k, f))

    def _on_fromll_resp(self, etiket: str, fut):
        try:
            mp = fut.result().map_point
            self._kalibrasyon_noktalari[etiket] = (float(mp.x), float(mp.y))
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warn('/fromLL (%s) basarisiz: %s' % (etiket, exc))
            self._kalibrasyon_noktalari[etiket] = None

        if len(self._kalibrasyon_noktalari) < 3:
            return

        self._kalibrasyon_bekleniyor = False
        p0 = self._kalibrasyon_noktalari.get('p0')
        pE = self._kalibrasyon_noktalari.get('pE')
        pN = self._kalibrasyon_noktalari.get('pN')
        if not (p0 and pE and pN):
            return

        lat0, lon0, baz_m = self._kalibrasyon_ref
        self._map_donusum = MapDonusumu(lat0, lon0, p0, pE, pN, baz_m=baz_m)
        self.get_logger().info(
            'navsat map tabani kalibre edildi (3 /fromLL cagrisi): p0=(%.2f, %.2f)'
            % (p0[0], p0[1])
        )
        if self.park_alani_enu is not None:
            self.park_alani_map = park_alani_map_donustur(self.park_alani_enu, self._map_donusum)
            self.park_alani_pub.publish(
                String(data=json.dumps(self.park_alani_map, ensure_ascii=False))
            )
            self.get_logger().info(
                '/planlama/park_alani yayinlandi (%d yer, map cercevesi)'
                % len(self.park_alani_map['yerler'])
            )
        if not self._ilk_plan_yayinlandi and self.son_odom is not None:
            self._planla(tetik='ilk_plan')

    def tick(self):
        if not self.hedefler:
            if self._son_durum_etiketi != 'hedef_yok':
                self._son_durum_etiketi = 'hedef_yok'
                self._durum_yayinla('hedef_yok')
            self.get_logger().warn('Planlanacak GEOJSON hedefi yok (geojson=%r)' % self.geojson_yolu,
                                   throttle_duration_sec=10.0)
            return

        if not self.datum_hazir:
            if self._son_durum_etiketi != 'datum_bekleniyor':
                self._son_durum_etiketi = 'datum_bekleniyor'
                self._durum_yayinla('datum_bekleniyor', hedef_sayisi=len(self.hedefler))
            self.get_logger().info(
                'Datum bekleniyor (/odometry/gps henuz gelmedi; baslangic/yon_arama asamasi)...',
                throttle_duration_sec=5.0,
            )
            return

        if self.son_odom is None:
            if self._son_durum_etiketi != 'konum_bekleniyor':
                self._son_durum_etiketi = 'konum_bekleniyor'
                self._durum_yayinla('konum_bekleniyor', hedef_sayisi=len(self.hedefler))
            self.get_logger().info('Arac konumu bekleniyor...', throttle_duration_sec=5.0)
            return

        if self._map_donusum is None:
            if not self._kalibrasyon_bekleniyor:
                self._kalibrasyon_baslat()
            return

        if not self._ilk_plan_yayinlandi:
            self._planla(tetik='ilk_plan')

    def on_yeniden_planla(self, _req, resp):
        if not self.datum_hazir or self._map_donusum is None or self.son_odom is None:
            resp.success = False
            resp.message = 'Datum (/odometry/gps) veya konum henuz hazir degil'
            return resp
        if self._park_modu:
            resp.success = False
            resp.message = 'Park modu aktifken kuresel yeniden planlama atlandi'
            return resp
        ok, mesaj = self._planla(tetik='servis')
        resp.success = ok
        resp.message = mesaj
        return resp

    def _park_yeri_bul(self, yer_id=None, yer_obj=None):
        if isinstance(yer_obj, dict) and 'merkez' in yer_obj:
            return yer_obj
        havuz = (self.park_alani_map or {}).get('yerler') or []
        if not havuz:
            return None
        if yer_id is not None:
            for y in havuz:
                if int(y['id']) == int(yer_id):
                    return y
        for y in havuz:
            if y.get('levha') == 'park':
                return y
        return havuz[0]

    def _park_planla(self, yer_id=None, yer_obj=None, tetik: str = 'park'):
        if self.son_odom is None:
            return False, 'Arac konumu henuz yok'
        yer = self._park_yeri_bul(yer_id=yer_id, yer_obj=yer_obj)
        if yer is None:
            return False, 'Park alani tanimli degil'

        sonuc = park_yol_olustur(
            baslangic_xy_yaw=self.son_odom,
            yer=yer,
            on_uc_m=self.arac_on_uc_m,
            uzunluk_m=self.arac_uzunluk_m,
            genislik_m=self.arac_genislik_m,
            dingil_m=self.arac_dingil_m,
            max_steer_deg=self.arac_max_steer_deg,
            engeller=self.son_engeller_map,
            aralik_m=0.4,
            uzatma_m=1.0,
            graf=self.graf,
            map_donusum=self._map_donusum,
        )
        xy = sonuc['xy']
        yaws = sonuc['yaw']
        yol_map = [(float(xy[i, 0]), float(xy[i, 1]), float(yaws[i])) for i in range(len(xy))]
        uzunluk = toplam_uzunluk(yol_map)

        now_msg = self.get_clock().now().to_msg()
        path = Path()
        path.header.frame_id = self.map_frame
        path.header.stamp = now_msg
        for mx, my, myaw in yol_map:
            ps = PoseStamped()
            ps.header.frame_id = self.map_frame
            ps.header.stamp = now_msg
            ps.pose.position.x = float(mx)
            ps.pose.position.y = float(my)
            ps.pose.position.z = 0.0
            ps.pose.orientation.z = math.sin(myaw * 0.5)
            ps.pose.orientation.w = math.cos(myaw * 0.5)
            path.poses.append(ps)

        self._park_modu = True
        uyarilar = ['park_carpisma_var'] if sonuc['carpisma'] else []
        self._durum_yayinla(
            'hazir' if sonuc['basarili'] else 'uyari',
            uzunluk=uzunluk,
            hedef_sayisi=1,
            uyarilar=uyarilar,
            ek={
                'nokta_sayisi': len(path.poses),
                'park_modu': True,
                'park_yer_id': int(yer['id']),
                'park_hedef_indeks': int(sonuc['hedef_indeks']),
                'max_egrilik': sonuc['max_egrilik'],
                'carpisma': sonuc['carpisma'],
                'tetik': tetik,
            },
        )
        self.plan_pub.publish(path)
        bilgi = (
            'Park yolu yayinlandi (%s): yer=#%d, %d nokta, %.1f m, max_k=%.3f (1/Rmin=%.3f), carpisma=%s'
            % (
                tetik,
                int(yer['id']),
                len(path.poses),
                uzunluk,
                sonuc['max_egrilik'],
                1.0 / max(0.1, sonuc['r_min']),
                sonuc['carpisma'],
            )
        )
        self.get_logger().info(bilgi)
        return bool(sonuc['basarili']), bilgi

    def on_park_plani_msg(self, msg: String):
        yer_id = self.karar_park_yeri
        yer_obj = None
        try:
            d = json.loads(msg.data)
            if isinstance(d, dict):
                if 'yer_id' in d and d['yer_id'] is not None:
                    yer_id = int(d['yer_id'])
                elif 'park_yeri' in d and d['park_yeri'] is not None:
                    yer_id = int(d['park_yeri'])
                if isinstance(d.get('yer'), dict):
                    yer_obj = d['yer']
        except (ValueError, TypeError):
            pass
        self._park_planla(yer_id=yer_id, yer_obj=yer_obj, tetik='topic')

    def on_park_plani_srv(self, _req, resp):
        ok, mesaj = self._park_planla(yer_id=self.karar_park_yeri, tetik='servis')
        resp.success = ok
        resp.message = mesaj
        return resp

    def on_yasak(self, msg: String):
        """/planlama/yasak (JSON: {tur, x, y}) ile graf kenar yasagi ekler ve yeniden planlar."""
        try:
            d = json.loads(msg.data)
        except ValueError:
            self.get_logger().warn('Gecersiz /planlama/yasak JSON: %r' % msg.data)
            return
        if not isinstance(d, dict):
            return

        tur = str(d.get('tur', '')).strip().lower()
        if tur not in ('sola_donulmez', 'saga_donulmez', 'girilmez'):
            self.get_logger().warn('Bilinmeyen yasak turu: %r' % tur)
            return

        if self.graf is None:
            self.get_logger().info(
                'Duz planlayici (graf yok): yasak yalniz loglandi (tur=%s, veri=%s)'
                % (tur, msg.data)
            )
            return

        if not self.datum_hazir or self._map_donusum is None or self.son_odom is None:
            self.get_logger().warn(
                'Yasak (%s) islendi ama datum/konum henuz hazir degil' % tur
            )
            return

        vx_map, vy_map, vyaw_map = self.son_odom
        if d.get('x') is not None and d.get('y') is not None:
            try:
                sx_map = float(d['x'])
                sy_map = float(d['y'])
            except (TypeError, ValueError):
                sx_map, sy_map = vx_map, vy_map
        else:
            sx_map, sy_map = vx_map, vy_map

        if d.get('yaw') is not None:
            try:
                syaw_map = float(d['yaw'])
            except (TypeError, ValueError):
                syaw_map = vyaw_map
        else:
            syaw_map = vyaw_map

        proj = self.graf.proj_params
        s_lat, s_lon = self._map_donusum.map_to_ll(sx_map, sy_map)
        sx_graf, sy_graf = ll_to_xy(s_lat, s_lon, proj)
        v_lat, v_lon = self._map_donusum.map_to_ll(vx_map, vy_map)
        vx_graf, vy_graf = ll_to_xy(v_lat, v_lon, proj)
        vyaw_graf_deg = math.degrees(self._map_donusum.yaw_map_to_enu(syaw_map))

        uyarilar = []
        yeni_kenarlar = self.graf.yasak_ekle(
            tur,
            sx_graf,
            sy_graf,
            arac_yaw_deg=vyaw_graf_deg,
            arac_xy=(vx_graf, vy_graf),
            uyari=uyarilar.append,
        )
        for u in uyarilar:
            self.get_logger().warn('yasak uyari: ' + u)
        self.get_logger().info(
            'Yasak eklendi: tur=%s, map=(%.1f, %.1f), yeni_kenar=%d, toplam_yasak_kenar=%d'
            % (tur, sx_map, sy_map, len(yeni_kenarlar), len(self.graf.yasak_kenarlar))
        )
        self._planla(tetik='yasak:' + tur)

    def _planla(self, tetik: str):
        kalan = kalan_hedefleri_sec(self.hedefler, self.gorev_indeksi)
        if not kalan:
            msg = 'Kalan hedef yok (gorev_indeksi=%d)' % self.gorev_indeksi
            self.get_logger().warn(msg)
            self._durum_yayinla('hedef_kalmadi', uyarilar=[msg])
            return False, msg

        vx_map, vy_map, vyaw_map = self.son_odom
        uyarilar = []

        if self.graf is not None:
            proj = self.graf.proj_params
            v_lat, v_lon = self._map_donusum.map_to_ll(vx_map, vy_map)
            vx_graf, vy_graf = ll_to_xy(v_lat, v_lon, proj)
            vyaw_enu = self._map_donusum.yaw_map_to_enu(vyaw_map)
            vyaw_graf_deg = math.degrees(vyaw_enu)

            noktalar = [('arac', vx_graf, vy_graf, vyaw_graf_deg)]
            for h in kalan:
                gx, gy = ll_to_xy(h['lat'], h['lon'], proj)
                noktalar.append((h['ad'], gx, gy, h['yaw_enu_deg']))

            try:
                xy_graf, yaw_enu_rad, _hedef_idx = self.graf.rota(
                    noktalar,
                    uyari=uyarilar.append,
                    uzatma_m=self.uzatma_m,
                    aralik_m=self.aralik_m,
                )
            except Exception as exc:  # noqa: BLE001
                hata = 'Graf planlama hatasi: %s' % exc
                self.get_logger().error(hata)
                self._durum_yayinla('hata', hedef_sayisi=len(kalan), uyarilar=[hata])
                return False, hata

            yol_map = []
            for (xg, yg), yw_enu in zip(xy_graf, yaw_enu_rad):
                lat, lon = xy_to_ll(xg, yg, proj)
                mx, my = self._map_donusum.ll_to_map(lat, lon)
                myaw = self._map_donusum.yaw_enu_to_map(float(yw_enu))
                yol_map.append((mx, my, myaw))
        else:
            noktalar_map = [(vx_map, vy_map)]
            for h in kalan:
                mx, my = self._map_donusum.ll_to_map(h['lat'], h['lon'])
                noktalar_map.append((mx, my))
            yol_map = duz_planla(noktalar_map, aralik_m=self.aralik_m, uzatma_m=self.uzatma_m)

        uzunluk = toplam_uzunluk(yol_map)
        now_msg = self.get_clock().now().to_msg()
        path = Path()
        path.header.frame_id = self.map_frame
        path.header.stamp = now_msg
        for mx, my, myaw in yol_map:
            ps = PoseStamped()
            ps.header.frame_id = self.map_frame
            ps.header.stamp = now_msg
            ps.pose.position.x = float(mx)
            ps.pose.position.y = float(my)
            ps.pose.position.z = 0.0
            ps.pose.orientation.z = math.sin(myaw * 0.5)
            ps.pose.orientation.w = math.cos(myaw * 0.5)
            path.poses.append(ps)

        self._park_modu = False
        self.plan_pub.publish(path)
        self._ilk_plan_yayinlandi = True
        self._son_durum_etiketi = 'hazir'
        self._durum_yayinla(
            'hazir',
            uzunluk=uzunluk,
            hedef_sayisi=len(kalan),
            uyarilar=uyarilar,
            ek={
                'nokta_sayisi': len(path.poses),
                'gorev_indeksi': self.gorev_indeksi,
                'kalan_hedefler': [h['ad'] for h in kalan],
                'tetik': tetik,
                'yasak_sayisi': len(self.graf.yasak_kenarlar) if self.graf is not None else 0,
                'park_modu': False,
            },
        )
        for u in uyarilar:
            self.get_logger().warn('planlayici uyari: ' + u)
        bilgi = (
            '/plan yayinlandi (%s, tetik=%s): %d hedef (%s), %d nokta, %.1f m'
            % (
                self.kaynak,
                tetik,
                len(kalan),
                ', '.join(h['ad'] for h in kalan),
                len(path.poses),
                uzunluk,
            )
        )
        self.get_logger().info(bilgi)
        return True, bilgi


def main(args=None):
    rclpy.init(args=args)
    node = PlanlayiciDugumu()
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
