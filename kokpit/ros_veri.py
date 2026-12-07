"""Kokpitin ROS tarafi: konulari dinler, son verileri tek bir yerde (Veri) tutar.

ROS ayri bir is parcaciginda doner; arayuz (Qt) Veri'yi zamanlayiciyla okur. Kilit (lock) ikisinin
ayni anda ayni veriye dokunmasini onler.

Yollarin hizalanmasi (06.12.2026 dersi, tools/vslam/vo_karsilastir.py):
  Her kaynak kendi cercevesinde baslar (VO: "basladigim yer = 0", EKF: GPS datumu). Kusbakisinda
  karsilastirmak icin her kaynagi ILK mesajinin ANINDAKI gercek konuma (ayni sim zamani!) oturturuz:
      A = GT(t0) o P(t0)^-1      ->   ekranda gosterilen = A o P(t)
"""
import json
import math
import os
import threading
import time
from collections import deque

import numpy as np
import rclpy
from nav_msgs.msg import Odometry, Path
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CompressedImage, Image
from std_msgs.msg import Empty, Float32, Float32MultiArray, String
from visualization_msgs.msg import Marker, MarkerArray

try:
    from vision_msgs.msg import Detection3D, Detection3DArray, ObjectHypothesisWithPose
except ImportError:
    Detection3D = Detection3DArray = ObjectHypothesisWithPose = None

try:
    from cart_sim_msgs.msg import CartControl
except ImportError:          # mergen_ws derlenmemisse kokpit yine acilir, Gazebo surusu devre disi kalir
    CartControl = None
try:
    from rtabmap_msgs.msg import Info, OdomInfo
except ImportError:          # rtabmap kurulu degilse kokpit yine calisir, VSLAM ekrani bos kalir
    Info = OdomInfo = None
try:
    import tf2_ros
except ImportError:
    tf2_ros = None


# ---------------------------------------------------------------- 2B donusum yardimcilari (SE2)
def yaw_q(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def se2(x, y, th):
    return np.array([x, y, th], dtype=float)


def bilesim(a, b):
    """a o b"""
    c, s = math.cos(a[2]), math.sin(a[2])
    return se2(a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], a[2] + b[2])


def ters(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return se2(-c * a[0] - s * a[1], s * a[0] - c * a[1], -a[2])


def damga(h):
    return h.stamp.sec + h.stamp.nanosec * 1e-9


def kabsch_2d(P, Q):
    """2D rijit hizalama (traj_align.py/Kabsch): P noktalarini Q'ya oturtan SE2 donusumu."""
    mp, mq = P.mean(0), Q.mean(0)
    U, _, Vt = np.linalg.svd((P - mp).T @ (Q - mq))
    det = 1.0 if np.linalg.det(Vt.T @ U.T) >= 0.0 else -1.0
    D = np.diag([1.0, det])
    R = Vt.T @ D @ U.T
    t = mq - R @ mp
    return se2(t[0], t[1], math.atan2(R[1, 0], R[0, 0]))


class Iz:
    """Hizalanmis bir yol: ilk mesajda A hesaplanir, sonra her poz A ile gercek cerceveye tasinir."""

    def __init__(self, uzunluk=30000):
        self.noktalar = deque(maxlen=uzunluk)
        self.A = None
        self.son = None             # (t, x, y, th) hizalanmis
        self.hata = None            # son ornekte gercek konuma uzaklik (m)

    def sifirla(self):
        self.noktalar.clear()
        self.A = None
        self.son = None
        self.hata = None


def _park_alani_varsayilan_yukle():
    yol = os.path.join(
        os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
        'mergen_ws', 'src', 'mergen_planlama', 'haritalar', 'gebze_park_alani.json',
    )
    try:
        with open(yol, encoding='utf-8') as f:
            d = json.load(f)
        return list(d.get('yerler') or [])
    except (OSError, ValueError):
        return []


class Veri:
    def __init__(self):
        self.lock = threading.Lock()
        self.sim_turu = 'carla'             # 'carla' | 'gazebo'
        self.son = {}                       # anahtar -> son gelis (duvar saati)
        self.hiz = 0.0
        self.gz_hiz = 0.0
        self.mod = None                     # kopruden gelen gercek surus modu
        self.surus = {}                     # kopru /demetal/surus_durum
        self.kontrol = {}                   # yol_takip /kontrol/durum
        self.serit_durum = {}               # /serit/durum
        self.serit_ihlal = {}               # /degerlendirme/serit_ihlal (H1)
        self.kumanda_mesaj = ''
        self.serit_jpg = None
        self.sol = deque(maxlen=12)         # (damga, gri goruntu)
        self.odom_info = None               # dict
        self.vo_hz = 0.0
        self.son_eslesme = None             # duvar saati: son dongu kapatma / haritada eslesme
        self.eslesme_sayisi = 0
        self.gt = deque(maxlen=30000)       # (t, x, y, th) gercek konum (kopru /demetal/odom)
        self.gz_gt = deque(maxlen=30000)    # (t, x, y, th) Gazebo /base_pose_ground_truth (world cercevesi)
        self.vslam = Iz()
        self.ekf = Iz()
        self.ekf_kaynak = ''
        self.gz_ekf_yerel = Iz()
        self.gz_ekf_global = Iz()
        self.gz_ekf_global_ham_A = None
        self.gz_ekf_global_ham_hata = None
        self.gz_ekf_global_hizali = False
        self.gz_ekf_global_ham_pozlar = deque(maxlen=30000)
        self.gz_kabsch_ornekler = deque(maxlen=6000)
        self.gz_gps_goruldu = False
        self._gz_kabsch_son_n = 0
        self._gz_yerel_son_t = None
        self._gz_global_son_t = None
        self.rota = None                    # Nx2
        self.plan_map = None                # /plan (map cercevesi, Nx2)
        self.hizalama_dosyasi = None        # VSLAM: harita ile birlikte saklanan hizalama
        self.hizalama_yukle = False
        self.karar = {}                     # /karar/durum JSON ozeti
        self.park_yerleri = _park_alani_varsayilan_yukle()
        self.sahte_algi = {
            'isik': 'yok',
            'isik_mesafe': 12.0,
            'isik_y': 0.0,
            'levha': 'yok',
            'levha_mesafe': 5.0,
            'levha_y': 0.0,
            'engel_tur': 'statik',
            'engel_mesafe': math.inf,
            'engel_y': 0.0,
            'yaya': False,
            'yaya_mesafe': 4.0,
            'yaya_y': 0.0,
        }
        self.sahte_algi_etkin = False

    def gz_ekf_global_sifirla(self):
        self.gz_ekf_global.sifirla()
        self.gz_ekf_global_ham_A = None
        self.gz_ekf_global_ham_hata = None
        self.gz_ekf_global_hizali = False
        self.gz_ekf_global_ham_pozlar.clear()
        self.gz_kabsch_ornekler.clear()
        self.gz_gps_goruldu = False
        self._gz_kabsch_son_n = 0
        self._gz_global_son_t = None

    def gz_ekf_sifirla(self):
        self.gz_ekf_yerel.sifirla()
        self._gz_yerel_son_t = None
        self.gz_ekf_global_sifirla()

    def taze(self, anahtar, sn=2.0):
        t = self.son.get(anahtar)
        return t is not None and time.time() - t < sn

    @staticmethod
    def _poz_an(kuyruk, t):
        """t sim zamanina en yakin gercek konum (yoksa None)."""
        if not kuyruk:
            return None
        # zaman sirali; ikili arama
        lo, hi = 0, len(kuyruk) - 1
        if t <= kuyruk[0][0]:
            g = kuyruk[0]
        elif t >= kuyruk[-1][0]:
            g = kuyruk[-1]
        else:
            while hi - lo > 1:
                m = (lo + hi) // 2
                if kuyruk[m][0] < t:
                    lo = m
                else:
                    hi = m
            g = kuyruk[lo] if t - kuyruk[lo][0] < kuyruk[hi][0] - t else kuyruk[hi]
        if abs(g[0] - t) > 0.5:
            return None
        return g

    def gt_an(self, t):
        return self._poz_an(self.gt, t)

    def gz_gt_an(self, t):
        return self._poz_an(self.gz_gt, t)


class KokpitDugumu(Node):
    def __init__(self, veri: Veri):
        super().__init__('kokpit')
        self.v = veri
        kalici = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                            reliability=ReliabilityPolicy.RELIABLE)
        hizli = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST)
        S = self.create_subscription
        S(Float32, '/demetal/speed', self.on_hiz, 10)
        S(String, '/demetal/surus_modu', self.on_mod, kalici)
        S(String, '/demetal/surus_durum', self.on_surus, 10)
        S(String, '/demetal/kumanda_durum', self.on_kumanda, 10)
        S(Odometry, '/demetal/odom', self.on_gt, 50)
        S(Odometry, '/base_pose_ground_truth', self.on_gz_gt, 50)
        S(MarkerArray, '/demetal/rota', self.on_rota, kalici)
        S(Path, '/plan', self.on_plan, kalici)
        S(String, '/kontrol/durum', self.on_kontrol_durum, 10)
        S(String, '/serit/durum', self.on_serit_durum, 10)
        S(String, '/degerlendirme/serit_ihlal', self.on_serit_ihlal, kalici)
        S(CompressedImage, '/demetal/serit/goruntu', self.on_serit, hizli)
        S(Float32, '/line', lambda m: self._isaret('serit_komut'), 10)
        S(Image, '/zed2/zed_node/left/image_rect_gray', lambda m: self.on_sol(m, 'carla'), hizli)
        S(Image, '/zed2/fix/left/image_raw', lambda m: self.on_sol(m, 'gazebo'), hizli)
        S(Odometry, '/vo', self.on_vo, 20)
        S(Odometry, '/odometry/global', lambda m: self.on_ekf(m, 'global'), 20)
        S(Odometry, '/odometry/local', lambda m: self.on_ekf(m, 'yerel'), 20)
        S(Odometry, '/odometry/gps', self.on_gz_gps, 10)
        if OdomInfo is not None:
            S(OdomInfo, '/rtabmap/odom_info', self.on_odom_info, 10)
            S(Info, '/rtabmap/info', self.on_info, 10)
        S(String, '/karar/durum', self.on_karar, 10)
        S(String, '/demetal/arac_olculeri', self.on_arac_olculeri, kalici)
        S(Clock, '/clock', self.on_clock, hizli)
        self._on_uc_m = 2.10
        self._son_clock_msg = None
        self._son_clock_wall = 0.0
        self.mod_pub = self.create_publisher(String, '/demetal/surus_modu_istek', 10)
        self.klavye_pub = self.create_publisher(Float32MultiArray, '/demetal/klavye', 10)
        self.sifirla_pub = self.create_publisher(Empty, '/demetal/arac_sifirla', 10)
        self.ayar_pub = self.create_publisher(String, '/demetal/surus_ayar', 10)
        self.kontrol_kaynak_pub = self.create_publisher(String, '/kontrol/kaynak', 10)
        self.kontrol_ayar_pub = self.create_publisher(String, '/kontrol/ayar', 10)
        self.cart_pub = self.create_publisher(CartControl, '/cart', 10) if CartControl is not None else None
        if Detection3DArray is not None:
            self.algi_isiklar_pub = self.create_publisher(Detection3DArray, '/algi/isiklar', 10)
            self.algi_levhalar_pub = self.create_publisher(Detection3DArray, '/algi/levhalar', 10)
            self.algi_engeller_pub = self.create_publisher(Detection3DArray, '/algi/engeller', 10)
        else:
            self.algi_isiklar_pub = self.algi_levhalar_pub = self.algi_engeller_pub = None
        self._algi_timer = self.create_timer(0.2, self._algi_dongusu)
        self.tf = None
        if tf2_ros is not None:
            self.tf = tf2_ros.Buffer()
            self.tf_dinle = tf2_ros.TransformListener(self.tf, self)
        self._vo_t = deque(maxlen=30)

    # ------------------------------------------------------------ yayin (arayuzden cagrilir)
    def mod_iste(self, mod):
        self.mod_pub.publish(String(data=mod))

    def klavye_gonder(self, gaz, fren, yon, geri, el):
        self.klavye_pub.publish(Float32MultiArray(data=[gaz, fren, yon, geri, el]))

    def sifirla(self):
        self.sifirla_pub.publish(Empty())

    def ayar_gonder(self, **d):
        self.ayar_pub.publish(String(data=json.dumps(d)))

    def kaynak_iste(self, kaynak):
        self.kontrol_kaynak_pub.publish(String(data=str(kaynak)))

    def kontrol_ayar_gonder(self, **d):
        self.kontrol_ayar_pub.publish(String(data=json.dumps(d)))

    def cart_gonder(self, throttle, brake, steer, geri=False):
        """Gazebo /cart konusuna CartControl komutu yayinlar."""
        if self.cart_pub is None or CartControl is None:
            return
        m = CartControl()
        m.header.stamp = self.get_clock().now().to_msg()
        m.throttle = float(max(0.0, min(1.0, throttle)))
        m.brake = float(max(0.0, min(1.0, brake)))
        m.steer = float(max(-1.0, min(1.0, steer)))
        m.shift_gears = CartControl.REVERSE if geri else CartControl.FORWARD
        self.cart_pub.publish(m)

    def _algi_damga(self):
        if self._son_clock_msg is not None and (time.time() - self._son_clock_wall) < 2.0:
            return self._son_clock_msg
        return self.get_clock().now().to_msg()

    @staticmethod
    def _det3d(class_id, x, y, z, boyut, stamp, det_id):
        det = Detection3D()
        det.header.frame_id = 'base_link'
        det.header.stamp = stamp
        det.id = str(det_id)
        hyp = ObjectHypothesisWithPose()
        hyp.hypothesis.class_id = str(class_id)
        hyp.hypothesis.score = 1.0
        hyp.pose.pose.position.x = float(x)
        hyp.pose.pose.position.y = float(y)
        hyp.pose.pose.position.z = float(z)
        hyp.pose.pose.orientation.w = 1.0
        det.results.append(hyp)
        det.bbox.center.position.x = float(x)
        det.bbox.center.position.y = float(y)
        det.bbox.center.position.z = float(z)
        det.bbox.center.orientation.w = 1.0
        det.bbox.size.x = float(boyut[0])
        det.bbox.size.y = float(boyut[1])
        det.bbox.size.z = float(boyut[2])
        return det

    def _algi_gonder(self, d):
        if Detection3DArray is None or self.algi_isiklar_pub is None:
            return
        stamp = self._algi_damga()
        on_uc = self._on_uc_m

        isik_arr = Detection3DArray()
        isik_arr.header.frame_id = 'base_link'
        isik_arr.header.stamp = stamp
        if d['isik'] != 'yok' and math.isfinite(float(d.get('isik_mesafe', 12.0))):
            ix = on_uc + float(d.get('isik_mesafe', 12.0))
            iy = float(d.get('isik_y', 0.0))
            isik_arr.detections.append(self._det3d(d['isik'], ix, iy, 0.5, (0.4, 0.4, 0.8), stamp, 'kokpit_isik'))
        self.algi_isiklar_pub.publish(isik_arr)

        levha_arr = Detection3DArray()
        levha_arr.header.frame_id = 'base_link'
        levha_arr.header.stamp = stamp
        if d['levha'] != 'yok' and math.isfinite(float(d.get('levha_mesafe', math.inf))):
            lx = on_uc + float(d['levha_mesafe'])
            ly = float(d.get('levha_y', 0.0))
            levha_arr.detections.append(self._det3d(d['levha'], lx, ly, 1.2, (0.6, 0.1, 0.8), stamp, 'kokpit_levha'))
        self.algi_levhalar_pub.publish(levha_arr)

        engel_arr = Detection3DArray()
        engel_arr.header.frame_id = 'base_link'
        engel_arr.header.stamp = stamp
        boyut_map = {'statik': (0.8, 0.8, 1.0), 'arac': (4.0, 1.8, 1.5),
                     'yaya': (0.6, 0.6, 1.7), 'bilinmeyen': (1.0, 1.0, 1.0)}
        if math.isfinite(float(d.get('engel_mesafe', math.inf))):
            etur = str(d.get('engel_tur', 'statik'))
            eb = boyut_map.get(etur, (0.8, 0.8, 1.0))
            ex = on_uc + float(d['engel_mesafe']) + 0.5 * eb[0]
            ey = float(d.get('engel_y', 0.0))
            engel_arr.detections.append(self._det3d(etur, ex, ey, 0.5 * eb[2], eb, stamp, 'kokpit_engel'))
        if d.get('yaya'):
            yb = boyut_map['yaya']
            yx = on_uc + float(d.get('yaya_mesafe', 4.0)) + 0.5 * yb[0]
            yy = float(d.get('yaya_y', 0.0))
            engel_arr.detections.append(self._det3d('yaya', yx, yy, 0.5 * yb[2], yb, stamp, 'kokpit_yaya'))
        self.algi_engeller_pub.publish(engel_arr)

    def _algi_dongusu(self):
        with self.v.lock:
            if not self.v.sahte_algi_etkin:
                return
            d = dict(self.v.sahte_algi)
        self._algi_gonder(d)

    def sahte_algi_yayinla(self, **guncelle):
        with self.v.lock:
            self.v.sahte_algi.update(guncelle)
            self.v.sahte_algi_etkin = True
            d = dict(self.v.sahte_algi)
        self._algi_gonder(d)

    def sahte_algi_ayarla(self, etkin):
        with self.v.lock:
            self.v.sahte_algi_etkin = bool(etkin)
            d = dict(self.v.sahte_algi) if etkin else None
        if d is not None:
            self._algi_gonder(d)

    def sahte_algi_temizle(self):
        with self.v.lock:
            self.v.sahte_algi.update({
                'isik': 'yok',
                'isik_mesafe': 12.0,
                'isik_y': 0.0,
                'levha': 'yok',
                'levha_mesafe': 5.0,
                'levha_y': 0.0,
                'engel_tur': 'statik',
                'engel_mesafe': math.inf,
                'engel_y': 0.0,
                'yaya': False,
                'yaya_mesafe': 4.0,
                'yaya_y': 0.0,
            })
            self.v.sahte_algi_etkin = False
            d = dict(self.v.sahte_algi)
        self._algi_gonder(d)

    # ------------------------------------------------------------ geri cagirimlar
    def _isaret(self, k):
        self.v.son[k] = time.time()

    def on_clock(self, m):
        if m.clock.sec > 0 or m.clock.nanosec > 0:
            self._son_clock_msg = m.clock
            self._son_clock_wall = time.time()

    def on_arac_olculeri(self, m):
        try:
            d = json.loads(m.data)
            val = float(d.get('on_uc_m', 0.0))
            if val > 0.0:
                self._on_uc_m = val
        except (ValueError, TypeError):
            pass

    def on_karar(self, m):
        try:
            d = json.loads(m.data)
        except ValueError:
            return
        if not isinstance(d, dict):
            return
        with self.v.lock:
            self.v.karar = d
            self._isaret('karar')

    def on_hiz(self, m):
        with self.v.lock:
            self.v.hiz = m.data
            self._isaret('kopru')

    def on_mod(self, m):
        with self.v.lock:
            self.v.mod = m.data

    def on_surus(self, m):
        try:
            d = json.loads(m.data)
        except ValueError:
            return
        with self.v.lock:
            self.v.surus = d
            self._isaret('surus')

    def on_kumanda(self, m):
        with self.v.lock:
            self.v.kumanda_mesaj = m.data
            self._isaret('kumanda')

    def on_gt(self, m):
        p = m.pose.pose
        with self.v.lock:
            self.v.gt.append((damga(m.header), p.position.x, p.position.y, yaw_q(p.orientation)))
            self._isaret('gt')

    def on_gz_gt(self, m):
        p = m.pose.pose
        v = m.twist.twist.linear
        hiz = math.hypot(v.x, v.y)
        with self.v.lock:
            self.v.gz_hiz = hiz
            self.v.gz_gt.append((damga(m.header), p.position.x, p.position.y, yaw_q(p.orientation)))
            self._isaret('gz_gt')

    def on_rota(self, ma):
        for mk in ma.markers:
            if mk.type == Marker.LINE_STRIP and len(mk.points) > 1:
                with self.v.lock:
                    self.v.rota = np.array([(q.x, q.y) for q in mk.points])
                return

    def on_plan(self, msg):
        pts = [(float(ps.pose.position.x), float(ps.pose.position.y)) for ps in msg.poses]
        with self.v.lock:
            self.v.plan_map = np.array(pts) if len(pts) > 1 else None
            self._isaret('plan')

    def on_kontrol_durum(self, m):
        try:
            d = json.loads(m.data)
        except ValueError:
            return
        if not isinstance(d, dict):
            return
        with self.v.lock:
            self.v.kontrol = d
            self._isaret('kontrol')

    def on_serit_durum(self, m):
        try:
            d = json.loads(m.data)
        except ValueError:
            return
        if not isinstance(d, dict):
            return
        with self.v.lock:
            self.v.serit_durum = d
            self._isaret('serit_durum')

    def on_serit_ihlal(self, m):
        try:
            d = json.loads(m.data)
        except ValueError:
            return
        if not isinstance(d, dict):
            return
        with self.v.lock:
            self.v.serit_ihlal = d
            self._isaret('serit_ihlal')

    def on_serit(self, m):
        with self.v.lock:
            self.v.serit_jpg = bytes(m.data)
            self._isaret('serit')

    def on_sol(self, m, tur=None):
        if tur and self.v.sim_turu != tur:
            return
        if m.encoding in ('mono8', '8UC1'):
            g = np.frombuffer(m.data, np.uint8).reshape(m.height, m.step)[:, :m.width]
        elif m.encoding in ('rgb8', 'bgr8'):
            g = np.frombuffer(m.data, np.uint8).reshape(m.height, m.step)[:, :m.width * 3].reshape(
                m.height, m.width, 3)
            if m.encoding == 'rgb8':
                g = g[:, :, ::-1]
        else:
            return
        with self.v.lock:
            self.v.sol.append((damga(m.header), g.copy()))
            self._isaret('kamera')

    def on_odom_info(self, m):
        inl = set(m.word_inliers)
        nokta = [(kp.pt.x, kp.pt.y, k in inl) for k, kp in zip(m.words_keys, m.words_values)]
        if not nokta:     # optik akis tabanli stratejilerde kelime yerine koseler
            nokta = [(c.x, c.y, True) for c in m.new_corners]
        d = {'t': damga(m.header), 'kayip': m.lost, 'inlier': m.inliers, 'eslesme': m.matches,
             'ozellik': m.features, 'sure_ms': m.time_estimation * 1000.0, 'yerel_harita': m.local_map_size,
             'anahtar_kare': m.key_frame_added, 'noktalar': nokta}
        now = time.time()
        self._vo_t.append(now)
        with self.v.lock:
            self.v.odom_info = d
            if len(self._vo_t) > 2:
                self.v.vo_hz = (len(self._vo_t) - 1) / max(1e-3, self._vo_t[-1] - self._vo_t[0])
            self._isaret('vslam')

    def on_info(self, m):
        if m.loop_closure_id > 0 or m.proximity_detection_id > 0 or m.landmark_id > 0:
            with self.v.lock:
                self.v.son_eslesme = time.time()
                self.v.eslesme_sayisi += 1

    def _harita_odom(self):
        """VSLAM haritasi -> VO odometrisi duzeltmesi (RTAB-Map dongu kapatinca / haritada bulunca degisir)."""
        if self.tf is None:
            return se2(0, 0, 0)
        try:
            t = self.tf.lookup_transform('vslam_map', 'vo_odom', rclpy.time.Time())
        except Exception:
            return se2(0, 0, 0)
        tr = t.transform
        return se2(tr.translation.x, tr.translation.y, yaw_q(tr.rotation))

    def on_gz_gps(self, _m):
        with self.v.lock:
            self._isaret('gz_gps')
            self.v.gz_gps_goruldu = True

    def _iz_ekle(self, iz: Iz, t, P, hizalama_dosyasi=None, yukle=False, gt_fn=None):
        """Veri kilidi tutulurken cagrilir."""
        gt_al = gt_fn or self.v.gt_an
        if iz.A is None:
            if yukle and hizalama_dosyasi and os.path.isfile(hizalama_dosyasi):
                with open(hizalama_dosyasi) as f:
                    iz.A = se2(*json.load(f)['A'])
            else:
                g = gt_al(t)
                if g is None:
                    return
                iz.A = bilesim(se2(*g[1:]), ters(P))
                if hizalama_dosyasi:
                    try:
                        with open(hizalama_dosyasi, 'w') as f:
                            json.dump({'A': list(map(float, iz.A)),
                                       'aciklama': 'VSLAM haritasi (vslam_map) -> CARLA kopru map cercevesi'}, f)
                    except OSError:
                        pass
        q = bilesim(iz.A, P)
        iz.noktalar.append((q[0], q[1]))
        iz.son = (t, q[0], q[1], q[2])
        g = gt_al(t)
        iz.hata = None if g is None else math.hypot(q[0] - g[1], q[1] - g[2])

    def on_vo(self, m):
        p = m.pose.pose
        if p.orientation.w == 0 and p.orientation.x == 0 and p.orientation.z == 0:
            return                                              # kayip -> bos poz
        t = damga(m.header)
        P = bilesim(self._harita_odom(), se2(p.position.x, p.position.y, yaw_q(p.orientation)))
        with self.v.lock:
            if self.v.sim_turu == 'gazebo':
                if self.v.vslam.son is not None and t < self.v.vslam.son[0] - 0.5:
                    self.v.vslam.sifirla()
                gt_fn = self.v.gz_gt_an
            else:
                gt_fn = self.v.gt_an
            self._iz_ekle(self.v.vslam, t, P, self.v.hizalama_dosyasi, self.v.hizalama_yukle, gt_fn=gt_fn)

    def _on_gz_ekf(self, t, P, kaynak):
        """Gazebo /odometry/local ve /odometry/global izleri (Veri kilidi tutulurken)."""
        v = self.v
        if kaynak == 'yerel':
            if v._gz_yerel_son_t is not None and t < v._gz_yerel_son_t - 0.5:
                v.gz_ekf_yerel.sifirla()
            v._gz_yerel_son_t = t
            self._iz_ekle(v.gz_ekf_yerel, t, P, gt_fn=v.gz_gt_an)
            self._isaret('gz_ekf_yerel')
            self._isaret('ekf')
            return
        if v._gz_global_son_t is not None and t < v._gz_global_son_t - 0.5:
            v.gz_ekf_global_sifirla()
        v._gz_global_son_t = t
        g = v.gz_gt_an(t)
        if v.gz_ekf_global_ham_A is None:
            if g is None:
                return
            v.gz_ekf_global_ham_A = bilesim(se2(*g[1:]), ters(P))
        q_ham = bilesim(v.gz_ekf_global_ham_A, P)
        v.gz_ekf_global_ham_hata = None if g is None else math.hypot(q_ham[0] - g[1], q_ham[1] - g[2])
        v.gz_ekf_global_ham_pozlar.append((t, P[0], P[1], P[2]))
        if v.gz_gps_goruldu and g is not None:
            if not v.gz_kabsch_ornekler or math.hypot(
                    P[0] - v.gz_kabsch_ornekler[-1][0], P[1] - v.gz_kabsch_ornekler[-1][1]) >= 0.1:
                v.gz_kabsch_ornekler.append((P[0], P[1], g[1], g[2]))
            if len(v.gz_kabsch_ornekler) >= 10 and (
                    not v.gz_ekf_global_hizali or len(v.gz_kabsch_ornekler) - v._gz_kabsch_son_n >= 5):
                arr = np.asarray(v.gz_kabsch_ornekler)
                P_arr, Q_arr = arr[:, :2], arr[:, 2:]
                span = max(float(Q_arr[:, 0].max() - Q_arr[:, 0].min()),
                           float(Q_arr[:, 1].max() - Q_arr[:, 1].min()))
                if span >= 2.0:
                    A_k = kabsch_2d(P_arr, Q_arr)
                    v.gz_ekf_global.A = A_k
                    v.gz_ekf_global_hizali = True
                    v._gz_kabsch_son_n = len(v.gz_kabsch_ornekler)
                    ham_arr = np.asarray(v.gz_ekf_global_ham_pozlar)
                    c, s = math.cos(A_k[2]), math.sin(A_k[2])
                    xs = A_k[0] + c * ham_arr[:-1, 1] - s * ham_arr[:-1, 2]
                    ys = A_k[1] + s * ham_arr[:-1, 1] + c * ham_arr[:-1, 2]
                    v.gz_ekf_global.noktalar.clear()
                    v.gz_ekf_global.noktalar.extend(zip(xs.tolist(), ys.tolist()))
        if v.gz_ekf_global_hizali:
            q = bilesim(v.gz_ekf_global.A, P)
            v.gz_ekf_global.noktalar.append((q[0], q[1]))
            v.gz_ekf_global.son = (t, q[0], q[1], q[2])
            v.gz_ekf_global.hata = None if g is None else math.hypot(q[0] - g[1], q[1] - g[2])
        else:
            v.gz_ekf_global.noktalar.append((q_ham[0], q_ham[1]))
            v.gz_ekf_global.son = (t, q_ham[0], q_ham[1], q_ham[2])
            v.gz_ekf_global.hata = None
        self._isaret('gz_ekf_global')
        self._isaret('ekf')

    def on_ekf(self, m, kaynak):
        p = m.pose.pose
        t = damga(m.header)
        P = se2(p.position.x, p.position.y, yaw_q(p.orientation))
        with self.v.lock:
            if kaynak == 'global':
                self._isaret('odom_global')
            if self.v.sim_turu == 'gazebo':
                self._on_gz_ekf(t, P, kaynak)
                return
            if kaynak == 'yerel' and self.v.taze('ekf_global'):
                return                                          # global varken yereli cizme
            if self.v.ekf_kaynak != kaynak:
                self.v.ekf.sifirla()
                self.v.ekf_kaynak = kaynak
            self._iz_ekle(self.v.ekf, t, P)
            self._isaret('ekf_' + kaynak)
            self._isaret('ekf')


class RosIs:
    """rclpy'yi arka plan is parcaciginda dondurur."""

    def __init__(self, veri):
        rclpy.init()
        self.dugum = KokpitDugumu(veri)
        self.ex = SingleThreadedExecutor()
        self.ex.add_node(self.dugum)
        self.th = threading.Thread(target=self._don, daemon=True)
        self.th.start()

    def _don(self):
        try:
            self.ex.spin()
        except Exception:
            pass

    def kapat(self):
        try:
            self.ex.shutdown()
            self.dugum.destroy_node()
            rclpy.shutdown()
        except Exception:
            pass
