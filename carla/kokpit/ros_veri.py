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
from nav_msgs.msg import Odometry
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage, Image
from std_msgs.msg import Empty, Float32, Float32MultiArray, String
from visualization_msgs.msg import Marker, MarkerArray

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


class Veri:
    def __init__(self):
        self.lock = threading.Lock()
        self.son = {}                       # anahtar -> son gelis (duvar saati)
        self.hiz = 0.0
        self.mod = None                     # kopruden gelen gercek surus modu
        self.wp = {}
        self.surus = {}                     # kopru /demetal/surus_durum (kaynak, aci, serit agirligi...)
        self.kumanda_mesaj = ''
        self.serit_jpg = None
        self.sol = deque(maxlen=12)         # (damga, gri goruntu)
        self.odom_info = None               # dict
        self.vo_hz = 0.0
        self.son_eslesme = None             # duvar saati: son dongu kapatma / haritada eslesme
        self.eslesme_sayisi = 0
        self.gt = deque(maxlen=30000)       # (t, x, y, th) gercek konum (kopru /demetal/odom)
        self.vslam = Iz()
        self.ekf = Iz()
        self.ekf_kaynak = ''
        self.rota = None                    # Nx2
        self.hizalama_dosyasi = None        # VSLAM: harita ile birlikte saklanan hizalama
        self.hizalama_yukle = False

    def taze(self, anahtar, sn=2.0):
        t = self.son.get(anahtar)
        return t is not None and time.time() - t < sn

    def gt_an(self, t):
        """t sim zamanina en yakin gercek konum (yoksa None)."""
        if not self.gt:
            return None
        # gt zaman sirali; ikili arama
        lo, hi = 0, len(self.gt) - 1
        if t <= self.gt[0][0]:
            g = self.gt[0]
        elif t >= self.gt[-1][0]:
            g = self.gt[-1]
        else:
            while hi - lo > 1:
                m = (lo + hi) // 2
                if self.gt[m][0] < t:
                    lo = m
                else:
                    hi = m
            g = self.gt[lo] if t - self.gt[lo][0] < self.gt[hi][0] - t else self.gt[hi]
        if abs(g[0] - t) > 0.5:
            return None
        return g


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
        S(String, '/demetal/waypoint_durum', self.on_wp, 10)
        S(String, '/demetal/surus_durum', self.on_surus, 10)
        S(String, '/demetal/kumanda_durum', self.on_kumanda, 10)
        S(Odometry, '/demetal/odom', self.on_gt, 50)
        S(MarkerArray, '/demetal/rota', self.on_rota, kalici)
        S(CompressedImage, '/demetal/serit/goruntu', self.on_serit, hizli)
        S(Float32, '/line', lambda m: self._isaret('serit_komut'), 10)
        S(Image, '/zed2/zed_node/left/image_rect_gray', self.on_sol, hizli)
        S(Odometry, '/vo', self.on_vo, 20)
        S(Odometry, '/odometry/global', lambda m: self.on_ekf(m, 'global'), 20)
        S(Odometry, '/odometry/local', lambda m: self.on_ekf(m, 'yerel'), 20)
        if OdomInfo is not None:
            S(OdomInfo, '/rtabmap/odom_info', self.on_odom_info, 10)
            S(Info, '/rtabmap/info', self.on_info, 10)
        self.mod_pub = self.create_publisher(String, '/demetal/surus_modu_istek', 10)
        self.klavye_pub = self.create_publisher(Float32MultiArray, '/demetal/klavye', 10)
        self.sifirla_pub = self.create_publisher(Empty, '/demetal/arac_sifirla', 10)
        self.ayar_pub = self.create_publisher(String, '/demetal/surus_ayar', 10)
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

    # ------------------------------------------------------------ geri cagirimlar
    def _isaret(self, k):
        self.v.son[k] = time.time()

    def on_hiz(self, m):
        with self.v.lock:
            self.v.hiz = m.data
            self._isaret('kopru')

    def on_mod(self, m):
        with self.v.lock:
            self.v.mod = m.data

    def on_wp(self, m):
        try:
            d = json.loads(m.data)
        except ValueError:
            return
        with self.v.lock:
            self.v.wp = d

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

    def on_rota(self, ma):
        for mk in ma.markers:
            if mk.type == Marker.LINE_STRIP and len(mk.points) > 1:
                with self.v.lock:
                    self.v.rota = np.array([(q.x, q.y) for q in mk.points])
                return

    def on_serit(self, m):
        with self.v.lock:
            self.v.serit_jpg = bytes(m.data)
            self._isaret('serit')

    def on_sol(self, m):
        if m.encoding not in ('mono8', '8UC1'):
            return
        g = np.frombuffer(m.data, np.uint8).reshape(m.height, m.step)[:, :m.width]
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

    def _iz_ekle(self, iz: Iz, t, P, hizalama_dosyasi=None, yukle=False):
        """Veri kilidi tutulurken cagrilir."""
        if iz.A is None:
            if yukle and hizalama_dosyasi and os.path.isfile(hizalama_dosyasi):
                with open(hizalama_dosyasi) as f:
                    iz.A = se2(*json.load(f)['A'])
            else:
                g = self.v.gt_an(t)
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
        g = self.v.gt_an(t)
        iz.hata = None if g is None else math.hypot(q[0] - g[1], q[1] - g[2])

    def on_vo(self, m):
        p = m.pose.pose
        if p.orientation.w == 0 and p.orientation.x == 0 and p.orientation.z == 0:
            return                                              # kayip -> bos poz
        P = bilesim(self._harita_odom(), se2(p.position.x, p.position.y, yaw_q(p.orientation)))
        with self.v.lock:
            self._iz_ekle(self.v.vslam, damga(m.header), P, self.v.hizalama_dosyasi, self.v.hizalama_yukle)

    def on_ekf(self, m, kaynak):
        if kaynak == 'yerel' and self.v.taze('ekf_global'):
            return                                              # global varken yereli cizme
        p = m.pose.pose
        P = se2(p.position.x, p.position.y, yaw_q(p.orientation))
        with self.v.lock:
            if self.v.ekf_kaynak != kaynak:
                self.v.ekf.sifirla()
                self.v.ekf_kaynak = kaynak
            self._iz_ekle(self.v.ekf, damga(m.header), P)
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
