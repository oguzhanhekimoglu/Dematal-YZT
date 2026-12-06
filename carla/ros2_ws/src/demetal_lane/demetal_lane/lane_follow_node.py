#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Şerit takip düğümü (ROS2 Humble).

Talos `lane/lane_follow_node.py` (ROS1, YOLO) algoritmasının ROS2 portu:
  * YOLO kutularının alt-orta noktaları araç merkezine göre sol/sağ ayrılır
  * road_center = (sol + sağ) / 2, offset = road_center - vehicle_center
  * angle = offset * Kp, ±max_angle ile sınırlanır, /line'a yayınlanır

Talos'a göre eklenenler:
  * Yalnız tek şerit görülürse son bilinen şerit genişliği ile yol ortası tahmini
  * detector:=cv  -> modelsiz basit beyaz çizgi (eşik + histogram) yedek yöntemi
  * detector:=osm -> osm.py şerit modülü (osm_uyarlama.OsmSeritTakipci <- osm_serit.SeritTakipci3D): OpenCV beyaz şerit maskesi,
                     kamera kalibrasyonuyla 3B zemine taşıma, RANSAC şerit uydurma, Pure Pursuit.
                     Kalibrasyon köprünün /demetal/serit_kamera_kalib (JSON) topic'inden gelir.
"""
import json
import math
import os
from datetime import datetime

import cv2
import numpy as np
from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import Bool, Float32, String

LATCHED = QoSProfile(
    depth=1,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
    reliability=ReliabilityPolicy.RELIABLE,
)


def _oto_veya_float(deger, varsayilan: float):
    """'auto' ise `(True, varsayilan)`, sayi ise `(False, float(deger))` doner."""
    if isinstance(deger, str) and deger.strip().lower() in ('', 'auto'):
        return True, float(varsayilan)
    return False, float(deger)

try:
    from ament_index_python.packages import get_package_share_directory
    _VARSAYILAN_MODEL = os.path.join(get_package_share_directory('demetal_lane'), 'models', 'best.pt')
except Exception:  # paket kurulmadan doğrudan çalıştırma
    _VARSAYILAN_MODEL = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'models', 'best.pt')


def yolo_serit_noktalari(model, frame, conf, bakis=None, bant=6, bosluk=25):
    """bakis=None -> Talos yöntemi: her kutunun alt-orta noktası.
    bakis=0..1    -> segmentasyon maskesi, y = bakis*h satır bandında okunur; maske bu
                     satırda birden çok parçaya ayrılıyorsa her parça ayrı nokta olur.
                     Maske banda değmiyorsa o şerit atlanır."""
    results = model.predict(frame, conf=conf, verbose=False)
    if len(results) == 0 or len(results[0].boxes) == 0:
        return [], []
    r = results[0]
    h, w = frame.shape[:2]
    noktalar, kutular = [], []
    for i, box in enumerate(r.boxes):
        x1, y1, x2, y2 = box.xyxy[0].cpu().numpy().astype(int)
        kutular.append((x1, y1, x2, y2))
        if bakis is None or r.masks is None:
            noktalar.append(((x1 + x2) // 2, y2))
            continue
        y = int(bakis * h)
        maske = np.zeros((h, w), np.uint8)
        for poli in ([r.masks.xy[i]] if len(r.masks.xy[i]) else []):
            cv2.fillPoly(maske, [poli.astype(np.int32)], 1)
        xs = np.where(maske[max(0, y - bant):y + bant + 1].any(axis=0))[0]
        if xs.size == 0:
            continue
        for parca in np.split(xs, np.where(np.diff(xs) > bosluk)[0] + 1):
            noktalar.append((int(parca.mean()), y))
    return noktalar, kutular


def cv_serit_noktalari(frame, roi_oran=0.35, esik=180):
    """Modelsiz yedek: alt bölgede parlak (beyaz) pikseller, sütun histogramının
    merkezin solundaki ve sağındaki tepe noktaları."""
    h, w = frame.shape[:2]
    y0 = int(h * (1.0 - roi_oran))
    gri = cv2.cvtColor(frame[y0:], cv2.COLOR_BGR2GRAY)
    _, maske = cv2.threshold(gri, esik, 255, cv2.THRESH_BINARY)
    maske = cv2.morphologyEx(maske, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    hist = maske.sum(axis=0) / 255.0
    noktalar = []
    orta = w // 2
    min_piksel = 0.05 * maske.shape[0]  # sütunun en az %5'i dolu olmalı
    for bas, son in ((0, orta), (orta, w)):
        parca = hist[bas:son]
        if parca.size and parca.max() > min_piksel:
            noktalar.append((bas + int(np.argmax(parca)), h - 1))
    return noktalar, [(0, y0, w - 1, h - 1)]


def yol_merkezi(noktalar, vehicle_center, son_genislik):
    """Sol/sağ ayır (Talos), yol merkezini ve güncel şerit genişliğini döndür."""
    sol = [x for x, _ in noktalar if x < vehicle_center]
    sag = [x for x, _ in noktalar if x >= vehicle_center]
    left_x = int(np.mean(sol)) if sol else None
    right_x = int(np.mean(sag)) if sag else None
    if left_x is not None and right_x is not None:
        return (left_x + right_x) // 2, left_x, right_x, right_x - left_x
    if son_genislik is not None:
        if left_x is not None:
            return left_x + son_genislik // 2, left_x, None, son_genislik
        if right_x is not None:
            return right_x - son_genislik // 2, None, right_x, son_genislik
    return None, left_x, right_x, son_genislik


class SeritIzleyici:
    """Aracın bulunduğu şeridi takip eder.

    Pistte çoğu zaman 3 çizgi görünür (iki şerit + orta çizgi). Talos sol/sağdaki
    TÜM çizgilerin ortalamasını aldığı için iki çizginin arasındaki boş bir noktayı
    şerit sanabiliyordu. Burada:
      * sol = bölme noktasının solundaki EN YAKIN çizgi, sağ = sağındaki en yakın çizgi
      * bölme noktası = bir önceki karenin yol merkezi (ilk karede görüntü ortası);
        virajda iki çizgi görüntünün aynı yarısına geçse de sol/sağ karışmaz
      * tek çizgi görülürse öğrenilen şerit genişliğiyle merkez tahmini
      * yeni merkez öncekinden `kapi` pikselden fazla sıçrarsa reddedilir; `unut`
        kare üst üste reddedilir/görülmezse görüntü ortasına dönülür
    """

    def __init__(self, genislik, kapi=60, unut=10, tolerans=0.35):
        self.g0 = float(genislik)
        self.kapi, self.unut, self.tol = kapi, unut, tolerans
        self.genislik = self.g0
        self.merkez = None
        self.kayip = 0

    def guncelle(self, noktalar, orta):
        bolme = self.merkez if self.merkez is not None else orta
        xs = [x for x, _ in noktalar]
        soldakiler = [x for x in xs if x < bolme]
        sagdakiler = [x for x in xs if x >= bolme]
        l = float(max(soldakiler)) if soldakiler else None
        r = float(min(sagdakiler)) if sagdakiler else None
        if l is not None and r is not None:
            if abs((r - l) - self.genislik) > self.tol * self.genislik:
                # genişlik tutmuyor: bölme noktasına daha uzak olanı at
                if bolme - l > r - bolme:
                    l = None
                else:
                    r = None
        if l is not None and r is not None:
            merkez = (l + r) / 2.0
        elif l is not None:
            merkez = l + self.genislik / 2.0
        elif r is not None:
            merkez = r - self.genislik / 2.0
        else:
            merkez = None

        if merkez is not None and self.merkez is not None and abs(merkez - self.merkez) > self.kapi:
            merkez, l, r = None, None, None          # fiziksel olarak imkânsız sıçrama
        if merkez is None:
            self.kayip += 1
            if self.kayip > self.unut:
                self.merkez = None
            return None, None, None
        self.kayip = 0
        self.merkez = merkez
        if l is not None and r is not None:
            self.genislik = 0.9 * self.genislik + 0.1 * (r - l)
        ii = lambda v: None if v is None else int(round(v))
        return ii(merkez), ii(l), ii(r)


class LaneFollower(Node):
    def __init__(self):
        super().__init__('lane_follower_node')
        self.declare_parameter('image_topic', '/demetal/front_camera/image_raw/compressed')
        self.declare_parameter('detector', 'yolo')  # yolo | cv | osm
        self.declare_parameter('model_path', _VARSAYILAN_MODEL)
        self.declare_parameter('conf', 0.6)
        self.declare_parameter('point_mode', 'mask')   # mask | box (Talos)
        self.declare_parameter('lookahead', 0.75)      # mask modunda okuma satırı (h oranı)
        self.declare_parameter('lane_width_px', 205)   # bakış satırında şerit genişliği (ZED kaydı ~205 px)
        self.declare_parameter('kp', 0.12)           # Talos: derece / piksel
        self.declare_parameter('max_angle', 'auto', ParameterDescriptor(dynamic_typing=True))
        self.declare_parameter('dingil_m', 'auto', ParameterDescriptor(dynamic_typing=True))
        self.declare_parameter('kamera_arka_aks_m', 'auto', ParameterDescriptor(dynamic_typing=True))
        self.declare_parameter('aci_kazanc', 1.0)
        self.declare_parameter('show', True)
        # [Demetal-YZT kokpit] show: cizim yap; pencere: ayrica cv2 penceresi ac. Cizim her durumda
        # /demetal/serit/goruntu (jpeg) olarak yayinlanir (abone varsa) -> kokpit kendi ekraninda gosterir.
        self.declare_parameter('pencere', True)
        self.declare_parameter('log_file', 'lane_log.txt')

        g = lambda n: self.get_parameter(n).value
        self.detector = g('detector')
        self.conf = float(g('conf'))
        self.kp = float(g('kp'))
        self.max_angle_oto, self.max_angle = _oto_veya_float(g('max_angle'), 25.0)
        self.dingil_oto, self.dingil_m = _oto_veya_float(g('dingil_m'), 1.50)
        self.kamera_x_oto, self.kamera_arka_aks_m = _oto_veya_float(g('kamera_arka_aks_m'), 1.70)
        self.aci_kazanc = float(g('aci_kazanc'))
        self.show = bool(g('show'))
        self.pencere = bool(g('pencere'))
        self.goruntu_pub = self.create_publisher(CompressedImage, '/demetal/serit/goruntu', 1)
        # [kokpit] algilama guveni 0..1 (osm: kendi puani; yolo/cv: serit bulunduysa 1)
        self.guven_pub = self.create_publisher(Float32, '/demetal/serit/guven', 10)
        # Standart cikti: {aci_rad (REP-103, + sol), guven 0..1, kaynak 'yolo'|'cv'|'osm'}
        self.serit_durum_pub = self.create_publisher(String, '/serit/durum', 10)
        self.son_genislik = int(g('lane_width_px')) or None
        self.declare_parameter('tracking', True)       # False -> Talos'un orta-ayrımı
        self.izleyici = SeritIzleyici(self.son_genislik or 280) if g('tracking') else None
        self.done_pub = self.create_publisher(Bool, '/lane_frame_done', 10)
        self.bakis = float(g('lookahead')) if g('point_mode') == 'mask' else None

        self.model = None
        self.serit3d = None
        self.declare_parameter('osm_ayar', 'osm_ayarlar_sim.json')   # paket klasörüne göre; gerçek kamera: osm_ayarlar.json
        self.declare_parameter('osm_serit_genislik', 3.0)            # nominal şerit genişliği (m), ±%15 sınır
        self._olculer_alindi = False
        self._olculer_uyarildi = False
        self._olculer_timer = None
        if self.dingil_oto or self.kamera_x_oto or self.max_angle_oto:
            self.create_subscription(String, '/demetal/arac_olculeri', self.on_olculer, LATCHED)
            self._olculer_timer = self.create_timer(3.0, self._olculer_zaman_asimi)
        if self.detector == 'osm':
            self.create_subscription(String, '/demetal/serit_kamera_kalib', self.on_kalib, LATCHED)
        elif self.detector == 'yolo':
            from ultralytics import YOLO
            self.model = YOLO(g('model_path'))
            self.get_logger().info('YOLO model: %s' % g('model_path'))

        self.pub = self.create_publisher(Float32, '/line', 10)
        self.offset_pub = self.create_publisher(Float32, '/lane_offset', 10)
        self.vehicle_center_pub = self.create_publisher(Float32, '/vehicle_center', 10)
        self.road_center_pub = self.create_publisher(Float32, '/road_center', 10)

        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                         history=HistoryPolicy.KEEP_LAST)  # eski kareleri biriktirme
        self.create_subscription(CompressedImage, g('image_topic'), self.callback, qos)

        self.log = open(g('log_file'), 'w') if g('log_file') else None
        self.get_logger().info(
            'Lane follower hazır (detector=%s, topic=%s, dingil=%.2f m [%s], '
            'kamera_arka_aks=%.2f m [%s], aci_kazanc=%.2f, max_angle=%.1f° [%s]).' % (
                self.detector, g('image_topic'),
                self.dingil_m, 'auto' if self.dingil_oto else 'sabit',
                self.kamera_arka_aks_m, 'auto' if self.kamera_x_oto else 'sabit',
                self.aci_kazanc,
                self.max_angle, 'auto' if self.max_angle_oto else 'sabit',
            )
        )

    def _serit3d_pp_guncelle(self):
        if self.serit3d is not None:
            self.serit3d.pp_parametreleri_ayarla(
                aks_mesafesi_m=self.dingil_m,
                kamera_arka_aks_m=self.kamera_arka_aks_m,
                aci_kazanc=self.aci_kazanc,
                max_aci_deg=self.max_angle,
            )

    def _olculer_zaman_asimi(self):
        if self._olculer_timer is not None:
            self._olculer_timer.cancel()
            self._olculer_timer = None
        if self._olculer_alindi or self._olculer_uyarildi:
            return
        self._olculer_uyarildi = True
        eksik = []
        if self.dingil_oto:
            eksik.append('dingil_m=%.2f m' % self.dingil_m)
        if self.kamera_x_oto:
            eksik.append('kamera_arka_aks_m=%.2f m' % self.kamera_arka_aks_m)
        if self.max_angle_oto:
            eksik.append('max_angle=%.1f°' % self.max_angle)
        if eksik:
            self.get_logger().warn(
                '/demetal/arac_olculeri gelmedi; varsayılanlar kullanılıyor: %s' % ', '.join(eksik)
            )

    def on_olculer(self, msg):
        try:
            d = json.loads(msg.data)
        except ValueError:
            return
        if not isinstance(d, dict):
            return
        self._olculer_alindi = True
        if self._olculer_timer is not None:
            self._olculer_timer.cancel()
            self._olculer_timer = None
        degisen = []
        if self.dingil_oto and 'dingil_m' in d:
            yeni_l = float(d['dingil_m'])
            if yeni_l > 0.0:
                self.dingil_m = yeni_l
                degisen.append('dingil_m=%.3f m' % yeni_l)
        if self.kamera_x_oto and 'kamera_arka_aks_m' in d:
            yeni_kx = float(d['kamera_arka_aks_m'])
            if yeni_kx >= 0.0:
                self.kamera_arka_aks_m = yeni_kx
                degisen.append('kamera_arka_aks_m=%.3f m' % yeni_kx)
        if self.max_angle_oto and 'max_steer_deg' in d:
            yeni_max = float(d['max_steer_deg'])
            if yeni_max > 0.0:
                self.max_angle = yeni_max
                degisen.append('max_angle=%.1f°' % yeni_max)
        self._serit3d_pp_guncelle()
        if degisen:
            self.get_logger().info('Araç ölçülerinden alındı: %s' % ', '.join(degisen))

    def _f(self, pub, v):
        m = Float32()
        m.data = float(v)
        pub.publish(m)

    def _serit_durum_yayinla(self, aci_rad: float, guven: float):
        veri = {
            'aci_rad': round(float(aci_rad), 6),
            'guven': round(max(0.0, min(1.0, float(guven))), 4),
            'kaynak': str(self.detector),
        }
        self.serit_durum_pub.publish(String(data=json.dumps(veri, ensure_ascii=False)))

    def on_kalib(self, msg):
        import warnings
        from .osm_uyarlama import OsmSeritTakipci
        warnings.simplefilter('ignore', getattr(np, 'RankWarning', Warning))   # numpy<2: np.exceptions yok
        kalib = json.loads(msg.data)
        ayar = self.get_parameter('osm_ayar').value
        if not os.path.isabs(ayar):
            ayar = os.path.join(os.path.dirname(os.path.abspath(__file__)), ayar)
        self.serit3d = OsmSeritTakipci(kalib, ayar, float(self.get_parameter('osm_serit_genislik').value))
        self._serit3d_pp_guncelle()
        self.get_logger().info('osm şerit takipçisi hazır (ayar %s): %s' % (os.path.basename(ayar), msg.data))

    def osm_kare(self, frame):
        """osm.py şerit modülü: direksiyon (derece, + sol) -> /line (+ sağ)."""
        if self.serit3d is None:
            self.get_logger().warn('Kamera kalibrasyonu bekleniyor (/demetal/serit_kamera_kalib)',
                                   throttle_duration_sec=2.0)
            return
        s = self.serit3d.guncelle(frame)
        guven = float(s['guven']) if s['bulundu'] else 0.0
        self._f(self.guven_pub, guven)
        if s['bulundu']:
            angle = max(min(-s['direksiyon'], self.max_angle), -self.max_angle)
            self._f(self.pub, angle)
            self._f(self.offset_pub, -s['cte_m'])    # metre, + = yol ortası sağda
            self._serit_durum_yayinla(math.radians(-angle), guven)
            if self.log:
                self.log.write('%s | %s | CTE: %+.2f m | Angle: %.2f | Gen: %.2f m | Guven: %.2f\n' % (
                    datetime.now(), s['durum'], s['cte_m'], angle, s['genislik_m'], s['guven']))
        else:
            self._serit_durum_yayinla(0.0, 0.0)
        if self._ciz_mi():
            draw = self.serit3d.kamera_ar_ciz(frame, s)
            cv2.putText(draw, '%s  guven %.2f' % (s['durum'], s['guven']), (12, 26),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
            if s['bulundu']:
                cv2.putText(draw, 'Angle: %.2f  CTE: %+.2f m' % (-s['direksiyon'], s['cte_m']), (12, 52),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
            self._goster(draw)

    def _ciz_mi(self):
        return (self.show and self.pencere) or self.goruntu_pub.get_subscription_count() > 0

    def _goster(self, draw):
        if self.goruntu_pub.get_subscription_count() > 0:
            m = CompressedImage()
            m.header.stamp = self.get_clock().now().to_msg()
            m.format = 'jpeg'
            m.data = cv2.imencode('.jpg', draw, [cv2.IMWRITE_JPEG_QUALITY, 80])[1].tobytes()
            self.goruntu_pub.publish(m)
        if self.show and self.pencere:
            cv2.imshow('Lane Follow', draw)
            cv2.waitKey(1)

    def callback(self, msg):
        try:
            frame = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
            if frame is None:
                return
            if self.detector == 'osm':
                self.osm_kare(frame)
                return
            h, w = frame.shape[:2]
            vehicle_center = w // 2

            if self.detector == 'yolo':
                noktalar, kutular = yolo_serit_noktalari(self.model, frame, self.conf, self.bakis)
            else:
                noktalar, kutular = cv_serit_noktalari(frame)

            if self.izleyici is not None:
                road_center, left_x, right_x = self.izleyici.guncelle(noktalar, vehicle_center)
            else:
                road_center, left_x, right_x, self.son_genislik = yol_merkezi(
                    noktalar, vehicle_center, self.son_genislik)

            draw = frame.copy() if self._ciz_mi() else None
            if draw is not None:
                for (x1, y1, x2, y2) in kutular:
                    cv2.rectangle(draw, (x1, y1), (x2, y2), (0, 255, 0), 2)
                for (bx, by) in noktalar:
                    cv2.circle(draw, (bx, by), 5, (255, 0, 0), -1)

            self._f(self.guven_pub, 1.0 if road_center is not None else 0.0)
            if road_center is not None:
                offset = road_center - vehicle_center
                angle = max(min(offset * self.kp, self.max_angle), -self.max_angle)
                self._f(self.offset_pub, offset)
                self._f(self.vehicle_center_pub, vehicle_center)
                self._f(self.road_center_pub, road_center)
                self._f(self.pub, angle)
                self._serit_durum_yayinla(math.radians(-angle), 1.0)
                if self.log:
                    self.log.write('%s | Offset: %d | Angle: %.2f\n' % (datetime.now(), offset, angle))

                if draw is not None:
                    cv2.line(draw, (vehicle_center, h), (vehicle_center, h - 150), (0, 0, 255), 3)
                    for x in (left_x, right_x):
                        if x is not None:
                            cv2.line(draw, (x, h), (x, h - 150), (255, 255, 0), 3)
                    cv2.line(draw, (road_center, h), (road_center, h - 150), (255, 0, 0), 4)
                    cv2.putText(draw, 'Offset: %d' % offset, (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 255), 2)
                    cv2.putText(draw, 'Angle: %.2f' % angle, (20, 80), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)
            else:
                self._serit_durum_yayinla(0.0, 0.0)

            if draw is not None:
                self._goster(draw)
        except Exception as e:
            self.get_logger().error(str(e))
        finally:
            self.done_pub.publish(Bool(data=True))  # köprü kilit adımı: bu kare işlendi

    def destroy_node(self):
        if self.log:
            self.log.close()
        if self.show:
            try:
                cv2.destroyAllWindows()
            except BaseException:
                pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = LaneFollower()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():    # [Demetal-YZT, Humble] Ctrl-C'de rclpy zaten kapatmis olabilir
            rclpy.shutdown()


if __name__ == '__main__':
    main()
