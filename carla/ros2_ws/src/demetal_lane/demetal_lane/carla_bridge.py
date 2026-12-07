#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""GebzeSim (CARLA 0.9.15) <-> ROS2 adaptoru.

  * Demetal robotaksiyi (veya Bee1) Gebze start noktasinda olusturur
  * On RGB kamerayi (gebze_kalibre pozlama) JPEG CompressedImage olarak yayinlar
  * vehicle.beemobs.bee1 (veya sensors:=bee1) secilince sensor takimini takar
    (bee1_sensorler.py: ZED2, VLP-16, Xsens MTi-680, tf_static)
  * Surus modlari (yalniz adaptor):
      - dur     : fren + el freni
      - klavye  : /demetal/klavye uzerinden dogrudan pedal/direksiyon
      - kumanda : Beemobs kumandasi (beemobs_kumanda.py)
      - ortak   : /arac/komut (AckermannDriveStamped) -> direksiyon + mergen_kontrol.hiz_pid
    Eski mod adlari ('waypoint', 'hibrit', 'serit', 'otonom', 'harici') -> 'ortak'a eslenir.
  * RViz: /demetal/odom, kamera goruntusu + camera_info, /demetal/harita, /demetal/engeller
"""
import json
import math
import threading
import signal
import time

import carla
import cv2
import numpy as np
import rclpy
from ackermann_msgs.msg import AckermannDriveStamped
from geometry_msgs.msg import Point, TransformStamped
from builtin_interfaces.msg import Time as TimeMsg
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.exceptions import InvalidHandle
from rclpy.impl.implementation_singleton import rclpy_implementation as _rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import CameraInfo, CompressedImage, Image
from std_msgs.msg import ColorRGBA, Empty, Float32, Float32MultiArray, String
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster
from vision_msgs.msg import Detection3DArray
from visualization_msgs.msg import Marker, MarkerArray

from .ideal_algi import engelleri_ayristir, gt_mesajlari_olustur
from .mod_esleme import KOPRU_MODLARI, mod_coz
from .serit_gt import serit_gt_olustur, teker_yerel_konumlari

_RCL_HATALARI = tuple(e for e in (getattr(_rclpy, 'RCLError', None), InvalidHandle) if e is not None)

try:
    from mergen_kontrol.hiz_pid import HizPID, aci_to_steer as _aci_to_steer, yonlu_hiz_hesapla as _yonlu_hiz_hesapla
    _ORTAK_PID_MEVCUT = True
    _ORTAK_PID_HATA = ''
except ImportError as _exc:
    HizPID = None
    _aci_to_steer = None
    _yonlu_hiz_hesapla = None
    _ORTAK_PID_MEVCUT = False
    _ORTAK_PID_HATA = str(_exc)


def quat_rpy(roll, pitch, yaw):
    """ROS (sağ el) RPY radyan -> (x, y, z, w)."""
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    return (sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy)


MODLAR = KOPRU_MODLARI

class CarlaBridge(Node):
    def __init__(self):
        super().__init__('carla_bridge')
        p = {
            'host': '127.0.0.1', 'port': 2000, 'timeout': 20.0,
            'map': 'gebze',                       # boşsa harita değiştirilmez
            'vehicle': 'vehicle.demetal.robotaksi',
            'fallback_vehicle': 'vehicle.tesla.model3',
            'spawn': '-0.31,1.24,139',            # x,y,yaw (gebze_baslatici ayarlar.json)
            'image_topic': '/demetal/front_camera/image_raw/compressed',
            'image_w': 640, 'image_h': 360, 'fov': 100.0, 'fps': 20.0,
            # kamera: 'auto' -> aracın sınır kutusundan (ön kenar - cam_x_geri, çatı + cam_z_ust)
            'cam_x': 'auto', 'cam_y': 0.0, 'cam_z': 'auto', 'cam_pitch': -8.0,
            'cam_x_geri': 0.10, 'cam_z_ust': 0.05,
            'exposure': True, 'jpeg_quality': 85,
            'max_steer_deg': 0.0,                 # 0 -> aracın fizik ayarından (Demetal 25°)
            'speed_kp': 0.25, 'speed_ki': 0.05, 'max_throttle': 0.6,
            'ortak_cmd_timeout': 0.5,             # sn; /arac/komut gelmezse fren
            'follow_spectator': True,
            'hud': True,                          # sim penceresinin sağ üstüne durum yazısı (follow_spectator ile)
            'sync': True, 'dt': 0.05,
            'max_steer_rate': 1.5,                # steer birimi / sim-sn (1.0 = tam kilit)
            # araca özgü ayarlar arac_profilleri/<araç>.yaml'dan gelir (ARAC_ANAHTARLARI); 'auto' = profilden
            # bee1 = Bee1 sensör takımı (ZED2 stereo, Xsens IMU/GNSS; VSLAM ve bizim EKF bunu kullanır)
            # none = sensör yok. Dikkat: demetal_robotaksi.yaml profili 'none' der; kokpit Demetal aracında da
            # sensors:=bee1 verir (gerçek aracımızın sensörleri henüz modellenmedi, Bee1'inkiler ödünç).
            'sensors': 'auto',
            'lane_camera': 'auto',                # zed | front
            'zed_hz': 15.0, 'zed_depth': True, 'zed_max_depth': 40.0,
            'lidar_range': 100.0, 'lidar_min_range': 0.4,
            'xsens_yaw_ofset_deg': 1.0,           # UKF'in eklediği montaj ofseti (ukf_gebze.yaml)
            'positionlla_sigma': 0.02, 'gnss_sigma': 1.5, 'gnss_hz': 4.0, 'rakim': 45.0,
            # Başlangıç sürüş modu: MODLAR'dan biri (dur | klavye | kumanda | ortak).
            'control': 'ortak',
            # [Demetal-YZT] arka aks -> arac on ucu mesafesi (m): 'auto' -> bb.location.x + bb.extent.x - base.x
            'on_uc_ofset_m': 'auto',
            'joy_dev': 'auto',                    # auto -> ilk /dev/input/by-id/*-event-joystick
            'pedal_throttle_max': 0.7,            # pedal 120 -> bu gaz
            # RViz
            'rviz': True, 'publish_raw': True, 'map_frame': 'map',
            # [Demetal-YZT] sim_saati: /clock yayinla, mesajlari SIM saatiyle damgala (duvar saati sim hizi
            # gercek zamandan farkliyken hiz*dt'yi bozar: 0.91x'te %10 fazla yol olculdu). publish_tf: false ->
            # kusursuz map->base_link TF'i yayinlanmaz (bizim EKF yayinlarken: her donusumun tek yayincisi).
            'sim_saati': True, 'publish_tf': True,
            'ideal_algi': False,
            'test_engeller': '',                  # "x,y,yaw_deg,tur;..." ENU (tur: arac|bariyer|koni)
        }
        for k, v in p.items():
            if k == 'on_uc_ofset_m':
                self.declare_parameter(k, v, ParameterDescriptor(dynamic_typing=True))
            else:
                self.declare_parameter(k, v)
        self.P = {k: self.get_parameter(k).value for k in p}
        self._profil_yukle()

        self.img_pub = self.create_publisher(CompressedImage, self.P['image_topic'], 1)
        self.speed_pub = self.create_publisher(Float32, '/demetal/speed', 10)

        self.sim_t = 0.0
        self.kare_wall = 0.0
        self.eski_ayar = None
        self.steer = 0.0
        self.ortak_aci = 0.0
        self.ortak_hiz = 0.0
        self.ortak_ivme = 0.0
        self.ortak_cmd_t = -1e9
        self._ortak_geri = False
        self._eski_mod_uyarildi = set()

        baslangic_mod, mod_uyari = mod_coz(self.P['control'], self._eski_mod_uyarildi)
        if mod_uyari:
            self.get_logger().warn(mod_uyari)
        if baslangic_mod is None:
            raise RuntimeError('control: %s (%s)' % (' | '.join(MODLAR), self.P['control']))

        if _ORTAK_PID_MEVCUT:
            self.hiz_pid = HizPID(
                kp=float(self.P['speed_kp']),
                ki=float(self.P['speed_ki']),
                max_throttle=float(self.P['max_throttle']),
            )
        else:
            self.hiz_pid = None
            self.get_logger().error(
                "mergen_kontrol.hiz_pid import edilemedi (%s) — 'ortak' modu reddedilecek "
                '(mergen_ws/install source edilmis mi?)' % _ORTAK_PID_HATA
            )
        if baslangic_mod == 'ortak' and not _ORTAK_PID_MEVCUT:
            raise RuntimeError(
                "mergen_kontrol.hiz_pid import edilemedi: 'ortak' modu kullanilamaz (%s)"
                % _ORTAK_PID_HATA
            )

        self.lock = threading.Lock()
        self._kapatiliyor = False
        self.actors = []
        self.sensorler = None
        self.son_kare = -1                        # şerit kamerasının son kare numarası
        self.tick_frame = -2
        self.sim_saat_s = 0.0                      # son tick'in sim zamani (s)
        self.kare_ref = None                       # (carla kare no, sim zamani) ilk tick
        self.clock_pub = None
        self.her_tick_kare = True                 # şerit kamerası her sim adımında kare verir mi
        self.cam_tf = None                        # ön kamera (CARLA araç çerçevesi): x, y, z, pitch
        self.base = (0.0, 0.0, 0.0)               # base_link (arka aks, zemin), CARLA araç çerçevesi
        self.on_uc_m = 2.10
        self.kumanda = None
        self.durum_pub = self.create_publisher(String, '/demetal/kumanda_durum', 10)
        if baslangic_mod == 'kumanda':
            self._kumanda_ac()
        # [Demetal-YZT] Kopru yalniz adaptor modlari: dur | klavye | kumanda | ortak (/arac/komut)
        #   Istek: /demetal/surus_modu_istek (String)
        #   Durum: /demetal/surus_modu (kalici) + /demetal/surus_durum (JSON, 5 Hz)
        #   Klavye: /demetal/klavye [gaz, fren, direksiyon(+sag), geri, el_freni]. Basa al: /demetal/arac_sifirla
        self.mod = baslangic_mod
        self.klavye = (0.0, 0.0, 0.0, 0.0, 0.0)
        self.klavye_t = 0.0
        self.mod_pub = self.create_publisher(
            String, '/demetal/surus_modu', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(String, '/demetal/surus_modu_istek', self.on_mod_istek, 10)
        self.create_subscription(Float32MultiArray, '/demetal/klavye', self.on_klavye, 10)
        self.create_subscription(Empty, '/demetal/arac_sifirla', self.on_sifirla, 10)
        self.son_hata = ''
        self.surus_durum = {}
        self._durum_say = 0
        self.create_subscription(AckermannDriveStamped, '/arac/komut', self.on_arac_komut, 10)
        self.surus_durum_pub = self.create_publisher(String, '/demetal/surus_durum', 10)
        self._mod_yayinla()
        # Şerit kamerasının gerçek iç/dış kalibrasyonu (detector:=osm 3B zemin projeksiyonu için)
        self.kalib_pub = self.create_publisher(
            String, '/demetal/serit_kamera_kalib', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.arac_olculeri_pub = self.create_publisher(
            String, '/demetal/arac_olculeri', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.serit_gt_pub = self.create_publisher(String, '/demetal/serit_gt', 10)
        self._serit_gt_son_t = -1e9
        self.teker_yerel = []
        self._gt_son_t = -1e9
        if bool(self.P['ideal_algi']):
            self.gt_isiklar_pub = self.create_publisher(Detection3DArray, '/algi/gt/isiklar', 10)
            self.gt_levhalar_pub = self.create_publisher(Detection3DArray, '/algi/gt/levhalar', 10)
            self.gt_engeller_pub = self.create_publisher(Detection3DArray, '/algi/gt/engeller', 10)
        else:
            self.gt_isiklar_pub = self.gt_levhalar_pub = self.gt_engeller_pub = None
        if self.P['rviz']:
            self.tf_pub = TransformBroadcaster(self)
            self.tf_statik = StaticTransformBroadcaster(self)
            self.odom_pub = self.create_publisher(Odometry, '/demetal/odom', 10)
            self.raw_pub = self.create_publisher(Image, '/demetal/front_camera/image_raw', 1)
            self.info_pub = self.create_publisher(CameraInfo, '/demetal/front_camera/camera_info', 1)
            kalici = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.harita_pub = self.create_publisher(MarkerArray, '/demetal/harita', kalici)
            self.engel_pub = self.create_publisher(MarkerArray, '/demetal/engeller', 1)

        try:
            self._baglan()
        except Exception:
            self.temizle()   # senkron mod açıldıysa geri al, oluşan aktörleri sil
            raise
        self.create_timer(0.005 if self.P['sync'] else float(self.P['dt']), self.kontrol_dongusu)
        if self.P['rviz']:
            self._rviz_statik()
            self.create_timer(1.0, self._engelleri_yayinla)

    # ------------------------------------------------------------------ CARLA
    def _baglan(self):
        P = self.P
        self.client = carla.Client(P['host'], int(P['port']))
        self.client.set_timeout(float(P['timeout']))
        self.world = self.client.get_world()
        harita = self.world.get_map().name
        self.get_logger().info('CARLA bağlı, harita: %s' % harita)
        if P['map'] and P['map'].lower() not in harita.lower():
            adaylar = [m for m in self.client.get_available_maps() if P['map'].lower() in m.lower()]
            if not adaylar:
                raise RuntimeError('"%s" haritası yok. Mevcut: %s' % (P['map'], self.client.get_available_maps()))
            self.get_logger().info('Harita yükleniyor: %s' % adaylar[0])
            self.world = self.client.load_world(adaylar[0])
        self.map = self.world.get_map()
        if P['sync']:
            self.eski_ayar = self.world.get_settings()
            ayar = self.world.get_settings()
            ayar.synchronous_mode = True
            ayar.fixed_delta_seconds = float(P['dt'])
            self.world.apply_settings(ayar)
            self.get_logger().info('Senkron mod: dt=%.3f s' % float(P['dt']))
        bpl = self.world.get_blueprint_library()

        try:
            bp = bpl.find(P['vehicle'])
        except (IndexError, RuntimeError):
            self.get_logger().warn('%s bulunamadı, %s kullanılıyor' % (P['vehicle'], P['fallback_vehicle']))
            bp = bpl.find(P['fallback_vehicle'])
        bp.set_attribute('role_name', 'hero')

        # [Demetal-YZT] onceki kopru temiz kapanmadiysa araci ve sensorleri dunyada kalir -> spawn hatasi
        # 06.12.2026: kalan arac yeni aracin ~4 m onunde takili kaldiysa yeni arac ona carpip kalkamiyordu.
        # Silmeyi dogrula, gerekirse tekrarla.
        for deneme in range(3):
            artik = [a for a in self.world.get_actors()
                     if a.attributes.get('role_name') in ('hero', 'test_engel')]
            if not artik:
                break
            ids = {a.id for a in artik}
            for a in self.world.get_actors():
                if a.parent is not None and a.parent.id in ids:
                    a.destroy()
            for a in artik:
                a.destroy()
            self.get_logger().warn('Onceki kopruden kalan %d aktor silindi (%d. deneme)' % (len(artik), deneme + 1))
            if P['sync']:
                self.world.tick()
            else:
                time.sleep(0.2)
        self.spawn_tf = self._spawn_noktasi()
        self.vehicle = self.world.try_spawn_actor(bp, self.spawn_tf)
        if self.vehicle is None:
            raise RuntimeError('Araç oluşturulamadı (spawn noktası dolu olabilir)')
        self.actors.append(self.vehicle)
        self.get_logger().info('Araç: %s (id %d)' % (bp.id, self.vehicle.id))
        self._fizik_ayarla(bp.id)
        self._test_engeller_olustur(bpl)
        self._tick()
        self.base = self._arka_aks()
        self.teker_yerel = teker_yerel_konumlari(self.vehicle)
        bb = self.vehicle.bounding_box
        dingil_m = float(self._dingil_mesafesi())
        uzunluk_m = 2.0 * float(bb.extent.x)
        on_uc_hesap = float(bb.location.x + bb.extent.x - self.base[0])
        ofset_p = P['on_uc_ofset_m']
        if isinstance(ofset_p, str) and ofset_p.strip().lower() in ('', 'auto'):
            self.on_uc_m = on_uc_hesap
        else:
            self.on_uc_m = float(ofset_p)
        P['on_uc_ofset_m'] = self.on_uc_m
        if float(P['max_steer_deg']) <= 0:
            P['max_steer_deg'] = max(w.max_steer_angle for w in self.vehicle.get_physics_control().wheels)
        cx = bb.location.x + bb.extent.x - float(P['cam_x_geri']) if P['cam_x'] == 'auto' else float(P['cam_x'])
        cz = bb.location.z + bb.extent.z + float(P['cam_z_ust']) if P['cam_z'] == 'auto' else float(P['cam_z'])
        self.get_logger().info(
            'Araç boyutu %.2fx%.2fx%.2f m, base_link x=%.3f, on_uc=%.3f m '
            '(bb.x=%.3f+ext=%.3f-base=%.3f), dingil %.3f m, kamera x=%.2f z=%.2f pitch=%.1f, tam direksiyon %.1f°' % (
                uzunluk_m, 2 * bb.extent.y, 2 * bb.extent.z, self.base[0], self.on_uc_m,
                bb.location.x, bb.extent.x, self.base[0], dingil_m,
                cx, cz, float(P['cam_pitch']), P['max_steer_deg']))

        profil = P['sensors']
        serit = P['lane_camera']
        if profil == 'bee1':
            from .bee1_sensorler import Bee1Sensorler
            self.sensorler = Bee1Sensorler(self, self.world, self.vehicle, P,
                                           sol_goz_cb=self.on_image if serit == 'zed' else None)
        elif profil != 'none':
            raise RuntimeError('Bilinmeyen sensors profili: %s (bee1 | none)' % profil)
        if serit == 'zed':
            if self.sensorler is None:
                raise RuntimeError("lane_camera:=zed yalnız sensors:=bee1 ile kullanılabilir")
            self.her_tick_kare = not P['sync'] or 1.0 / float(P['zed_hz']) <= float(P['dt']) + 1e-6
            self.get_logger().info('Şerit kamerası: ZED2 sol göz -> %s' % P['image_topic'])
            from .bee1_sensorler import ZED_CENTER_PITCH_DEG, ZED_H, ZED_W
            sol, _, _ = self.sensorler._zed_noktalari()     # base_link (zemin) çerçevesi, ROS ekseni
            fx, ccx, ccy = self.sensorler.K
            self._arac_olculeri_yayinla(on_uc_hesap, dingil_m, uzunluk_m, float(P['max_steer_deg']),
                                        float(sol[0]), 2.0 * float(bb.extent.y))
            self._kalib_yayinla(ZED_W, ZED_H, fx, ccx, ccy, sol[2], ZED_CENTER_PITCH_DEG, sol[1])
            return

        self._arac_olculeri_yayinla(on_uc_hesap, dingil_m, uzunluk_m, float(P['max_steer_deg']),
                                    float(cx - self.base[0]), 2.0 * float(bb.extent.y))
        cbp = bpl.find('sensor.camera.rgb')
        cbp.set_attribute('image_size_x', str(P['image_w']))
        cbp.set_attribute('image_size_y', str(P['image_h']))
        cbp.set_attribute('fov', str(P['fov']))
        cbp.set_attribute('sensor_tick', str(float(P['dt']) if P['sync'] else 1.0 / float(P['fps'])))
        if P['exposure']:  # gebze_kalibre (ZED'e göre ölçülmüş)
            for k, v in (('exposure_mode', 'histogram'), ('exposure_min_bright', '11.6'),
                         ('exposure_max_bright', '11.6'), ('temp', '5200')):
                if cbp.has_attribute(k):
                    cbp.set_attribute(k, v)
        tf = carla.Transform(carla.Location(x=cx, y=float(P['cam_y']), z=cz),
                             carla.Rotation(pitch=P['cam_pitch']))
        self.cam_tf = (cx, float(P['cam_y']), cz, float(P['cam_pitch']))
        self.camera = self.world.spawn_actor(cbp, tf, attach_to=self.vehicle)
        self.actors.append(self.camera)
        self.camera.listen(self.on_image)
        W, H = int(P['image_w']), int(P['image_h'])
        f = W / (2.0 * math.tan(math.radians(float(P['fov'])) / 2.0))
        # CARLA: pitch<0 aşağı, y sağ  ->  kalibrasyon: pitch aşağı +, y sol +; yükseklik zeminden (arka aks)
        self._kalib_yayinla(W, H, f, W / 2.0, H / 2.0, cz - self.base[2], -float(P['cam_pitch']),
                            -(float(P['cam_y']) - self.base[1]))

    def _arac_olculeri_yayinla(self, on_uc_m, dingil_m, uzunluk_m, max_steer_deg, kamera_arka_aks_m, genislik_m=1.22):
        self.arac_olculeri_pub.publish(String(data=json.dumps({
            'on_uc_m': round(float(on_uc_m), 4),
            'dingil_m': round(float(dingil_m), 4),
            'uzunluk_m': round(float(uzunluk_m), 4),
            'genislik_m': round(float(genislik_m), 4),
            'max_steer_deg': round(float(max_steer_deg), 2),
            'kamera_arka_aks_m': round(float(kamera_arka_aks_m), 4),
        })))

    def _test_engel_blueprint(self, bpl, tur):
        adaylar = {
            'arac': ('vehicle.tesla.model3', 'vehicle.audi.a2', 'vehicle.*'),
            'bariyer': ('static.prop.streetbarrier', 'static.prop.sm_engel_subariyeri_kirmizi',
                        'static.prop.sm_engel_subariyeri_beyaz', 'static.prop.*'),
            'koni': ('static.prop.trafficcone01', 'static.prop.constructioncone',
                     'static.prop.sm_engel_duba', 'static.prop.*'),
        }.get(tur, ('static.prop.*',))
        for kalip in adaylar:
            if '*' in kalip:
                eslesen = list(bpl.filter(kalip))
                if eslesen:
                    return eslesen[0]
            else:
                try:
                    return bpl.find(kalip)
                except (IndexError, RuntimeError):
                    continue
        return None

    def _test_engeller_olustur(self, bpl):
        tanimi = str(self.P.get('test_engeller', '') or '').strip()
        if not tanimi:
            return
        try:
            liste = engelleri_ayristir(tanimi)
        except ValueError as exc:
            self.get_logger().error('test_engeller gecersiz: %s' % exc)
            return
        for idx, e in enumerate(liste):
            bp = self._test_engel_blueprint(bpl, e['tur'])
            if bp is None:
                self.get_logger().warn('test_engel #%d (%s): blueprint bulunamadi' % (idx + 1, e['tur']))
                continue
            if bp.has_attribute('role_name'):
                bp.set_attribute('role_name', 'test_engel')
            if bp.has_attribute('is_invincible'):
                bp.set_attribute('is_invincible', 'false')
            cx, cy, cyaw = e['carla_x'], e['carla_y'], e['carla_yaw_deg']
            z = 0.5
            try:
                wp = self.map.get_waypoint(carla.Location(x=cx, y=cy, z=0.0),
                                           project_to_road=True, lane_type=carla.LaneType.Any)
                if wp is not None:
                    z = float(wp.transform.location.z) + (0.3 if e['tur'] == 'arac' else 0.02)
            except Exception:
                pass
            # Yol kenarinda (kaldirim/banket) carpisma yuzunden spawn reddedilebilir: once yukseltip dene
            # (arac yercekimiyle oturur), olmazsa yere en yakin konuma 0.3 m adimlarla yanal kaydir.
            akt = None
            for dz in (0.0, 0.5, 1.0, 1.5):
                tf = carla.Transform(carla.Location(x=cx, y=cy, z=z + dz), carla.Rotation(yaw=cyaw))
                akt = self.world.try_spawn_actor(bp, tf)
                if akt is not None:
                    if dz > 0.0:
                        self.get_logger().info('test_engel #%d: %.1f m yukseltilerek konuldu' % (idx + 1, dz))
                    break
            if akt is None:
                self.get_logger().warn('test_engel #%d (%s) (%.2f, %.2f) spawn edilemedi' % (
                    idx + 1, e['tur'], e['x_enu'], e['y_enu']))
                continue
            if e['tur'] == 'arac':
                akt.apply_control(carla.VehicleControl(throttle=0.0, brake=1.0, hand_brake=True))
            self.actors.append(akt)
            self.get_logger().info(
                'test_engel #%d: %s (%s) ENU=(%.2f, %.2f, %.1f deg) id=%d' % (
                    idx + 1, e['tur'], bp.id, e['x_enu'], e['y_enu'], e['yaw_enu_deg'], akt.id))

    def _kalib_yayinla(self, w, h, fx, cx, cy, yukseklik, pitch_asagi_deg, y_ofset):
        d = {'width': int(w), 'height': int(h), 'fx': float(fx), 'fy': float(fx), 'cx': float(cx), 'cy': float(cy),
             'pitch_rad': math.radians(float(pitch_asagi_deg)), 'kamera_yukseklik_m': float(yukseklik),
             'kamera_y_ofset_m': float(y_ofset)}
        self.kalib_pub.publish(String(data=json.dumps(d)))
        self.get_logger().info('Şerit kamera kalibrasyonu: fx=%.1f yükseklik=%.3f m pitch=%.2f° aşağı y=%.3f' % (
            fx, yukseklik, pitch_asagi_deg, y_ofset))

    def _profil_yukle(self):
        """Araca özgü ayarlar: arac_profilleri/*.yaml içinden 'vehicle' alanı eşleşen dosya.
        Profil anahtarı ROS parametresi olarak (profil değeriyle) açılır; dışarıdan verilen değer geçerli olur,
        'auto' verilmişse profil değeri kullanılır."""
        import glob
        import os
        import yaml
        klasor = os.path.join(os.path.dirname(os.path.realpath(__file__)), 'arac_profilleri')
        profiller = {}
        for yol in sorted(glob.glob(os.path.join(klasor, '*.yaml'))):
            with open(yol) as f:
                d = yaml.safe_load(f) or {}
            profiller[d.get('vehicle')] = (yol, d)
        if self.P['vehicle'] not in profiller:
            raise RuntimeError('%s için araç profili yok (%s). Mevcut: %s' % (
                self.P['vehicle'], klasor, ', '.join(k for k in profiller if k)))
        yol, d = profiller[self.P['vehicle']]
        for k, v in d.items():
            if k == 'vehicle':
                continue
            if k in self.P:
                if self.P[k] == 'auto':
                    self.P[k] = v
                continue
            self.declare_parameter(k, v)
            deger = self.get_parameter(k).value
            self.P[k] = v if deger == 'auto' else deger
        self.get_logger().info('Araç profili: %s' % os.path.basename(yol))

    def _fizik_ayarla(self, bp_id):
        dz = float(self.P['com_z_ofset'])
        pc = self.vehicle.get_physics_control()
        c = pc.center_of_mass
        self.get_logger().info('Fizik: kütle %.0f kg, COM (%.2f, %.2f, %.2f), moi %.2f' % (pc.mass, c.x, c.y, c.z, pc.moi))
        if abs(dz) < 1e-6:
            return
        pc.center_of_mass = carla.Vector3D(c.x, c.y, c.z + dz)
        self.vehicle.apply_physics_control(pc)
        self.get_logger().info('COM z %+.2f m kaydırıldı -> %.2f (yatmayı azaltır)' % (dz, c.z + dz))

    def _arka_aks(self):
        """Arka aks merkezi + zemin, CARLA araç çerçevesinde (bee1_sensorler._base_link_bul ile aynı)."""
        M = np.array(self.vehicle.get_transform().get_inverse_matrix())
        tek = []
        for w in self.vehicle.get_physics_control().wheels:
            p = M @ np.array([w.position.x / 100.0, w.position.y / 100.0, w.position.z / 100.0, 1.0])
            tek.append((p[0], p[1], p[2], w.radius / 100.0))
        tek.sort(key=lambda t: t[0])
        arka = tek[:2]
        return (sum(t[0] for t in arka) / 2.0, sum(t[1] for t in arka) / 2.0,
                sum(t[2] - t[3] for t in arka) / 2.0)

    def _dingil_mesafesi(self):
        # [Demetal-YZT duzeltmesi, 01.12.2026] Teker konumlari DUNYA cercevesinde gelir. Eskiden dunya x farki
        # aliniyordu: yalniz arac yaw=0 iken dogru (start yaw 139'da 1.50 m yerine 1.50*|cos139| = 1.13 m).
        # Pure Pursuit delta = atan(2 L sin a / Ld) -> L kucuk = az direksiyon. Artik aracin kendi cercevesinde.
        M = np.array(self.vehicle.get_transform().get_inverse_matrix())
        xs = sorted((M @ np.array([w.position.x / 100.0, w.position.y / 100.0, w.position.z / 100.0, 1.0]))[0]
                    for w in self.vehicle.get_physics_control().wheels)
        return (xs[-1] + xs[-2]) / 2.0 - (xs[0] + xs[1]) / 2.0

    def _arka_aks_dunya(self):
        t = self.vehicle.get_transform()
        bx, by, bz = self.base
        return t.transform(carla.Location(x=bx, y=by, z=bz)), t.rotation.yaw

    def _spawn_noktasi(self):
        """manual_control.py'deki Gebze spawn mantığı: x,y'ye en yakın, yaw'a uygun şerit."""
        try:
            v = [float(s) for s in self.P['spawn'].split(',')]
            loc = carla.Location(x=v[0], y=v[1], z=0.0)
            wp = self.map.get_waypoint(loc, project_to_road=True, lane_type=carla.LaneType.Driving)
            if len(v) > 2:
                fark = lambda w: abs(((w.transform.rotation.yaw - v[2]) + 180.0) % 360.0 - 180.0)
                yakin = [w for w in self.map.generate_waypoints(0.5) if w.transform.location.distance(loc) < 1.5]
                if yakin:
                    wp = min(yakin, key=lambda w: (fark(w) > 30.0, w.transform.location.distance(loc)))
            self.get_logger().info('Spawn: yol %d şerit %d yaw %.1f' % (wp.road_id, wp.lane_id, wp.transform.rotation.yaw))
            return carla.Transform(wp.transform.location + carla.Location(z=0.5), wp.transform.rotation)
        except Exception as e:
            self.get_logger().warn('spawn parametresi kullanılamadı (%s), harita spawn noktası' % e)
            return self.map.get_spawn_points()[0]

    # -------------------------------------------------------------- callbacks
    def on_image(self, image):  # CARLA thread'i
        if getattr(self, '_kapatiliyor', False) or not rclpy.ok():
            return
        self.son_kare = image.frame
        bgra = np.frombuffer(image.raw_data, dtype=np.uint8).reshape((image.height, image.width, 4))
        ok, jpg = cv2.imencode('.jpg', bgra[:, :, :3], [cv2.IMWRITE_JPEG_QUALITY, int(self.P['jpeg_quality'])])
        if not ok:
            return
        try:
            msg = CompressedImage()
            msg.header.stamp = self.zaman_msg()
            msg.header.frame_id = 'front_camera'
            msg.format = 'jpeg'
            msg.data = jpg.tobytes()
            self.img_pub.publish(msg)
            if self.P['rviz'] and self.cam_tf is not None:     # bee1/ZED'de görüntüyü bee1_sensorler basar
                frame = 'front_camera_optical'
                if self.P['publish_raw'] and self.raw_pub.get_subscription_count() > 0:
                    raw = Image()
                    raw.header.stamp, raw.header.frame_id = msg.header.stamp, frame
                    raw.height, raw.width, raw.encoding = image.height, image.width, 'bgr8'
                    raw.step = image.width * 3
                    raw.data = np.ascontiguousarray(bgra[:, :, :3]).tobytes()
                    self.raw_pub.publish(raw)
                info = CameraInfo()
                info.header.stamp, info.header.frame_id = msg.header.stamp, frame
                info.width, info.height = image.width, image.height
                f = image.width / (2.0 * math.tan(math.radians(float(self.P['fov'])) / 2.0))
                info.distortion_model = 'plumb_bob'
                info.d = [0.0] * 5
                info.k = [f, 0.0, image.width / 2.0, 0.0, f, image.height / 2.0, 0.0, 0.0, 1.0]
                info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
                info.p = [f, 0.0, image.width / 2.0, 0.0, 0.0, f, image.height / 2.0, 0.0, 0.0, 0.0, 1.0, 0.0]
                self.info_pub.publish(info)
        except _RCL_HATALARI:
            return

    def on_arac_komut(self, msg):
        with self.lock:
            self.ortak_aci = float(msg.drive.steering_angle)
            self.ortak_hiz = float(msg.drive.speed)
            self.ortak_ivme = float(msg.drive.acceleration)
            self.ortak_cmd_t = self.sim_t

    def _tick(self):
        if self.P['sync']:
            self.kare_wall = time.time()
            self.tick_frame = self.world.tick()
            snap = self.world.get_snapshot()
        else:
            snap = self.world.wait_for_tick()
        self._saat_guncelle(snap)

    # [Demetal-YZT] sim saati: zamanlayici duvar saatinde kalir (sim saatinde olsa kilitlenir: saat ancak
    # tick ile ilerler, tick de zamanlayiciyla atilir); yalniz damgalar ve /clock sim zamanidir.
    def _saat_guncelle(self, snap):
        if snap is None:
            return
        self.sim_saat_s = snap.timestamp.elapsed_seconds
        if self.kare_ref is None:
            self.kare_ref = (snap.frame, self.sim_saat_s)
        if self.P['sim_saati']:
            if self.clock_pub is None:
                self.clock_pub = self.create_publisher(Clock, '/clock', 10)
            c = Clock()
            c.clock = self._sn_msg(self.sim_saat_s)
            self.clock_pub.publish(c)

    @staticmethod
    def _sn_msg(t):
        m = TimeMsg()
        m.sec = int(t)
        m.nanosec = int(round((t - int(t)) * 1e9)) % 1000000000
        return m

    def zaman_msg(self):
        """Mesaj damgasi: sim_saati ise son tick'in sim zamani, degilse duvar saati."""
        return self._sn_msg(self.sim_saat_s) if self.P['sim_saati'] else self.get_clock().now().to_msg()

    def kare_zamani(self, frame):
        """CARLA kare numarasinin sim zamani (senkron modda dt sabit -> kesin), saniye."""
        if not self.P['sim_saati']:
            return self.get_clock().now().nanoseconds * 1e-9
        if self.kare_ref is None or not self.P['sync']:
            return self.sim_saat_s
        return self.kare_ref[1] + (frame - self.kare_ref[0]) * float(self.P['dt'])

    def kontrol_dongusu(self):
        P = self.P
        dt = float(P['dt'])
        if P['sync']:
            if time.time() - self.kare_wall < dt:
                return
        else:
            self.sim_t += dt
        v = self.vehicle.get_velocity()
        hiz = math.sqrt(v.x ** 2 + v.y ** 2 + v.z ** 2)
        m = Float32()
        m.data = hiz
        self.speed_pub.publish(m)

        with self.lock:
            ortak_aci, ortak_hiz, ortak_yas = self.ortak_aci, self.ortak_hiz, self.sim_t - self.ortak_cmd_t
        ctrl = carla.VehicleControl()
        v_hedef = None
        aci = 0.0
        mod = self.mod
        kaynak = ''

        def fren(guc=1.0):
            if self.hiz_pid is not None:
                self.hiz_pid.sifirla()
            ctrl.throttle, ctrl.brake, ctrl.hand_brake = 0.0, guc, guc >= 1.0 and hiz < 0.1
            ctrl.steer = self.steer

        if mod == 'kumanda' and self.kumanda is not None:
            ctrl = self._kumanda_kontrol(dt)
            kaynak = 'kumanda'
        elif mod in ('dur', 'kumanda'):
            fren()
            kaynak = 'duruyor'
        elif mod == 'klavye':
            gaz, frn, yon, geri, el = self.klavye
            if time.time() - self.klavye_t > 0.5:          # panel sustu (odak kaybi vb.) -> fren
                gaz, frn = 0.0, 1.0
            adim = float(P['max_steer_rate']) * dt * 2.0
            self.steer += max(-adim, min(adim, yon - self.steer))
            ctrl.steer = self.steer
            ctrl.throttle, ctrl.brake = float(gaz), float(frn)
            ctrl.reverse, ctrl.hand_brake = bool(geri), bool(el)
            kaynak = 'klavye'
        elif mod == 'ortak':
            if not _ORTAK_PID_MEVCUT or self.hiz_pid is None:
                fren(1.0)
                self.son_hata = 'mergen_kontrol.hiz_pid yuklenemedi'
                kaynak = 'hata (hiz_pid yok)'
            elif ortak_yas > float(P['ortak_cmd_timeout']):
                fren(1.0)
                kaynak = 'ortak komutu yok -> fren'
            else:
                max_steer_rad = math.radians(float(P['max_steer_deg']))
                # CARLA steer + sag, REP-103 /arac/komut + sol -> isaret cevir
                hedef = _aci_to_steer(ortak_aci, max_steer_rad, ters_isaret=True)
                adim = float(P['max_steer_rate']) * dt
                self.steer += max(-adim, min(adim, hedef - self.steer))
                ctrl.steer = self.steer
                aci = -math.degrees(ortak_aci)
                v_hedef = float(ortak_hiz)
                if abs(v_hedef) <= 1e-3:
                    self.hiz_pid.sifirla()
                    self._ortak_geri = False
                    ctrl.throttle = 0.0
                    ctrl.brake = 1.0
                    ctrl.reverse = False
                    ctrl.hand_brake = hiz < 0.1
                    kaynak = 'ortak (dur)'
                else:
                    thr, brk, geri, self._ortak_geri = _yonlu_hiz_hesapla(
                        self.hiz_pid, v_hedef, hiz, dt, self._ortak_geri
                    )
                    ctrl.throttle = thr
                    ctrl.brake = brk
                    ctrl.reverse = geri
                    ctrl.hand_brake = False
                    kaynak = 'ortak (geri)' if geri else 'ortak (/arac/komut)'
        else:
            fren(1.0)
            kaynak = 'duruyor'
        self._durum_say += 1
        if self._durum_say % 4 == 0:            # ~5 Hz
            d = {'mod': mod, 'kaynak': kaynak, 'aci': round(float(aci), 2), 'hiz': round(hiz, 2),
                 'hedef_hiz': None if v_hedef is None else round(float(v_hedef), 2),
                 'kumanda': self.kumanda is not None, 'hata': self.son_hata}
            self.surus_durum_pub.publish(String(data=json.dumps(d, ensure_ascii=False)))
        self.vehicle.apply_control(ctrl)
        if P['rviz']:
            self._konum_yayinla(hiz)
        if self.sim_t - self._serit_gt_son_t >= 0.1 - 1e-6 or self.sim_t < self._serit_gt_son_t:
            self._serit_gt_son_t = self.sim_t
            self._serit_gt_yayinla(hiz)
        if self.gt_isiklar_pub is not None and (
            self.sim_t - self._gt_son_t >= 0.1 - 1e-6 or self.sim_t < self._gt_son_t
        ):
            self._gt_son_t = self.sim_t
            self._ideal_algi_yayinla()

        if P['follow_spectator']:
            t = self.vehicle.get_transform()
            f = t.get_forward_vector()
            st = carla.Transform(t.location - f * 7.0 + carla.Location(z=3.5),
                                 carla.Rotation(pitch=-15.0, yaw=t.rotation.yaw))
            self.world.get_spectator().set_transform(st)
            if P['hud']:
                self._hud(st, hiz)
        if P['sync']:
            self._tick()
            self.sim_t += dt

    # -------------------------------------------------------------- HUD
    def _hud(self, st, hiz):
        """Sim penceresinin (spectator) sağ üstüne durum yazısı. CARLA debug string'leri ekrana
        projekte edilen 3B noktalara çizilir: kameranın önünde, görüntünün sağ üstüne denk gelen
        noktalar seçilir (spectator FOV 90°, 16:9 pencere varsayımı). Her adımda yeniden çizilir."""
        P = self.P
        c = self.vehicle.get_control()
        mod = self.mod
        if mod == 'kumanda' and self.kumanda is not None:
            k = self.kumanda
            vites = {1: 'ILERI', 2: 'GERI'}.get(k.vites, 'BOS')
            durum = ('KUMANDA  kontak %s  vites %s' % ('ACIK' if k.kontak == 1 else 'KAPALI', vites),
                     carla.Color(80, 200, 255))
        elif mod == 'dur':
            durum = ('DUR  (panelden mod sec)', carla.Color(255, 160, 0))
        elif mod == 'klavye':
            durum = ('KLAVYE  W/S gaz-fren  A/D direksiyon  R geri  bosluk el freni', carla.Color(80, 200, 255))
        elif mod == 'kumanda':
            durum = ('KUMANDA bulunamadi -> fren', carla.Color(255, 160, 0))
        elif mod == 'ortak':
            if not _ORTAK_PID_MEVCUT or self.hiz_pid is None:
                durum = ('ORTAK  HATA (hiz_pid yok)', carla.Color(255, 60, 60))
            elif self.sim_t - self.ortak_cmd_t > float(P['ortak_cmd_timeout']):
                durum = ('ORTAK  /arac/komut YOK -> fren', carla.Color(255, 160, 0))
            else:
                durum = ('ORTAK  /arac/komut (hedef %.1f m/s)' % float(self.ortak_hiz), carla.Color(60, 255, 60))
        else:
            durum = ('DUR', carla.Color(255, 160, 0))
        satirlar = [
            ('MOD: ' + durum[0], durum[1]),
            ('HIZ: %.1f km/h  (%.2f m/s)%s' % (hiz * 3.6, hiz, '  R' if c.reverse else ''),
             carla.Color(255, 255, 255)),
            ('EL FRENI: ' + ('CEKILI' if c.hand_brake else 'INDIRILMIS'),
             carla.Color(255, 50, 50) if c.hand_brake else carla.Color(60, 255, 60)),
            ('GAZ %.2f  FREN %.2f  DIREKSIYON %+.2f' % (c.throttle, c.brake, c.steer), carla.Color(220, 220, 220)),
        ]
        F, R, U = st.get_forward_vector(), st.get_right_vector(), st.get_up_vector()
        d = 3.0
        yari_g = d * math.tan(math.radians(45.0))
        yari_y = yari_g * 9.0 / 16.0
        # Senkron mod: her tick tek kare çizilir -> CARLA varsayılanı (-1 = yalnız bir kare). dt*1.5 ömür
        # yazının iki tick kalmasına, kamera kayarken eski/yeni kopyanın üst üste binip kaymasına yol açıyordu.
        # Asenkron modda sunucu adımlar arasında çok kare çizdiğinden yazı bir sonraki çizime kadar yaşamalı.
        omur = -1.0 if P['sync'] else float(P['dt']) * 1.5
        for i, (yazi, renk) in enumerate(satirlar):
            loc = st.location + F * d + R * (yari_g * 0.42) + U * (yari_y * (0.88 - 0.075 * i))
            self.world.debug.draw_string(loc, yazi, draw_shadow=True, color=renk, life_time=omur)

    # -------------------------------------------------------------- kumanda
    def _kumanda_kontrol(self, dt):
        k = self.kumanda
        try:
            for m in k.guncelle():
                self.get_logger().info('[kumanda] ' + m)
        except OSError as e:
            self.get_logger().error('kumanda hatası: %s — fren aktif' % e, throttle_duration_sec=2.0)
        # direksiyon motoru (PWM 200 sağ / 70 sol): basılı tutuldukça döner, bırakınca düzleşir
        yon = {200: 1.0, 70: -1.0}.get(k.direksiyon_pwm, 0.0)
        tam = float(self.P['max_steer_deg'])
        if yon:
            self.steer = max(-1.0, min(1.0, self.steer + yon * float(self.P['steer_motor_deg_s']) / tam * dt))
        else:                                    # çubuk boşta -> merkeze dön
            adim = float(self.P['steer_merkez_deg_s']) / tam * dt
            self.steer = 0.0 if abs(self.steer) <= adim else self.steer - math.copysign(adim, self.steer)
        ctrl = carla.VehicleControl()
        ctrl.steer = self.steer
        surulebilir = k.kontak == 1 and k.vites in (1, 2)
        ctrl.reverse = k.vites == 2
        ctrl.throttle = (k.gaz_pedal / 120.0) * float(self.P['pedal_throttle_max']) if surulebilir else 0.0
        ctrl.brake = k.fren_per / 100.0 if k.fren_en else 0.0
        ctrl.hand_brake = bool(k.el_freni)
        if k.kontak == 0 and not k.el_freni:
            ctrl.brake = max(ctrl.brake, 0.3)        # kontak kapalı: araç kendiliğinden kaymasın
        d = k.durum()
        d['steer'] = round(self.steer, 2)
        m = String()
        m.data = json.dumps(d, ensure_ascii=False)
        self.durum_pub.publish(m)
        return ctrl

    # -------------------------------------------------------------- RViz
    def _rviz_statik(self):
        """base_link -> front_camera_link -> front_camera_optical (ön kamera varsa); şeritler (kalıcı)."""
        now = self.zaman_msg()
        if self.cam_tf is not None:
            bx, by, bz = self.base
            cx, cy, cz, pitch = self.cam_tf
            t1 = TransformStamped()
            t1.header.stamp, t1.header.frame_id, t1.child_frame_id = now, 'base_link', 'front_camera_link'
            t1.transform.translation.x, t1.transform.translation.y, t1.transform.translation.z = \
                cx - bx, -(cy - by), cz - bz
            q = quat_rpy(0.0, math.radians(-pitch), 0.0)            # CARLA pitch -8 (aşağı) -> ROS +8
            t1.transform.rotation.x, t1.transform.rotation.y, t1.transform.rotation.z, t1.transform.rotation.w = q
            t2 = TransformStamped()
            t2.header.stamp, t2.header.frame_id, t2.child_frame_id = now, 'front_camera_link', 'front_camera_optical'
            t2.transform.rotation.x, t2.transform.rotation.y = 0.5, -0.5   # bee1_sensorler optik ile aynı
            t2.transform.rotation.z, t2.transform.rotation.w = 0.5, -0.5
            self.tf_statik.sendTransform([t1, t2])

        ma = MarkerArray()
        renk = {carla.LaneType.Driving: (0.3, 0.3, 0.3), carla.LaneType.Sidewalk: (0.65, 0.65, 0.6)}
        wps = self.map.generate_waypoints(1.0)
        for i, (tip, rgb) in enumerate(renk.items()):
            m = Marker()
            m.header.frame_id, m.header.stamp = self.P['map_frame'], now
            m.ns, m.id, m.type, m.action = 'serit', i, Marker.LINE_LIST, Marker.ADD
            m.scale.x = 0.15
            m.color = ColorRGBA(r=rgb[0], g=rgb[1], b=rgb[2], a=1.0)
            m.pose.orientation.w = 1.0
            for w in wps:
                if w.lane_type != tip:
                    continue
                n = w.next(1.0)
                if not n or w.transform.location.distance(n[0].transform.location) > 3.0:
                    continue
                for l in (w.transform.location, n[0].transform.location):
                    m.points.append(Point(x=l.x, y=-l.y, z=l.z))
            ma.markers.append(m)
        self.harita_pub.publish(ma)

    def _konum_yayinla(self, hiz):
        """map -> base_link (CARLA sol el -> ROS sağ el: y ve yaw ters)."""
        t = self.vehicle.get_transform()
        bx, by, bz = self.base
        konum = t.transform(carla.Location(x=bx, y=by, z=bz))
        now = self.zaman_msg()
        q = quat_rpy(math.radians(t.rotation.roll), math.radians(-t.rotation.pitch), math.radians(-t.rotation.yaw))
        tf = TransformStamped()
        tf.header.stamp, tf.header.frame_id, tf.child_frame_id = now, self.P['map_frame'], 'base_link'
        tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z = \
            konum.x, -konum.y, konum.z
        tf.transform.rotation.x, tf.transform.rotation.y, tf.transform.rotation.z, tf.transform.rotation.w = q
        if self.P['publish_tf']:
            self.tf_pub.sendTransform(tf)
        o = Odometry()
        o.header.stamp, o.header.frame_id, o.child_frame_id = now, self.P['map_frame'], 'base_link'
        o.pose.pose.position.x, o.pose.pose.position.y, o.pose.pose.position.z = konum.x, -konum.y, konum.z
        o.pose.pose.orientation.x, o.pose.pose.orientation.y = q[0], q[1]
        o.pose.pose.orientation.z, o.pose.pose.orientation.w = q[2], q[3]
        o.twist.twist.linear.x = -hiz if self.vehicle.get_control().reverse else hiz
        self.odom_pub.publish(o)

    def _serit_gt_yayinla(self, hiz):
        """10 Hz'de 4 tekerin serit cizgilerine gore GT durumunu (/demetal/serit_gt) yayinlar."""
        try:
            zaman_s = self.sim_saat_s if self.P['sim_saati'] else self.sim_t
            d = serit_gt_olustur(
                self.map, self.vehicle, self.teker_yerel, zaman_s, hiz, carla.Location
            )
            self.serit_gt_pub.publish(String(data=json.dumps(d, ensure_ascii=False)))
        except _RCL_HATALARI:
            return
        except Exception as exc:
            self.get_logger().warn('serit_gt yayin hatasi: %s' % exc, throttle_duration_sec=5.0)

    def _ideal_algi_yayinla(self):
        """CARLA dunyasindan 50 m icindeki ideal algi (vision_msgs/Detection3DArray, base_link) yayinlar."""
        if self.gt_isiklar_pub is None:
            return
        try:
            isiklar, levhalar, engeller = gt_mesajlari_olustur(
                self.world, self.vehicle, self.base, self.zaman_msg(), max_mesafe_m=50.0
            )
            self.gt_isiklar_pub.publish(isiklar)
            self.gt_levhalar_pub.publish(levhalar)
            self.gt_engeller_pub.publish(engeller)
        except _RCL_HATALARI:
            return
        except Exception as exc:
            self.get_logger().warn('ideal_algi yayin hatasi: %s' % exc, throttle_duration_sec=5.0)

    def _engelleri_yayinla(self):
        """Araç kutusu (base_link) + panelin koyduğu engeller (role_name=panel_engel)."""
        now = self.zaman_msg()
        ma = MarkerArray()
        sil = Marker()
        sil.action = Marker.DELETEALL
        ma.markers.append(sil)
        bb, (bx, by, bz) = self.vehicle.bounding_box, self.base
        m = Marker()
        m.header.frame_id, m.header.stamp = 'base_link', now
        m.ns, m.id, m.type = 'arac', 0, Marker.CUBE
        m.pose.position.x, m.pose.position.y, m.pose.position.z = \
            bb.location.x - bx, -(bb.location.y - by), bb.location.z - bz
        m.pose.orientation.w = 1.0
        m.scale.x, m.scale.y, m.scale.z = 2 * bb.extent.x, 2 * bb.extent.y, 2 * bb.extent.z
        m.color = ColorRGBA(r=0.9, g=0.15, b=0.15, a=0.6)
        ma.markers.append(m)
        try:
            aktorler = [a for a in self.world.get_actors()
                        if a.attributes.get('role_name') in ('panel_engel', 'test_engel')]
        except Exception:
            aktorler = []
        for i, a in enumerate(aktorler):
            t, bb = a.get_transform(), a.bounding_box
            m = Marker()
            m.header.frame_id, m.header.stamp = self.P['map_frame'], now
            m.ns, m.id, m.type = 'engel', i, Marker.CUBE
            m.pose.position.x, m.pose.position.y = t.location.x, -t.location.y
            m.scale.x, m.scale.y = max(2 * bb.extent.x, 0.3), max(2 * bb.extent.y, 0.3)
            m.scale.z = max(2 * bb.extent.z, 0.3)
            m.pose.position.z = t.location.z + m.scale.z / 2.0
            q = quat_rpy(0.0, 0.0, math.radians(-t.rotation.yaw))
            m.pose.orientation.x, m.pose.orientation.y, m.pose.orientation.z, m.pose.orientation.w = q
            rgb = {'vehicle': (0.2, 0.5, 1.0), 'walker': (0.9, 0.2, 0.8)}.get(a.type_id.split('.')[0], (1.0, 0.55, 0.0))
            m.color = ColorRGBA(r=rgb[0], g=rgb[1], b=rgb[2], a=0.9)
            ma.markers.append(m)
        self.engel_pub.publish(ma)

    # ------------------------------------------------------- kokpit (calisma aninda mod)
    def _mod_yayinla(self):
        self.mod_pub.publish(String(data=self.mod))

    def on_mod_istek(self, msg):
        istek = msg.data.strip()
        mod, uyari = mod_coz(istek, self._eski_mod_uyarildi)
        if uyari:
            self.get_logger().warn(uyari)
        if mod is None:
            self.get_logger().warn('bilinmeyen mod istegi: %s' % istek)
            return
        if mod == 'ortak' and (not _ORTAK_PID_MEVCUT or self.hiz_pid is None):
            self.son_hata = "mergen_kontrol.hiz_pid import edilemedi; 'ortak' modu reddedildi"
            self.get_logger().error(self.son_hata)
            return
        if mod == self.mod:
            # Ayni mod tekrar istendi (davranis agaci 1 Hz tazeler): hicbir sey sifirlama.
            return
        self.son_hata = ''
        if mod == 'kumanda':
            try:
                self._kumanda_ac()
            except Exception as e:
                self.son_hata = 'Oyun kumandası bulunamadı: %s' % e
                self.get_logger().error(self.son_hata)
                mod = 'dur'
        if self.hiz_pid is not None:
            self.hiz_pid.sifirla()
        self.ortak_cmd_t = -1e9
        self.mod = mod
        self._mod_yayinla()
        self.get_logger().info('SURUS MODU: %s' % mod.upper())

    def _kumanda_ac(self):
        if self.kumanda is not None:
            return
        from .beemobs_kumanda import BeemobsKumanda
        self.kumanda = BeemobsKumanda(self.P['joy_dev'])
        self.get_logger().info(
            'KUMANDA modu: %s (%s). START: kontak | X/1: vites ileri | A/2: geri | B/3: el freni indir | '
            'Y/4: el freni çek | sol çubuk: direksiyon | sağ çubuk: yukarı gaz, aşağı fren | SELECT: stop'
            % (self.kumanda.js.ad, 'DirectInput -> XInput çevirili' if self.kumanda.js.dinput else 'XInput'))

    def on_klavye(self, msg):
        d = list(msg.data) + [0.0] * 5
        self.klavye = tuple(float(x) for x in d[:5])
        self.klavye_t = time.time()

    def on_sifirla(self, _msg):
        self.mod = 'dur'
        self.vehicle.set_target_velocity(carla.Vector3D())
        self.vehicle.set_target_angular_velocity(carla.Vector3D())
        self.vehicle.set_transform(self.spawn_tf)
        self.steer = 0.0
        self._ortak_geri = False
        if self.hiz_pid is not None:
            self.hiz_pid.sifirla()
        self.ortak_cmd_t = -1e9
        self._mod_yayinla()
        self.get_logger().info('Arac baslangica alindi, mod DUR')

    def temizle(self):
        # Ctrl-C hem 'ros2 launch'a hem bu surece gider; launch bir tane daha iletir. Ikinci sinyal
        # asagidaki destroy()'u yarida kesip araci dunyada birakiyordu (06.12.2026) -> temizlikte yok say.
        try:
            signal.signal(signal.SIGINT, signal.SIG_IGN)
        except ValueError:
            pass
        self._kapatiliyor = True
        if self.sensorler is not None:
            self.sensorler._kapatiliyor = True
        log = self.get_logger()
        t_toplam = time.monotonic()
        log.info('temizle basladi')

        if self.kumanda is not None:
            t0 = time.monotonic()
            try:
                self.kumanda.close()
            except Exception:
                pass
            log.info('temizle [kumanda]: %.3f s' % (time.monotonic() - t0))

        if hasattr(self, 'camera') and self.camera is not None:
            t0 = time.monotonic()
            try:
                self.camera.stop()
            except Exception:
                pass
            log.info('temizle [on kamera stop]: %.3f s' % (time.monotonic() - t0))

        t0 = time.monotonic()
        if self.eski_ayar is not None:  # senkron modu geri al, yoksa sim donuk kalır
            try:
                self.eski_ayar.synchronous_mode = False
                self.eski_ayar.fixed_delta_seconds = None
                self.world.apply_settings(self.eski_ayar)
                log.info('temizle [senkron kapatma]: %.3f s' % (time.monotonic() - t0))
            except Exception as e:
                log.warn('temizle [senkron kapatma] hata (%.3f s): %s' % (time.monotonic() - t0, e))
        else:
            log.info('temizle [senkron kapatma]: atlandi (eski_ayar yok, %.3f s)' % (time.monotonic() - t0))

        t0 = time.monotonic()
        if self.sensorler is not None:           # senkron mod kapandıktan SONRA (yoksa destroy takılır)
            try:
                self.sensorler.temizle()
            except Exception as e:
                log.warn('temizle [sensor temizle] hata (%.3f s): %s' % (time.monotonic() - t0, e))
            self.sensorler = None
            log.info('temizle [sensor temizle]: %.3f s' % (time.monotonic() - t0))
        else:
            log.info('temizle [sensor temizle]: atlandi (sensor yok, %.3f s)' % (time.monotonic() - t0))

        t0 = time.monotonic()
        aktor_sayisi = len(self.actors)
        for a in reversed(self.actors):
            t_a = time.monotonic()
            try:
                a_id = getattr(a, 'id', '?')
                a_tip = getattr(a, 'type_id', '?')
                a.destroy()
                log.info('temizle [actor destroy %s id=%s]: %.3f s' % (a_tip, a_id, time.monotonic() - t_a))
            except Exception as e:
                log.warn('temizle [actor destroy] hata (%.3f s): %s' % (time.monotonic() - t_a, e))
        self.actors = []
        log.info('temizle [actor destroy toplam (%d aktor)]: %.3f s' % (aktor_sayisi, time.monotonic() - t0))
        log.info('temizle bitti [toplam]: %.3f s' % (time.monotonic() - t_toplam))


def main(args=None):
    rclpy.init(args=args)
    node = CarlaBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.temizle()
        node.destroy_node()
        # [Demetal-YZT, Humble] Humble'da Ctrl-C gelince rclpy baglami KENDISI kapatir (Foxy kapatmazdi);
        # ikinci shutdown "rcl_shutdown already called" hatasi verir.
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
