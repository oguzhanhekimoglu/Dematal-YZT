#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Beemobs Bee1'in gerçek sensör takımı (CARLA 0.9.15 -> ROS2).

Kaynaklar (Drive "TALOS" klasörü, gerçek araç):
  * extrinsic.txt        : Genel Bilgilendirme s.5 sensör tablosu -> base_link konumları
  * topic.txt / arac_testi/2026-07-30_181316 (rosparam_dump, topic_list_v): topic adları,
                           mesaj tipleri, sürücü parametreleri (ZED HD720 /2 @15 Hz,
                           VLP-16 600 rpm 0.4-130 m, xsens frame_id=xsens_imu)
  * 22 temmuz ZED kaydı (kamera_0.bag): camera_info K (fx=fy=261.62, 640x360) ve
                           tf_static (camera_center pitch 2.87° aşağı, sol/sağ -0.01/±0.06)
  * ukf-gebze/ukf_gebze.yaml: datum (gebze haritasının geoReference'ı ile AYNI),
                           yaw_offset_deg=1.0
Gazebo karşılığı: ~/ws/talos-ws/src/talos_arac_sim (bee1.urdf, xsens_mti680_sim.py).

base_link = ARKA AKS MERKEZİ, ZEMİN; x ileri, y sola, z yukarı (REP-103). CARLA aracının
kendi orijini farklı olduğu için arka aks ve zemin, aracın fizik tekerlek konumlarından
çalışma anında bulunur.

Yayınlanan topic'ler (gerçek araçtaki adlar):
  ZED2   /zed2/zed_node/{rgb,left,right}/image_rect_color (+/compressed, +camera_info, +image_rect_gray)
         /zed2/zed_node/depth/depth_registered (32FC1, m) + depth/camera_info
         /zed2/zed_node/point_cloud/cloud_registered (XYZRGB, zed2_left_camera_frame)
         /zed2/zed_node/imu/data, imu/data_raw
  VLP-16 /velodyne_points (x,y,z,intensity,ring,time), /scan
  Xsens  /imu/data, /imu/acceleration, /imu/angular_velocity, /imu/mag, /imu/dq, /imu/dv,
         /imu/time_ref, /filter/quaternion, /filter/free_acceleration, /filter/twist,
         /filter/velocity, /filter/positionlla (x=lat y=lon z=alt), /gnss, /pressure, /temperature
  TF     /tf_static: base_link -> velodyne, xsens_imu, zed2_* zinciri

Bilinen farklar (sim sınırları):
  * Sensörler sim adımından hızlı olamaz: senkron dt=0.05 -> IMU/positionlla en çok 20 Hz
    (gerçek 100/200 Hz). Kamera 15 Hz, lidar 10 Hz tam tur olarak birleştirilir.
  * CARLA kamerasının ana noktası tam ortadadır (cx=320, cy=180); gerçek ZED 326.4/178.6.
    camera_info sim kameranın GERÇEK K'sini taşır.
  * Manyetometre, basınç, sıcaklık sentetiktir. Montaj açıları dokümanda yok (sıfır);
    yalnız ZED pitch'i kayıttaki tf_static'ten alındı.
"""
import math
import random
import threading
import time

import carla
import cv2
import numpy as np
import rclpy
from builtin_interfaces.msg import Time
from geometry_msgs.msg import (QuaternionStamped, TransformStamped, TwistWithCovarianceStamped,
                               Vector3Stamped)
from rclpy.exceptions import InvalidHandle
from rclpy.impl.implementation_singleton import rclpy_implementation as _rclpy
from sensor_msgs.msg import (CameraInfo, CompressedImage, FluidPressure, Image, Imu, LaserScan,
                             NavSatFix, NavSatStatus, PointCloud2, PointField, Temperature,
                             TimeReference)

_RCL_HATALARI = tuple(e for e in (getattr(_rclpy, 'RCLError', None), InvalidHandle) if e is not None)

G = 9.80665

# --- base_link'e göre konumlar (m), extrinsic.txt Bölüm 4 + kayıttaki tf_static ---------
LIDAR_XYZ = (2.037, 0.0, 0.887)
XSENS_XYZ = (0.420, 0.0, 1.657)                 # dokümanda tek nokta "GPS/IMU"
ZED_BASE_XYZ = (2.075, 0.0, 0.937)              # zed2_base_link
ZED_CENTER_OFS = (0.0, 0.0, 0.015)              # zed2_base_link -> zed2_camera_center
ZED_CENTER_PITCH_DEG = 2.865                    # tf_static q=(0,0.025,0,0.9997): aşağı bakış
ZED_GOZ_OFS = (-0.010, 0.060, 0.0)              # center -> left (sağda y=-0.06)
ZED_IMU_OFS = (-0.002, -0.0231, 0.0002)         # left_camera_frame -> zed2_imu_link
ZED_BASELINE = 0.12

# --- gerçek kayıttaki ZED rgb/camera_info (640x360) ----------------------------------------
ZED_W, ZED_H = 640, 360
ZED_FX = 261.6205139160156
ZED_FOV_DEG = math.degrees(2.0 * math.atan(ZED_W / (2.0 * ZED_FX)))   # 101.46°


# ============================================================================ yardımcılar
def q_rpy(roll, pitch, yaw):
    """ROS (sağ el) roll/pitch/yaw [rad] -> (x, y, z, w)."""
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy)


def q_carp(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (aw * bx + ax * bw + ay * bz - az * by, aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw, aw * bw - ax * bx - ay * by - az * bz)


def rot_rpy(roll, pitch, yaw):
    """Gövde -> dünya dönüş matrisi (ROS ZYX)."""
    cr, sr, cp, sp, cy, sy = (math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch),
                              math.cos(yaw), math.sin(yaw))
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def carla_rpy(rot):
    """CARLA Rotation (derece, sol el) -> ROS roll/pitch/yaw (rad). carla-ros-bridge ile aynı."""
    return math.radians(rot.roll), -math.radians(rot.pitch), -math.radians(rot.yaw)


def stamp_msg(t):
    s = Time()
    s.sec = int(t)
    s.nanosec = int(round((t - int(t)) * 1e9)) % 1000000000
    return s


def _alanlar(spec):
    alanlar, ofs = [], 0
    boy = {PointField.FLOAT32: 4, PointField.UINT16: 2, PointField.UINT32: 4}
    for ad, tip in spec:
        alanlar.append(PointField(name=ad, offset=ofs, datatype=tip, count=1))
        ofs += boy[tip]
    return alanlar, ofs


VELODYNE_ALANLAR = _alanlar([('x', PointField.FLOAT32), ('y', PointField.FLOAT32),
                             ('z', PointField.FLOAT32), ('intensity', PointField.FLOAT32),
                             ('ring', PointField.UINT16), ('time', PointField.FLOAT32)])
VELODYNE_DT = np.dtype({'names': ['x', 'y', 'z', 'intensity', 'ring', 'time'],
                        'formats': ['<f4', '<f4', '<f4', '<f4', '<u2', '<f4'],
                        'offsets': [0, 4, 8, 12, 16, 18], 'itemsize': VELODYNE_ALANLAR[1]})
XYZRGB_ALANLAR = _alanlar([('x', PointField.FLOAT32), ('y', PointField.FLOAT32),
                           ('z', PointField.FLOAT32), ('rgb', PointField.FLOAT32)])


def bulut_msg(header, dizi, alanlar):
    m = PointCloud2()
    m.header = header
    m.height, m.width = 1, int(len(dizi))
    m.fields, m.point_step = alanlar[0], alanlar[1]
    m.row_step = m.point_step * m.width
    m.is_bigendian, m.is_dense = False, True
    m.data = dizi.tobytes()
    return m


# ============================================================================ ana sınıf
class Bee1Sensorler:
    """carla_bridge düğümüne bağlanır: sensörleri araca takar, ROS2 topic'lerine basar."""

    def __init__(self, node, world, vehicle, P, sol_goz_cb=None):
        self.node, self.world, self.vehicle, self.P = node, world, vehicle, P
        self.sol_goz_cb = sol_goz_cb          # şerit takibine ZED sol gözünü vermek için
        self.log = node.get_logger()
        self._kapatiliyor = False
        self.actors = []
        self.lock = threading.Lock()
        self.stamp_cache = {}                 # frame -> duvar zamanı (aynı karenin tüm sensörleri)
        self.harita = world.get_map()
        self._base_link_bul()
        self._yayincilar()
        self._tf_static()
        self.lidar_buf, self.lidar_t0 = [], None
        self.son_gnss = None                  # (lat, lon, alt)
        self.gnss_son_t = -1e9
        self.son_imu_t = None
        self.zed_depth = {}                   # frame -> derinlik (m) dizisi
        self.zed_rgb = {}                     # frame -> (bgr, header)
        try:
            self._sensorleri_tak()
        except Exception:
            self.temizle()                    # yarım takılan sensörler sızmasın
            raise

    # ---------------------------------------------------------------- geometri
    def _base_link_bul(self):
        """Arka aks merkezi + zemin, CARLA araç orijinine göre (CARLA ekseni, m)."""
        M = np.array(self.vehicle.get_transform().get_inverse_matrix())
        tek = []
        for w in self.vehicle.get_physics_control().wheels:
            p = M @ np.array([w.position.x / 100.0, w.position.y / 100.0, w.position.z / 100.0, 1.0])
            tek.append((p[0], p[1], p[2], w.radius / 100.0))
        tek.sort(key=lambda t: t[0])
        arka, on = tek[:2], tek[2:]
        ax = sum(t[0] for t in arka) / 2.0
        ay = sum(t[1] for t in arka) / 2.0
        az = sum(t[2] - t[3] for t in arka) / 2.0           # tekerlek merkezi - yarıçap = zemin
        self.base = (ax, ay, az)
        dingil = sum(t[0] for t in on) / 2.0 - ax
        self.log.info('Bee1 base_link (CARLA araç çerçevesi): x=%.3f y=%.3f z=%.3f, dingil %.3f m '
                      '(gerçek 1.860)' % (ax, ay, az, dingil))

    def _tf(self, xyz_ros, pitch_ros_deg=0.0):
        """base_link (ROS) konumu -> araca bağlı CARLA Transform."""
        bx, by, bz = self.base
        return carla.Transform(carla.Location(x=bx + xyz_ros[0], y=by - xyz_ros[1], z=bz + xyz_ros[2]),
                               carla.Rotation(pitch=-pitch_ros_deg))

    def _zed_noktalari(self):
        """ZED alt çerçevelerinin base_link konumları (pitch'li camera_center üzerinden)."""
        pc = math.radians(ZED_CENTER_PITCH_DEG)
        R = rot_rpy(0.0, pc, 0.0)
        merkez = np.add(ZED_BASE_XYZ, ZED_CENTER_OFS)
        sol = merkez + R @ np.array(ZED_GOZ_OFS)
        sag = merkez + R @ np.array([ZED_GOZ_OFS[0], -ZED_GOZ_OFS[1], ZED_GOZ_OFS[2]])
        imu = sol + R @ np.array(ZED_IMU_OFS)
        return sol, sag, imu

    # ---------------------------------------------------------------- ROS
    def _yayincilar(self):
        n = self.node
        Z = '/zed2/zed_node'
        self.pub = {}

        def p(ad, tip, topic, q=5):
            self.pub[ad] = n.create_publisher(tip, topic, q)

        for goz in ('rgb', 'left', 'right'):
            p(goz + '_img', Image, '%s/%s/image_rect_color' % (Z, goz))
            p(goz + '_jpg', CompressedImage, '%s/%s/image_rect_color/compressed' % (Z, goz))
            p(goz + '_gray', Image, '%s/%s/image_rect_gray' % (Z, goz))
            p(goz + '_info', CameraInfo, '%s/%s/camera_info' % (Z, goz))
        p('depth', Image, Z + '/depth/depth_registered')
        p('depth_info', CameraInfo, Z + '/depth/camera_info')
        p('cloud', PointCloud2, Z + '/point_cloud/cloud_registered', 2)
        p('zimu', Imu, Z + '/imu/data', 50)
        p('zimu_raw', Imu, Z + '/imu/data_raw', 50)
        p('velodyne', PointCloud2, '/velodyne_points', 2)
        p('scan', LaserScan, '/scan')
        p('imu', Imu, '/imu/data', 50)
        p('acc', Vector3Stamped, '/imu/acceleration', 50)
        p('gyr', Vector3Stamped, '/imu/angular_velocity', 50)
        p('mag', Vector3Stamped, '/imu/mag', 50)
        p('dq', QuaternionStamped, '/imu/dq', 50)
        p('dv', Vector3Stamped, '/imu/dv', 50)
        p('tref', TimeReference, '/imu/time_ref', 50)
        p('fq', QuaternionStamped, '/filter/quaternion', 50)
        p('ffree', Vector3Stamped, '/filter/free_acceleration', 50)
        p('ftwist', TwistWithCovarianceStamped, '/filter/twist', 50)
        p('fvel', Vector3Stamped, '/filter/velocity', 50)
        p('flla', Vector3Stamped, '/filter/positionlla', 50)
        p('gnss', NavSatFix, '/gnss', 10)
        p('pres', FluidPressure, '/pressure', 10)
        p('temp', Temperature, '/temperature', 10)

    def _ister(self, *adlar):
        if self._kapatiliyor or not rclpy.ok():
            return False
        try:
            return any(self.pub[a].get_subscription_count() > 0 for a in adlar)
        except _RCL_HATALARI:
            return False

    def _yayinla(self, ad, msg):
        if self._kapatiliyor or not rclpy.ok():
            return
        try:
            self.pub[ad].publish(msg)
        except _RCL_HATALARI:
            return

    def _tf_static(self):
        import tf2_ros
        self.tf_yayinci = tf2_ros.StaticTransformBroadcaster(self.node)
        pc = math.radians(ZED_CENTER_PITCH_DEG)
        optik = (0.5, -0.5, 0.5, -0.5)                # kayıttaki left/right -> optical
        L = [('base_link', 'velodyne', LIDAR_XYZ, (0, 0, 0, 1)),
             ('base_link', 'xsens_imu', XSENS_XYZ, (0, 0, 0, 1)),
             ('base_link', 'zed2_base_link', ZED_BASE_XYZ, (0, 0, 0, 1)),
             ('zed2_base_link', 'zed2_camera_center', ZED_CENTER_OFS, q_rpy(0, pc, 0)),
             ('zed2_camera_center', 'zed2_left_camera_frame', ZED_GOZ_OFS, (0, 0, 0, 1)),
             ('zed2_camera_center', 'zed2_right_camera_frame',
              (ZED_GOZ_OFS[0], -ZED_GOZ_OFS[1], ZED_GOZ_OFS[2]), (0, 0, 0, 1)),
             ('zed2_left_camera_frame', 'zed2_left_camera_optical_frame', (0, 0, 0), optik),
             ('zed2_right_camera_frame', 'zed2_right_camera_optical_frame', (0, 0, 0), optik),
             ('zed2_left_camera_frame', 'zed2_imu_link', ZED_IMU_OFS, (0, 0, 0, 1)),
             ('zed2_camera_center', 'zed2_baro_link', (0, 0, 0), (0, 0, 0, 1)),
             ('zed2_camera_center', 'zed2_mag_link', (0, 0, 0), (0, 0, 0, 1)),
             ('zed2_left_camera_frame', 'zed2_temp_left_link', (0, 0, 0), (0, 0, 0, 1)),
             ('zed2_right_camera_frame', 'zed2_temp_right_link', (0, 0, 0), (0, 0, 0, 1))]
        now = self.node.zaman_msg()
        out = []
        for ana, cocuk, t, q in L:
            m = TransformStamped()
            m.header.stamp, m.header.frame_id, m.child_frame_id = now, ana, cocuk
            (m.transform.translation.x, m.transform.translation.y,
             m.transform.translation.z) = (float(v) for v in t)
            (m.transform.rotation.x, m.transform.rotation.y, m.transform.rotation.z,
             m.transform.rotation.w) = (float(v) for v in q)
            out.append(m)
        self.tf_yayinci.sendTransform(out)

    def _header(self, frame, frame_id):
        """Aynı sim karesinin tüm sensörleri aynı zaman damgasını taşır (sim saati; sim_saati:=false ise duvar)."""
        with self.lock:
            t = self.stamp_cache.get(frame)
            if t is None:
                t = self.node.kare_zamani(frame)    # [Demetal-YZT] sim saati (eskiden duvar saati)
                self.stamp_cache[frame] = t
                if len(self.stamp_cache) > 64:
                    for k in sorted(self.stamp_cache)[:32]:
                        del self.stamp_cache[k]
        from std_msgs.msg import Header
        h = Header()
        h.stamp, h.frame_id = stamp_msg(t), frame_id
        return h

    # ---------------------------------------------------------------- sensörler
    def _tick_sn(self, hz):
        """Senkron modda dt'nin katına yuvarlanmış sensor_tick (sim adımından hızlı olamaz)."""
        dt = float(self.P['dt']) if self.P['sync'] else 0.0
        t = 1.0 / float(hz)
        return max(t, dt) if dt > 0 else t

    def _tak(self, bp, tf, cb):
        a = self.world.spawn_actor(bp, tf, attach_to=self.vehicle)
        self.actors.append(a)

        def korumali(veri):
            # [Demetal-YZT, Humble] Ctrl-C'de rclpy baglami hemen kapanir (Foxy'de acik kalirdi); CARLA sensor
            # is parcaciklari birkac veri daha getirir -> "publisher's context is invalid". Kapandiysa birak.
            if self._kapatiliyor or not rclpy.ok():
                return
            try:
                cb(veri)
            except _RCL_HATALARI:
                return
        a.listen(korumali)
        return a

    def _kamera_bp(self, tur, hz):
        bp = self.world.get_blueprint_library().find(tur)
        bp.set_attribute('image_size_x', str(ZED_W))
        bp.set_attribute('image_size_y', str(ZED_H))
        bp.set_attribute('fov', '%.4f' % ZED_FOV_DEG)
        bp.set_attribute('sensor_tick', str(self._tick_sn(hz)))
        if tur == 'sensor.camera.rgb' and self.P['exposure']:
            for k, v in (('exposure_mode', 'histogram'), ('exposure_min_bright', '11.6'),
                         ('exposure_max_bright', '11.6'), ('temp', '5200')):
                if bp.has_attribute(k):
                    bp.set_attribute(k, v)
        return bp

    def _sensorleri_tak(self):
        P = self.P
        bpl = self.world.get_blueprint_library()
        sol, sag, zimu = self._zed_noktalari()
        zhz = float(P['zed_hz'])

        # ZED2: sol göz (= rgb), sağ göz, derinlik (sola kayıtlı)
        self.cam_sol = self._tak(self._kamera_bp('sensor.camera.rgb', zhz),
                                 self._tf(sol, ZED_CENTER_PITCH_DEG), lambda im: self._on_zed(im, 'left'))
        self._tak(self._kamera_bp('sensor.camera.rgb', zhz),
                  self._tf(sag, ZED_CENTER_PITCH_DEG), lambda im: self._on_zed(im, 'right'))
        if P['zed_depth']:
            self._tak(self._kamera_bp('sensor.camera.depth', zhz),
                      self._tf(sol, ZED_CENTER_PITCH_DEG), self._on_depth)
        fx = ZED_W / (2.0 * math.tan(math.radians(ZED_FOV_DEG) / 2.0))
        self.K = (fx, ZED_W / 2.0, ZED_H / 2.0)

        # ZED IMU
        b = bpl.find('sensor.other.imu')
        b.set_attribute('sensor_tick', str(self._tick_sn(200.0)))
        for k, v in (('noise_accel_stddev_x', '0.01'), ('noise_accel_stddev_y', '0.01'),
                     ('noise_accel_stddev_z', '0.01'), ('noise_gyro_stddev_x', '0.001'),
                     ('noise_gyro_stddev_y', '0.001'), ('noise_gyro_stddev_z', '0.001')):
            b.set_attribute(k, v)
        self._tak(b, self._tf(zimu, ZED_CENTER_PITCH_DEG), self._on_zed_imu)

        # Velodyne VLP-16: 16 kanal ±15°, 600 rpm (10 Hz), 0.2° azimut -> 1800 x 16 x 10 nokta/sn
        b = bpl.find('sensor.lidar.ray_cast')
        for k, v in (('channels', '16'), ('upper_fov', '15.0'), ('lower_fov', '-15.0'),
                     ('range', str(float(P['lidar_range']))), ('rotation_frequency', '10.0'),
                     ('points_per_second', str(1800 * 16 * 10)), ('horizontal_fov', '360.0'),
                     ('noise_stddev', '0.01'), ('dropoff_general_rate', '0.0'),
                     ('dropoff_intensity_limit', '1.0'), ('dropoff_zero_intensity', '0.0'),
                     ('sensor_tick', '0.0')):
            if b.has_attribute(k):
                b.set_attribute(k, v)
        self._tak(b, self._tf(LIDAR_XYZ), self._on_lidar)

        # Xsens MTi-680: IMU + GNSS aynı noktada
        b = bpl.find('sensor.other.imu')
        b.set_attribute('sensor_tick', str(self._tick_sn(100.0)))
        for k, v in (('noise_accel_stddev_x', '0.002'), ('noise_accel_stddev_y', '0.002'),
                     ('noise_accel_stddev_z', '0.002'), ('noise_gyro_stddev_x', '0.0003'),
                     ('noise_gyro_stddev_y', '0.0003'), ('noise_gyro_stddev_z', '0.0003')):
            b.set_attribute(k, v)
        self._tak(b, self._tf(XSENS_XYZ), self._on_xsens_imu)
        b = bpl.find('sensor.other.gnss')
        b.set_attribute('sensor_tick', '0.0')        # gürültüyü burada metre cinsinden ekliyoruz
        self._tak(b, self._tf(XSENS_XYZ), self._on_gnss)

        self.log.info('Bee1 sensörleri takıldı: ZED2 (640x360 FOV %.2f° %.0f Hz%s), ZED IMU, '
                      'VLP-16, Xsens IMU+GNSS. Konumlar extrinsic.txt / tf_static kaydından.'
                      % (ZED_FOV_DEG, zhz, ' +derinlik' if P['zed_depth'] else ''))

    # ---------------------------------------------------------------- kamera
    def _info(self, header, sag=False):
        fx, cx, cy = self.K
        m = CameraInfo()
        m.header = header
        m.width, m.height = ZED_W, ZED_H
        m.distortion_model = 'plumb_bob'
        m.d = [0.0] * 5
        m.k = [fx, 0.0, cx, 0.0, fx, cy, 0.0, 0.0, 1.0]
        m.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        m.p = [fx, 0.0, cx, -fx * ZED_BASELINE if sag else 0.0, 0.0, fx, cy, 0.0, 0.0, 0.0, 1.0, 0.0]
        return m

    def _goruntu_yayinla(self, goz, bgr, header):
        if self._kapatiliyor or not rclpy.ok():
            return
        if self._ister(goz + '_img'):
            m = Image()
            m.header, m.height, m.width = header, ZED_H, ZED_W
            m.encoding, m.is_bigendian, m.step = 'bgr8', 0, ZED_W * 3
            m.data = bgr.tobytes()
            self._yayinla(goz + '_img', m)
        if self._ister(goz + '_jpg'):
            ok, jpg = cv2.imencode('.jpg', bgr, [cv2.IMWRITE_JPEG_QUALITY, 80])  # zed: jpeg_quality 80
            if ok:
                m = CompressedImage()
                m.header, m.format, m.data = header, 'jpeg', jpg.tobytes()
                self._yayinla(goz + '_jpg', m)
        if self._ister(goz + '_gray'):
            m = Image()
            m.header, m.height, m.width = header, ZED_H, ZED_W
            m.encoding, m.is_bigendian, m.step = 'mono8', 0, ZED_W
            m.data = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY).tobytes()
            self._yayinla(goz + '_gray', m)
        self._yayinla(goz + '_info', self._info(header, sag=(goz == 'right')))

    def _on_zed(self, im, goz):
        if self._kapatiliyor or not rclpy.ok():
            return
        if goz == 'left' and self.sol_goz_cb is not None:
            self.sol_goz_cb(im)
        bgr =np.frombuffer(im.raw_data, dtype=np.uint8).reshape((im.height, im.width, 4))[:, :, :3]
        bgr = np.ascontiguousarray(bgr)
        frame_id = 'zed2_%s_camera_optical_frame' % goz
        h = self._header(im.frame, frame_id)
        self._goruntu_yayinla(goz, bgr, h)
        if goz == 'left':
            self._goruntu_yayinla('rgb', bgr, h)          # zed_wrapper: rgb = sol göz
            with self.lock:
                self.zed_rgb[im.frame] = (bgr, h)
                d = self.zed_depth.pop(im.frame, None)
                self._eskileri_at(self.zed_rgb)
            if d is not None:
                self._bulut(bgr, d, h)

    def _on_depth(self, im):
        if self._kapatiliyor or not rclpy.ok() or not self._ister('depth', 'cloud'):
            return
        a = np.frombuffer(im.raw_data, dtype=np.uint8).reshape((im.height, im.width, 4)).astype(np.float32)
        # CARLA: (R + G*256 + B*256^2) / (256^3-1) * 1000 m ; BGRA sırası
        d = (a[:, :, 2] + a[:, :, 1] * 256.0 + a[:, :, 0] * 65536.0) / 16777215.0 * 1000.0
        d[(d < 0.3) | (d > float(self.P['zed_max_depth']))] = np.nan       # zed min/max_depth
        h = self._header(im.frame, 'zed2_left_camera_optical_frame')
        if self._ister('depth'):
            m = Image()
            m.header, m.height, m.width = h, im.height, im.width
            m.encoding, m.is_bigendian, m.step = '32FC1', 0, im.width * 4
            m.data = d.astype(np.float32).tobytes()
            self._yayinla('depth', m)
            self._yayinla('depth_info', self._info(h))
        if self._ister('cloud'):
            with self.lock:
                rgb = self.zed_rgb.pop(im.frame, None)
                if rgb is None:
                    self.zed_depth[im.frame] = d
                    self._eskileri_at(self.zed_depth)
            if rgb is not None:
                self._bulut(rgb[0], d, rgb[1])

    @staticmethod
    def _eskileri_at(s):
        while len(s) > 4:
            del s[min(s)]

    def _bulut(self, bgr, d, h):
        if not self._ister('cloud'):
            return
        fx, cx, cy = self.K
        v, u = np.indices(d.shape, dtype=np.float32)
        ok = np.isfinite(d)
        z = d[ok]                                         # optik z = ileri
        xo, yo = (u[ok] - cx) * z / fx, (v[ok] - cy) * z / fx
        n = len(z)
        out = np.empty(n, dtype=[('x', '<f4'), ('y', '<f4'), ('z', '<f4'), ('rgb', '<f4')])
        out['x'], out['y'], out['z'] = z, -xo, -yo        # zed2_left_camera_frame: x ileri, y sol
        c = bgr[ok].astype(np.uint32)
        out['rgb'] = ((c[:, 2] << 16) | (c[:, 1] << 8) | c[:, 0]).view(np.float32)
        h2 = type(h)()
        h2.stamp, h2.frame_id = h.stamp, 'zed2_left_camera_frame'
        self._yayinla('cloud', bulut_msg(h2, out, XYZRGB_ALANLAR))

    # ---------------------------------------------------------------- IMU
    @staticmethod
    def _imu_ros(m):
        """CARLA IMU ölçümü -> ROS gövde ekseni (ivme, açısal hız)."""
        a = (m.accelerometer.x, -m.accelerometer.y, m.accelerometer.z)
        w = (-m.gyroscope.x, m.gyroscope.y, -m.gyroscope.z)
        return a, w

    def _imu_msg(self, h, q, a, w, oryantasyon=True):
        m = Imu()
        m.header = h
        if oryantasyon:
            m.orientation.x, m.orientation.y, m.orientation.z, m.orientation.w = q
            m.orientation_covariance = [1e-4, 0.0, 0.0, 0.0, 1e-4, 0.0, 0.0, 0.0, 1e-4]
        else:
            m.orientation_covariance = [-1.0] + [0.0] * 8
        m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z = (float(x) for x in w)
        m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z = (float(x) for x in a)
        m.angular_velocity_covariance = [1e-7, 0.0, 0.0, 0.0, 1e-7, 0.0, 0.0, 0.0, 1e-7]
        m.linear_acceleration_covariance = [4e-6, 0.0, 0.0, 0.0, 4e-6, 0.0, 0.0, 0.0, 4e-6]
        return m

    def _on_zed_imu(self, m):
        if self._kapatiliyor or not rclpy.ok():
            return
        a, w = self._imu_ros(m)
        r, p, y = carla_rpy(m.transform.rotation)
        h = self._header(m.frame, 'zed2_imu_link')
        self._yayinla('zimu', self._imu_msg(h, q_rpy(r, p, y), a, w))
        self._yayinla('zimu_raw', self._imu_msg(h, None, a, w, oryantasyon=False))

    def _v3(self, ad, h, v):
        m = Vector3Stamped()
        m.header = h
        m.vector.x, m.vector.y, m.vector.z = (float(x) for x in v)
        self._yayinla(ad, m)

    def _q(self, ad, h, q):
        m = QuaternionStamped()
        m.header = h
        m.quaternion.x, m.quaternion.y, m.quaternion.z, m.quaternion.w = (float(x) for x in q)
        self._yayinla(ad, m)

    def _on_xsens_imu(self, m):
        if self._kapatiliyor or not rclpy.ok():
            return
        P = self.P
        a, w = self._imu_ros(m)
        r, p, y = carla_rpy(m.transform.rotation)       # CARLA x=Doğu, -y=Kuzey -> ENU
        # gerçek sensör montaj hatası: UKF yaw'a yaw_offset_deg (1.0) ekliyor -> burada çıkar
        y_olc = y - math.radians(float(P['xsens_yaw_ofset_deg']))
        y_olc += random.gauss(0.0, math.radians(0.2))
        q = q_rpy(r, p, y_olc)
        h = self._header(m.frame, 'xsens_imu')
        self._yayinla('imu', self._imu_msg(h, q, a, w))
        self._v3('acc', h, a)
        self._v3('gyr', h, w)
        dt = 0.0 if self.son_imu_t is None else max(0.0, m.timestamp - self.son_imu_t)
        self.son_imu_t = m.timestamp
        th = [x * dt for x in w]
        n = math.sqrt(sum(x * x for x in th))
        s = math.sin(n / 2) / n if n > 1e-12 else 0.5
        self._q('dq', h, (th[0] * s, th[1] * s, th[2] * s, math.cos(n / 2)))
        self._v3('dv', h, [x * dt for x in a])
        R = rot_rpy(r, p, y_olc)
        # manyetometre (sentetik, normalize): Gebze eğimi ~56°, dünya ENU'da kuzey+aşağı
        inc = math.radians(56.0)
        self._v3('mag', h, R.T @ np.array([0.0, math.cos(inc), -math.sin(inc)]))
        tr = TimeReference()
        tr.header = h
        tr.time_ref = stamp_msg(m.timestamp)
        tr.source = 'carla'
        self._yayinla('tref', tr)
        self._q('fq', h, q)
        self._v3('ffree', h, R @ np.array(a) - np.array([0.0, 0.0, G]))
        v = self.vehicle.get_velocity()
        venu = (v.x, -v.y, v.z)
        self._v3('fvel', h, venu)
        tw = TwistWithCovarianceStamped()
        tw.header = h
        tw.twist.twist.linear.x, tw.twist.twist.linear.y, tw.twist.twist.linear.z = (float(x) for x in venu)
        tw.twist.twist.angular.x, tw.twist.twist.angular.y, tw.twist.twist.angular.z = (float(x) for x in w)
        self._yayinla('ftwist', tw)
        if self.son_gnss is not None:
            lat, lon, alt = self.son_gnss
            dn, de = random.gauss(0, float(P['positionlla_sigma'])), random.gauss(0, float(P['positionlla_sigma']))
            self._v3('flla', h, self._lla_kaydir(lat, lon, dn, de) + (alt,))
            pr = FluidPressure()
            pr.header = h
            pr.fluid_pressure = 101325.0 * (1.0 - 2.25577e-5 * alt) ** 5.25588
            self._yayinla('pres', pr)
            te = Temperature()
            te.header = h
            te.temperature = 30.0
            self._yayinla('temp', te)

    @staticmethod
    def _lla_kaydir(lat, lon, dn, de):
        R = 6378137.0
        return (lat + math.degrees(dn / R), lon + math.degrees(de / (R * math.cos(math.radians(lat)))))

    def _on_gnss(self, m):
        if self._kapatiliyor or not rclpy.ok():
            return
        alt = m.altitude + float(self.P['rakim'])
        self.son_gnss = (m.latitude, m.longitude, alt)
        if m.timestamp - self.gnss_son_t < 1.0 / float(self.P['gnss_hz']) - 1e-6:
            return
        self.gnss_son_t = m.timestamp
        sg = float(self.P['gnss_sigma'])
        lat, lon = self._lla_kaydir(m.latitude, m.longitude, random.gauss(0, sg), random.gauss(0, sg))
        f = NavSatFix()
        f.header = self._header(m.frame, 'xsens_imu')
        f.status.status, f.status.service = NavSatStatus.STATUS_FIX, NavSatStatus.SERVICE_GPS
        f.latitude, f.longitude, f.altitude = lat, lon, alt
        f.position_covariance = [sg * sg, 0.0, 0.0, 0.0, sg * sg, 0.0, 0.0, 0.0, 4 * sg * sg]
        f.position_covariance_type = NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN
        self._yayinla('gnss', f)

    # ---------------------------------------------------------------- lidar
    def _on_lidar(self, m):
        """CARLA her adımda turun bir dilimini verir; 0.1 s (bir VLP-16 turu) birikince yayınla."""
        if self._kapatiliyor or not rclpy.ok():
            return
        if self.lidar_t0 is None:                 # ilk dilimin kapsadığı süre bilinmiyor -> at
            self.lidar_t0 = m.timestamp
            return
        d = np.frombuffer(m.raw_data, dtype=np.float32).reshape(-1, 4).copy()
        self.lidar_buf.append((d, m.timestamp))   # dilim = (önceki damga, bu damga]
        if m.timestamp - self.lidar_t0 < 0.1 - 1e-4:
            return
        parcalar, self.lidar_buf, self.lidar_t0 = self.lidar_buf, [], m.timestamp
        if not self._ister('velodyne', 'scan'):
            return
        nokta = np.concatenate([p for p, _ in parcalar]) if parcalar else np.zeros((0, 4), np.float32)
        x, y, z, inten = nokta[:, 0], -nokta[:, 1], nokta[:, 2], nokta[:, 3]   # sol el -> ROS
        r = np.sqrt(x * x + y * y + z * z)
        ok = (r >= float(self.P['lidar_min_range'])) & (r <= float(self.P['lidar_range']))
        x, y, z, inten, r = x[ok], y[ok], z[ok], inten[ok], r[ok]
        yuk = np.degrees(np.arcsin(np.clip(z / np.maximum(r, 1e-6), -1, 1)))
        ring = np.clip(np.round((yuk + 15.0) / 2.0), 0, 15).astype(np.uint16)  # 0 = -15° (velodyne sırası)
        az = np.arctan2(y, x)
        out = np.zeros(len(x), dtype=VELODYNE_DT)
        out['x'], out['y'], out['z'] = x, y, z
        out['intensity'] = inten * 255.0                  # CARLA 0-1 -> velodyne 0-255 ölçeği
        out['ring'] = ring
        out['time'] = ((-az) % (2 * np.pi)) / (2 * np.pi) * 0.1   # VLP-16 saat yönünde döner
        h = self._header(m.frame, 'velodyne')
        if self._ister('velodyne'):
            self._yayinla('velodyne', bulut_msg(h, out, VELODYNE_ALANLAR))
        if self._ister('scan'):
            self._scan(h, x[ring == 7], y[ring == 7], r[ring == 7])

    def _scan(self, h, x, y, r):
        """velodyne_laserscan (ring=-1 -> yataya en yakın halka, VLP-16'da 7 = -1°), çözünürlük 0.007."""
        inc = 0.007
        n = int(round(2 * math.pi / inc))
        ranges = np.full(n, np.inf, dtype=np.float32)
        if len(r):
            i = np.clip(((np.arctan2(y, x) + math.pi) / inc).astype(np.int64), 0, n - 1)
            np.minimum.at(ranges, i, np.hypot(x, y).astype(np.float32))
        m = LaserScan()
        m.header = h
        m.angle_min, m.angle_max, m.angle_increment = -math.pi, -math.pi + inc * (n - 1), inc
        m.time_increment, m.scan_time = 0.1 / n, 0.1
        m.range_min, m.range_max = float(self.P['lidar_min_range']), float(self.P['lidar_range'])
        m.ranges = ranges.tolist()
        self._yayinla('scan', m)

    # ---------------------------------------------------------------- temizlik
    def temizle(self):
        self._kapatiliyor = True
        t_toplam = time.monotonic()
        toplam = len(self.actors)
        dur_say = 0
        t0 = time.monotonic()
        for a in reversed(self.actors):
            try:
                a.stop()
                dur_say += 1
            except Exception:
                pass
        t_stop = time.monotonic() - t0
        sil_say = 0
        t1 = time.monotonic()
        for a in reversed(self.actors):
            try:
                a.destroy()
                sil_say += 1
            except Exception:
                pass
        t_destroy = time.monotonic() - t1
        self.actors = []
        self.log.info(
            'Bee1 sensor temizle: %d/%d stop (%.3f s), %d/%d destroy (%.3f s), toplam %.3f s'
            % (dur_say, toplam, t_stop, sil_say, toplam, t_destroy, time.monotonic() - t_toplam)
        )
