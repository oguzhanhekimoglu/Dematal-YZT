#!/usr/bin/env python3
"""GEOJSON hedeflerini map cercevesine cevirir ve yayinlar.

  ros2 run mergen_localization geojson_goals.py --ros-args -p geojson_file:=<dosya> -p use_sim_time:=true

Kural: robot ve hedef AYNI KAPIDAN gecer. Aracin konumunu map'e ceviren navsat_transform'un
fromLL servisi hedefler icin de kullanilir; boylece harita cercevesinin kendi kucuk donuklugu
ikisini ayni sekilde etkiler ve birbirini goturur.

GEOJSON tuzaklari (bu dugum kontrol eder):
  - Koordinat sirasi [boylam, enlem]. Ters girilmisse aracin GPS konumuna gore fark edilir ve uyarilir.
  - Noktalar aracin ON UCUNU gosterir (base_link'i degil). front_tip ofseti TF'ten
    (base_link -> front_tip) okunur; bu dugum hedefin kendisini yayinlar, ofseti kullanan
    taraf (planlayici / goal_eval) base_link hedefini kendi hesaplar.

Yayinlar (kalici / transient_local, gec baglanan da alir):
  /goals            geometry_msgs/PoseArray   map cercevesinde hedef noktalar (sira dosyadaki gibi)
  /goals/markers    visualization_msgs/MarkerArray   RViz: nokta + ad + 1 m tolerans halkasi
"""
import json
import math
import os
import sys

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from geometry_msgs.msg import Pose, PoseArray
from nav_msgs.msg import Odometry
from sensor_msgs.msg import NavSatFix
from visualization_msgs.msg import Marker, MarkerArray
from robot_localization.srv import FromLL

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from geo_utils import ll_to_enu  # noqa: E402

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=ReliabilityPolicy.RELIABLE)


def load_goals(path):
    """GEOJSON -> [(ad, enlem, boylam, ozellikler)]. Sadece Point geometrileri."""
    with open(path) as f:
        gj = json.load(f)
    feats = gj['features'] if gj.get('type') == 'FeatureCollection' else [gj]
    goals = []
    for i, ft in enumerate(feats):
        geom = ft.get('geometry') or {}
        if geom.get('type') != 'Point':
            continue
        lon, lat = geom['coordinates'][0], geom['coordinates'][1]   # [boylam, enlem]
        props = ft.get('properties') or {}
        goals.append((props.get('name', f'hedef_{i + 1}'), lat, lon, props))
    return goals


class GeojsonGoals(Node):
    def __init__(self):
        super().__init__('geojson_goals')
        self.declare_parameter('geojson_file', '')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('fromll_service', '/fromLL')
        self.declare_parameter('max_goal_distance_m', 20000.0)  # bundan uzak hedef = sira hatasi supheli
        path = self.get_parameter('geojson_file').value
        if not path or not os.path.exists(path):
            raise SystemExit(f'geojson_file bulunamadi: {path!r}')
        self.goals = load_goals(path)
        self.map_frame = self.get_parameter('map_frame').value
        self.max_dist = self.get_parameter('max_goal_distance_m').value
        self.get_logger().info(f'{len(self.goals)} hedef okundu: {os.path.basename(path)}')

        self.cli = self.create_client(FromLL, self.get_parameter('fromll_service').value)
        self.pub = self.create_publisher(PoseArray, '/goals', LATCHED)
        self.pub_mk = self.create_publisher(MarkerArray, '/goals/markers', LATCHED)
        self.fix = None
        self.map_ready = False
        self.map_pts = [None] * len(self.goals)
        self.pending = False
        self.create_subscription(NavSatFix, '/gps/fix', self.on_fix, 10)
        # navsat_transform /odometry/gps'i ancak harita (datum) kurulunca yayinlar -> hazirlik sinyali
        self.create_subscription(Odometry, '/odometry/gps', self.on_gps_odom, 10)
        self.create_timer(0.5, self.tick)
        self.checked_order = False

    def on_fix(self, m):
        self.fix = (m.latitude, m.longitude)
        if not self.checked_order:
            self.checked_order = True
            self.check_order()

    def on_gps_odom(self, _):
        if not self.map_ready:
            self.map_ready = True
            self.get_logger().info('Harita hazir (navsat datum kuruldu) -> hedefler ceviriliyor')

    def check_order(self):
        """[boylam, enlem] sirasi ters girilmis mi? Aracin GPS konumuna uzakliga bak."""
        lat0, lon0 = self.fix
        for name, lat, lon, _ in self.goals:
            d = math.hypot(*ll_to_enu(lat, lon, lat0, lon0)) if abs(lat) <= 90 else float('inf')
            d_sw = math.hypot(*ll_to_enu(lon, lat, lat0, lon0)) if abs(lon) <= 90 else float('inf')
            if d > self.max_dist:
                hint = (' -> SIRA TERS olabilir: [enlem, boylam] yazilmis gibi '
                        f'(ters cevrilince {d_sw:.0f} m)') if d_sw < self.max_dist else ''
                self.get_logger().error(f'{name}: araca {d / 1000:.1f} km uzak{hint}')
        self.get_logger().info('Koordinat sirasi kontrolu bitti')

    def tick(self):
        if not self.map_ready or self.pending or all(p is not None for p in self.map_pts):
            return
        if not self.cli.service_is_ready():
            self.get_logger().warn('fromLL servisi bekleniyor...', throttle_duration_sec=5.0)
            return
        self.pending = True
        self.left = len(self.goals)
        for i, (name, lat, lon, _) in enumerate(self.goals):
            req = FromLL.Request()
            req.ll_point.latitude, req.ll_point.longitude, req.ll_point.altitude = lat, lon, 0.0
            self.cli.call_async(req).add_done_callback(lambda fut, i=i: self.on_resp(i, fut))

    def on_resp(self, i, fut):
        try:
            p = fut.result().map_point
            self.map_pts[i] = (p.x, p.y)
        except Exception as ex:  # noqa: BLE001
            self.get_logger().warn(f'{self.goals[i][0]}: fromLL basarisiz ({ex}), tekrar denenecek')
        self.left -= 1
        if self.left == 0:
            self.pending = False
            if all(p is not None for p in self.map_pts):
                self.publish()

    def publish(self):
        pa = PoseArray()
        pa.header.frame_id = self.map_frame
        pa.header.stamp = self.get_clock().now().to_msg()
        ma = MarkerArray()
        for i, ((name, lat, lon, _), (x, y)) in enumerate(zip(self.goals, self.map_pts)):
            ps = Pose()
            ps.position.x, ps.position.y = x, y
            ps.orientation.w = 1.0
            pa.poses.append(ps)
            for kind, mid in ((Marker.SPHERE, 3 * i), (Marker.CYLINDER, 3 * i + 1), (Marker.TEXT_VIEW_FACING, 3 * i + 2)):
                mk = Marker()
                mk.header = pa.header
                mk.ns, mk.id, mk.type, mk.action = 'goals', mid, kind, Marker.ADD
                mk.pose = ps
                if kind == Marker.SPHERE:
                    mk.scale.x = mk.scale.y = mk.scale.z = 0.3
                    mk.color.r, mk.color.g, mk.color.b, mk.color.a = 1.0, 0.3, 0.1, 1.0
                elif kind == Marker.CYLINDER:   # +-1 m tolerans halkasi
                    mk.scale.x = 2.0   # cap = 2 m -> yaricap 1 m
                    mk.scale.y = 2.0
                    mk.scale.z = 0.02
                    mk.color.r, mk.color.g, mk.color.b, mk.color.a = 1.0, 0.6, 0.1, 0.3
                else:
                    mk.pose.position.z = 1.0
                    mk.scale.z = 0.6
                    mk.text = name
                    mk.color.r = mk.color.g = mk.color.b = mk.color.a = 1.0
                ma.markers.append(mk)
            self.get_logger().info(f'{name}: ({lat:.7f}, {lon:.7f}) -> map ({x:8.2f}, {y:8.2f})')
        self.pub.publish(pa)
        self.pub_mk.publish(ma)
        self.get_logger().info(f'{len(pa.poses)} hedef /goals uzerinde yayinlandi (map cercevesi)')


def main():
    rclpy.init()
    node = GeojsonGoals()
    try:
        rclpy.spin(node)
    except SystemExit as e:
        print(e)
    except (KeyboardInterrupt, ExternalShutdownException):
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
