"""Mutlak (hizalamasiz) konum hatasi: /gps/filtered (EKF) ve /real/gps/fix (ham GPS) vs gercek konum (/demetal/odom).
Gercek konum harita orijinine gore dogu/kuzey metre (CARLA geoReference datumu) -> enlem/boylam'a cevrilir."""
import csv, math, sys, time
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import NavSatFix
LAT0, LON0 = 40.7903314, 29.50896659
a, e2 = 6378137.0, 6.69437999014e-3
s = math.sin(math.radians(LAT0)); RN = a / math.sqrt(1 - e2 * s * s); RM = RN * (1 - e2) / (1 - e2 * s * s)
def en_to_ll(e, n):   # ~200 m alanda tmerc ile fark < 1 mm
    return LAT0 + math.degrees(n / RM), LON0 + math.degrees(e / (RN * math.cos(math.radians(LAT0))))
def ll_to_en(lat, lon):
    return math.radians(lon - LON0) * RN * math.cos(math.radians(LAT0)), math.radians(lat - LAT0) * RM
rclpy.init(); nd = Node('mutlak_kayit', parameter_overrides=[]); rows = []
def st(h): return h.stamp.sec + h.stamp.nanosec * 1e-9
def on(tag):
    def cb(m):
        if tag == 'gt': rows.append([tag, st(m.header), m.pose.pose.position.x, m.pose.pose.position.y])
        else: e, n = ll_to_en(m.latitude, m.longitude); rows.append([tag, st(m.header), e, n])
    return cb
nd.create_subscription(Odometry, '/demetal/odom', on('gt'), 50)
nd.create_subscription(NavSatFix, '/gps/filtered', on('ekf'), 50)
nd.create_subscription(NavSatFix, '/real/gps/fix', on('gps'), 50)
t0 = time.time()
while time.time() - t0 < float(sys.argv[2]): rclpy.spin_once(nd, timeout_sec=0.05)
with open(sys.argv[1], 'w', newline='') as f:
    w = csv.writer(f); w.writerow(['kaynak', 't', 'dogu', 'kuzey']); w.writerows(rows)
print('satir', len(rows))
