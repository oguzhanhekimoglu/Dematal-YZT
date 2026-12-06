#!/usr/bin/env python3
"""VSLAM / gorsel odometri yolunu kusursuz konumla karsilastir (CARLA).

Kullanim: python3 tools/vslam/vo_karsilastir.py <rosbag klasoru>
Kayit: ros2 bag record -s sqlite3 -o <ad> /vo /demetal/odom /clock

Hizalama: iki yol da AYNI ANDA (ortak zaman araligi) ve AYNI NOKTA + YONDEN baslatilir
(her biri kendi ilk pozuna gore donduruluyor). 06.12.2026 dersi: bu ikisi yapilmazsa
dogru calisan VO %90 / %28 hatali gorunuyordu.
"""
import sys, math, numpy as np, rosbag2_py
from rclpy.serialization import deserialize_message
from nav_msgs.msg import Odometry
if len(sys.argv) < 2:
    print("Kullanim: python3 tools/vslam/vo_karsilastir.py <rosbag klasoru>")
    sys.exit(1)
r = rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=sys.argv[1], storage_id='sqlite3'), rosbag2_py.ConverterOptions('cdr','cdr'))
vo, gt = [], []
def yaw(q): return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
nul = 0
while r.has_next():
    t, d, _ = r.read_next()
    if t not in ('/vo','/demetal/odom'): continue
    m = deserialize_message(d, Odometry)
    s = m.header.stamp.sec + m.header.stamp.nanosec*1e-9
    p = m.pose.pose
    if t == '/vo':
        if p.orientation.w == 0 and p.orientation.z == 0 and p.orientation.x == 0: nul += 1; continue
        vo.append((s, p.position.x, p.position.y, yaw(p.orientation)))
    else: gt.append((s, p.position.x, p.position.y, yaw(p.orientation)))
if not vo or not gt:
    print(f"HATA: rosbag icinde yeterli veri yok (vo={len(vo)}, /demetal/odom={len(gt)}, null={nul})")
    sys.exit(1)
vo, gt = np.array(vo), np.array(gt)
vo = vo[vo[:,0] >= gt[0,0]]  # ortak zaman araligi
if len(vo) == 0:
    print("HATA: /vo ve /demetal/odom ortak zaman araliginda ornek yok")
    sys.exit(1)
# GT'yi VO'nun ilk anina gore goreli cerceveye al
t0 = vo[0,0]; i0 = np.argmin(abs(gt[:,0]-t0))
x0, y0, th0 = gt[i0,1:]
c, s_ = math.cos(-th0), math.sin(-th0)
gx = gt[:,1]-x0; gy = gt[:,2]-y0
gtr = np.c_[gt[:,0], c*gx - s_*gy, s_*gx + c*gy]
gi = np.c_[np.interp(vo[:,0], gtr[:,0], gtr[:,1]), np.interp(vo[:,0], gtr[:,0], gtr[:,2])]
cv, sv = math.cos(-vo[0,3]), math.sin(-vo[0,3])
d = vo[:,1:3] - vo[0,1:3]
vxy = np.c_[cv*d[:,0]-sv*d[:,1], sv*d[:,0]+cv*d[:,1]]
e = np.linalg.norm(vxy - gi, axis=1)
yol = np.sum(np.linalg.norm(np.diff(gi, axis=0), axis=1)) if len(gi) > 1 else 0.0
print(f"VO ornek {len(vo)}, kayip (null) {nul}, sure {vo[-1,0]-vo[0,0]:.1f} s")
yuzde = f"{100*e[-1]/yol:.2f}%" if yol > 1e-6 else "yol ~0 m"
print(f"yol {yol:.1f} m | VO hata: ort {e.mean():.2f} m, max {e.max():.2f} m, SON {e[-1]:.2f} m ({yuzde})")
dyaw = (vo[-1,3]-vo[0,3]) - (np.interp(vo[-1,0],gt[:,0],np.unwrap(gt[:,3])) - np.interp(vo[0,0],gt[:,0],np.unwrap(gt[:,3])))
print(f"son yon hatasi {math.degrees((dyaw+math.pi)%(2*math.pi)-math.pi):+.2f} deg")
for k in (0.25,0.5,0.75,1.0):
    j = min(len(e)-1, int(k*len(e))-1 if k<1 else len(e)-1); print(f"  %{int(k*100)} yolda hata {e[j]:.2f} m")
