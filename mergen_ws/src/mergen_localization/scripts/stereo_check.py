#!/usr/bin/env python3
"""Stereo kamera sagligi: gercek kare hizi ve sol/sag ESLESME orani.

  ros2 run mergen_localization stereo_check.py [sure_s] [reliable|best_effort] [sol_topic] [sag_topic]

Neden: stereo derinlik ve gorsel odometri AYNI ANDA cekilmis sol+sag kare ister. Eslesmeyen kare
atilir. QoS onemli (28.11.2026 olculdu, 1280x720): best_effort ~%20 kare kaybi (buyuk mesaj UDP'de
parcalanir, Linux alma tamponu ~200 KB), reliable ~30 Hz ve tum ciftler tam. Olcum goruntuyu ACMADAN yapilir (ham mesajdan sadece zaman damgasi okunur), boylece
olcen dugumun yavasligi sonucu bozmaz.
"""
import struct
import sys
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image


def main():
    dur = float(sys.argv[1]) if len(sys.argv) > 1 else 10.0
    rel = (sys.argv[2] if len(sys.argv) > 2 else 'reliable').lower()
    lt = sys.argv[3] if len(sys.argv) > 3 else '/zed2/stereo/left/image_raw'
    rt = sys.argv[4] if len(sys.argv) > 4 else '/zed2/stereo/right/image_raw'
    rclpy.init()
    n = Node('stereo_check')
    q = QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE if rel == 'reliable'
                   else ReliabilityPolicy.BEST_EFFORT)
    print(f'QoS: {rel}')
    st = {'sol': [], 'sag': []}

    def mk(k):
        def cb(b):
            sec, ns = struct.unpack_from('<iI', b, 4)   # CDR: 4 bayt baslik + header.stamp
            st[k].append(sec + ns * 1e-9)
        return cb
    n.create_subscription(Image, lt, mk('sol'), q, raw=True)
    n.create_subscription(Image, rt, mk('sag'), q, raw=True)
    t0 = time.time()
    try:
        while rclpy.ok() and time.time() - t0 < dur:
            rclpy.spin_once(n, timeout_sec=0.05)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            n.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
        except Exception:  # noqa: BLE001
            pass
    for k, v in st.items():
        if len(v) < 2:
            print(f'{k}: veri yok')
            continue
        print(f'{k}: {len(v)} kare, {len(v) / (v[-1] - v[0]):.1f} Hz (sim saati)')
    ls, rs = {round(a, 4) for a in st['sol']}, {round(a, 4) for a in st['sag']}
    if ls:
        print(f'es zamanli sol+sag cift: {len(ls & rs)} / {len(ls)} ({100 * len(ls & rs) / len(ls):.0f}%)')


if __name__ == '__main__':
    main()
