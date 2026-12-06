#!/usr/bin/env python3
"""Kameradan tek kare alip Visual SLAM'in kullandigi KOSE NOKTALARINI (feature) sayar ve isaretler.

  ros2 run mergen_localization feature_count.py --ros-args -p use_sim_time:=true -p out:=<kare.png>

Neden: VO / Visual SLAM ardisik karelerde ayni noktalari bulup eslestirerek hareketi hesaplar.
Nokta yoksa (duz asfalt, gokyuzu, desensiz duvar) eslestirecek bir sey yoktur -> VO coker.
Iki dedektor:
  ORB  : ORB-SLAM'in kullandigi (FAST kose + yon + ikili tanimlayici)
  GFTT : "Good Features To Track" (Shi-Tomasi), RTAB-Map'in stereo odometrisinin varsayilani
Cikti: noktalari isaretlenmis PNG + sayilar. cv_bridge gerekmez (goruntu numpy'a elle cevrilir).
"""
import cv2
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


class FeatureCount(Node):
    def __init__(self):
        super().__init__('feature_count')
        self.declare_parameter('topic', '/zed2/stereo/left/image_raw')
        self.declare_parameter('out', 'kare.png')
        self.out = self.get_parameter('out').value
        self.create_subscription(Image, self.get_parameter('topic').value, self.cb, qos_profile_sensor_data)

    def cb(self, m):
        img = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, -1)
        if m.encoding.lower().startswith('rgb'):
            img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        orb = cv2.ORB_create(nfeatures=2000).detect(gray, None)
        gftt = cv2.goodFeaturesToTrack(gray, maxCorners=2000, qualityLevel=0.01, minDistance=7)
        n_gftt = 0 if gftt is None else len(gftt)
        vis = img.copy()
        for k in orb:
            cv2.circle(vis, tuple(int(v) for v in k.pt), 4, (0, 255, 0), 1)
        if gftt is not None:
            for p in gftt.reshape(-1, 2):
                cv2.drawMarker(vis, (int(p[0]), int(p[1])), (0, 0, 255), cv2.MARKER_CROSS, 8, 1)
        cv2.putText(vis, f'ORB (yesil): {len(orb)}   GFTT (kirmizi): {n_gftt}', (20, 40),
                    cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 255, 255), 2)
        cv2.imwrite(self.out, vis)
        self.get_logger().info(f'{m.width}x{m.height} {m.encoding}: ORB {len(orb)} nokta, GFTT {n_gftt} nokta '
                               f'-> {self.out}')
        raise SystemExit


def main():
    rclpy.init()
    node = FeatureCount()
    try:
        rclpy.spin(node)
    except (SystemExit, KeyboardInterrupt, ExternalShutdownException):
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
