#!/usr/bin/env python3
"""Gazebo ZED2 multicamera stereo camera_info ve frame_id duzeltme dugumu.

Girdiler (abone QoS: RELIABLE):
  /zed2/stereo/left/image_raw     (sensor_msgs/Image)
  /zed2/stereo/left/camera_info   (sensor_msgs/CameraInfo)
  /zed2/stereo/right/image_raw    (sensor_msgs/Image)
  /zed2/stereo/right/camera_info  (sensor_msgs/CameraInfo)

Ciktilar (yayin QoS: RELIABLE, zaman damgalari aynen korunur):
  /zed2/fix/left/image_raw        (frame_id: zed2_left_camera_optical_frame)
  /zed2/fix/left/camera_info      (P[3] = 0.0, frame_id: zed2_left_camera_optical_frame)
  /zed2/fix/right/image_raw       (frame_id: zed2_right_camera_optical_frame)
  /zed2/fix/right/camera_info     (P[3] = -fx * baseline, frame_id: zed2_right_camera_optical_frame)

Neden bu dugume ihtiyac var?
----------------------------
1) Neden ikisinde de P[3] = -53.78 ve frame_id sol optik geliyor?
   cart_sim URDF'inde (golf.urdf.xacro) ZED2 icin Gazebo 'multicamera' sensoru ve
   'libgazebo_ros_camera.so' eklentisi kullanilir. Bu eklentide tek bir <frame_name>
   ('zed2_left_camera_optical_frame') ve tek bir <hack_baseline> (0.12 m) tanimlidir.
   Eklenti iki kameranin CameraInfo mesajini da ayni frame_id ile ve ayni
   Tx = P[3] = -fx * 0.12 (~ -448.13 * 0.12 = -53.78) degeriyle yayinlar.

2) Stereo geometrisinde dogru P[3] (Tx) neden sol=0, sag=-fx*B olmalidir?
   ROS CameraInfo icindeki 3x4 P projeksiyon matrisi:
       P = [ fx   0  cx  Tx ]
           [  0  fy  cy  Ty ]
           [  0   0   1   0 ]
   Stereo duzlemde referans, sol optik cercevedir; 3B nokta P_L = (X, Y, Z) sol
   kameraya gore tanimlanir:
   - Sol kamera orijinde oldugu icin: u_L = fx * (X / Z) + cx  ->  Tx_left = P[3] = 0.
   - Sag kamera, sol optik X ekseni boyunca +B (baseline = 0.12 m) sagda oldugundan
     noktanin sag kameradaki X koordinati (X - B)'dir:
       u_R = fx * ((X - B) / Z) + cx = (fx * X + cx * Z - fx * B) / Z  ->  Tx_right = P[3] = -fx * B.
   RTAB-Map (stereo_odometry) derinligi dispariteden d = u_L - u_R ile
   Z = (Tx_left - Tx_right) / d = fx * B / d olarak hesaplar. Ikisinde de P[3] = -53.78
   oldugunda etkin taban mesafesi (baseline) sifira duser veya eslesme bozulur.

3) Neden sag goruntu ve camera_info'da frame_id degismeli?
   URDF'te zed2_right_camera_optical_frame TF agacinda zaten sol gozun 0.12 m
   saginda tanimlidir; sag goz mesajlarinin kendi optik cercevesini tasimasi gerekir.

4) Neden abone QoS RELIABLE?
   28.11.2026 olcumunde (stereo_check.py, 1280x720 @ 30 Hz) BEST_EFFORT abonelikte
   buyuk UDP paketlerinin Linux alma tamponunu asmasindan dolayi ~%20 kare kaybi
   gorulmustur. RELIABLE QoS ile tum sol+sag ciftler eksiksiz aktarilir ve
   zaman damgalari korunarak approx_sync:=false (tam eszamanlama) saglanir.
"""
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image

LEFT_FRAME = 'zed2_left_camera_optical_frame'
RIGHT_FRAME = 'zed2_right_camera_optical_frame'


class StereoInfoFix(Node):
    """ZED2 stereo camera_info P[3] ve sag frame_id duzeltme dugumu."""

    def __init__(self):
        super().__init__('stereo_info_fix')
        self.declare_parameter('baseline', 0.12)
        self.baseline = float(self.get_parameter('baseline').value)

        qos = QoSProfile(
            depth=20,
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
        )

        self.pub_left_img = self.create_publisher(Image, '/zed2/fix/left/image_raw', qos)
        self.pub_right_img = self.create_publisher(Image, '/zed2/fix/right/image_raw', qos)
        self.pub_left_info = self.create_publisher(CameraInfo, '/zed2/fix/left/camera_info', qos)
        self.pub_right_info = self.create_publisher(CameraInfo, '/zed2/fix/right/camera_info', qos)

        self.create_subscription(Image, '/zed2/stereo/left/image_raw', self.on_left_img, qos)
        self.create_subscription(Image, '/zed2/stereo/right/image_raw', self.on_right_img, qos)
        self.create_subscription(CameraInfo, '/zed2/stereo/left/camera_info', self.on_left_info, qos)
        self.create_subscription(CameraInfo, '/zed2/stereo/right/camera_info', self.on_right_info, qos)

        self.get_logger().info(
            f'stereo_info_fix hazir (baseline={self.baseline:.4f} m, QoS=RELIABLE): '
            '/zed2/stereo/* -> /zed2/fix/*'
        )

    def on_left_img(self, msg: Image):
        msg.header.frame_id = LEFT_FRAME
        self.pub_left_img.publish(msg)

    def on_right_img(self, msg: Image):
        msg.header.frame_id = RIGHT_FRAME
        self.pub_right_img.publish(msg)

    def on_left_info(self, msg: CameraInfo):
        msg.header.frame_id = LEFT_FRAME
        p = list(msg.p)
        p[3] = 0.0
        msg.p = p
        self.pub_left_info.publish(msg)

    def on_right_info(self, msg: CameraInfo):
        msg.header.frame_id = RIGHT_FRAME
        p = list(msg.p)
        fx = float(p[0])
        p[3] = -fx * self.baseline
        msg.p = p
        self.pub_right_info.publish(msg)


def main():
    rclpy.init()
    node = StereoInfoFix()
    try:
        rclpy.spin(node)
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
