#!/usr/bin/env python3
"""Arka teker hizlarindan tekerlek odometrisi (diferansiyel model).

Girdi : /joint_states (sensor_msgs/JointState) -> arka sol/sag teker acisal hizi [rad/s]
Cikti : /wheel/odometry (nav_msgs/Odometry), frame: odom -> base_link

Model (base_link = arka aks ortasi):
    v_l = w_l * r,  v_r = w_r * r
    v   = (v_r + v_l) / 2          ileri hiz  [m/s]
    w   = (v_r - v_l) / iz         yaw hizi   [rad/s]
Arka teker yonlenmedigi icin yanal hiz vy = 0 (holonomik olmayan kisit).

EKF'e bu mesajin TWIST kismi (vx, vy, vyaw) verilir, pose kismi degil.
publish_tf varsayilan KAPALI: odom->base_link TF'ini EKF (ya da ground truth) yayinlar.

Gercek arac icin: enkoder hangi topic'ten gelirse gelsin, JointState'e cevrilirse
ayni dugum calisir. Parametreler: left_joint, right_joint, wheel_radius, track_width.
"""
import math

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster


def yaw_to_quat(yaw):
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


class WheelOdometry(Node):
    def __init__(self):
        super().__init__('wheel_odometry')
        p = self.declare_parameter
        p('left_joint', 'rear_left_wheel_joint')
        p('right_joint', 'rear_right_wheel_joint')
        p('wheel_radius', 0.2575)      # sim golf.urdf (m)
        p('track_width', 1.07112)      # arka iz genisligi, 2 * 0.53556 (m)
        p('odom_frame', 'odom')
        p('base_frame', 'base_link')
        p('publish_tf', False)
        # Hiz belirsizlikleri (1-sigma). EKF bu degerlere gore tekere ne kadar guvenecegine karar verir.
        p('sigma_vx', 0.05)            # m/s
        p('sigma_vy', 0.01)            # m/s (kisit; kucuk = "yana kaymiyoruz" iddiasi guclu)
        p('sigma_wz', 0.03)            # rad/s
        g = lambda n: self.get_parameter(n).value
        self.lj, self.rj = g('left_joint'), g('right_joint')
        self.r, self.track = g('wheel_radius'), g('track_width')
        self.odom_frame, self.base_frame = g('odom_frame'), g('base_frame')
        self.publish_tf = g('publish_tf')
        self.var_vx, self.var_vy, self.var_wz = g('sigma_vx') ** 2, g('sigma_vy') ** 2, g('sigma_wz') ** 2

        self.x = self.y = self.th = 0.0
        self.last_t = None
        self.idx = None
        self.pub = self.create_publisher(Odometry, '/wheel/odometry', 20)
        self.br = TransformBroadcaster(self) if self.publish_tf else None
        self.create_subscription(JointState, '/joint_states', self.cb, 50)
        self.get_logger().info(
            f'Tekerlek odometrisi: r={self.r} m, iz={self.track} m, '
            f'joint=({self.lj}, {self.rj}), publish_tf={self.publish_tf}')

    def cb(self, js: JointState):
        if self.idx is None:
            try:
                self.idx = (js.name.index(self.lj), js.name.index(self.rj))
            except ValueError:
                self.get_logger().error(f'JointState icinde {self.lj}/{self.rj} yok: {js.name}',
                                        throttle_duration_sec=5.0)
                return
        il, ir = self.idx
        if len(js.velocity) <= max(il, ir):
            return
        t = js.header.stamp.sec + js.header.stamp.nanosec * 1e-9
        if self.last_t is None or t <= self.last_t:
            self.last_t = t
            return
        dt = t - self.last_t
        self.last_t = t

        v_l = js.velocity[il] * self.r
        v_r = js.velocity[ir] * self.r
        v = 0.5 * (v_r + v_l)
        w = (v_r - v_l) / self.track

        # Orta nokta entegrasyonu (2. derece Runge-Kutta): dt boyunca yonun ortalamasini kullan
        th_mid = self.th + 0.5 * w * dt
        self.x += v * math.cos(th_mid) * dt
        self.y += v * math.sin(th_mid) * dt
        self.th = math.atan2(math.sin(self.th + w * dt), math.cos(self.th + w * dt))

        o = Odometry()
        o.header.stamp = js.header.stamp
        o.header.frame_id = self.odom_frame
        o.child_frame_id = self.base_frame
        o.pose.pose.position.x = self.x
        o.pose.pose.position.y = self.y
        qx, qy, qz, qw = yaw_to_quat(self.th)
        o.pose.pose.orientation.x, o.pose.pose.orientation.y = qx, qy
        o.pose.pose.orientation.z, o.pose.pose.orientation.w = qz, qw
        # Pose belirsizligi zamanla buyur; EKF'te pose kullanmiyoruz, bu yuzden buyuk ve sabit veriyoruz.
        pc = [0.0] * 36
        pc[0] = pc[7] = 1.0
        pc[14] = pc[21] = pc[28] = 1e6   # z, roll, pitch: 2D'de bilinmiyor
        pc[35] = 0.5
        o.pose.covariance = pc
        o.twist.twist.linear.x = v
        o.twist.twist.angular.z = w
        tc = [0.0] * 36
        tc[0], tc[7], tc[35] = self.var_vx, self.var_vy, self.var_wz
        tc[14] = tc[21] = tc[28] = 1e6
        o.twist.covariance = tc
        self.pub.publish(o)

        if self.br:
            tf = TransformStamped()
            tf.header = o.header
            tf.child_frame_id = self.base_frame
            tf.transform.translation.x, tf.transform.translation.y = self.x, self.y
            tf.transform.rotation = o.pose.pose.orientation
            self.br.sendTransform(tf)


def main():
    rclpy.init()
    n = WheelOdometry()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            n.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
        except Exception:  # noqa: BLE001
            pass


if __name__ == '__main__':
    main()
