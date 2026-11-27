#!/usr/bin/env python3
"""Gazebo ground-truth (p3d) -> TF odom->base_link.

ROS 1 surumundeki odom_tf_broadcaster.py'nin ROS 2 portu.
DIKKAT: Bu "hileli" (kusursuz) konumdur. Kendi EKF'imiz odom->base_link
yayinlamaya basladiginda bu dugum KAPATILMALI (her TF'in tek yayincisi olur).
Launch: publish_gt_tf:=false
"""
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster


class OdomTfBroadcaster(Node):
    def __init__(self):
        super().__init__('odom_tf_broadcaster')
        self.declare_parameter('parent_frame', 'odom')
        self.declare_parameter('child_frame', 'base_link')
        self.parent = self.get_parameter('parent_frame').value
        self.child = self.get_parameter('child_frame').value
        self.br = TransformBroadcaster(self)
        self.create_subscription(Odometry, '/base_pose_ground_truth', self.cb, 10)
        self.get_logger().info(
            f'TF koprusu: {self.parent} -> {self.child} (ground truth) yayinlaniyor')

    def cb(self, msg: Odometry):
        t = TransformStamped()
        t.header.stamp = msg.header.stamp
        t.header.frame_id = self.parent
        t.child_frame_id = self.child
        p = msg.pose.pose.position
        t.transform.translation.x = p.x
        t.transform.translation.y = p.y
        t.transform.translation.z = p.z
        t.transform.rotation = msg.pose.pose.orientation
        self.br.sendTransform(t)


def main():
    rclpy.init()
    rclpy.spin(OdomTfBroadcaster())


if __name__ == '__main__':
    main()
