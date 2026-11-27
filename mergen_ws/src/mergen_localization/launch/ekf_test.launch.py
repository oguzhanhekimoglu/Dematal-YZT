"""Yerel EKF testi: duz dunya + tekerlek odometrisi + robot_localization EKF.

  ros2 launch mergen_localization ekf_test.launch.py
  (ayri terminal)  ros2 run mergen_localization drive_pattern.py --ros-args -p use_sim_time:=true

Ayni anda iki degerlendirici calisir -> tek kosuda yan yana karsilastirma:
  [wheel] /wheel/odometry       (sadece teker)
  [  ekf] /odometry/filtered    (teker + IMU yaw hizi)

Gerekli:  sudo apt install ros-humble-robot-localization
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    loc_share = get_package_share_directory('mergen_localization')
    sim_share = get_package_share_directory('cart_sim')
    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(sim_share, 'launch', 'cart_sim.launch.py')),
        launch_arguments={
            'world': os.path.join(sim_share, 'worlds', 'flat.world'),
            'x': '0', 'y': '0', 'z': '0.3', 'yaw': '0',
            'gui': LaunchConfiguration('gui'), 'rviz': LaunchConfiguration('rviz'),
            'use_depth': 'false', 'use_front_camera': 'false',
            'publish_gt_tf': 'false',   # odom->base_link'i artik EKF yayinliyor
        }.items())
    wheel = Node(package='mergen_localization', executable='wheel_odometry.py',
                 parameters=[{'use_sim_time': True}], output='screen')
    ekf = Node(package='robot_localization', executable='ekf_node', name='ekf_odom',
               parameters=[os.path.join(loc_share, 'config', 'ekf_odom.yaml')],
               output='screen')
    evals = [
        Node(package='mergen_localization', executable='odom_eval.py', name=f'odom_eval_{lbl}',
             parameters=[{'use_sim_time': True, 'estimate_topic': topic, 'label': lbl}],
             output='screen')
        for lbl, topic in (('wheel', '/wheel/odometry'), ('ekf', '/odometry/filtered'))
    ]
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='false'),
        sim, wheel, ekf, *evals])
