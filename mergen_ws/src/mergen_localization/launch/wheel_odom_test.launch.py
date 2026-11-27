"""Tekerlek odometrisi testi: duz dunya + wheel_odometry + odom_eval.

  ros2 launch mergen_localization wheel_odom_test.launch.py
  (ayri terminal)  ros2 run mergen_localization drive_pattern.py --ros-args -p use_sim_time:=true
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('cart_sim'), 'launch', 'cart_sim.launch.py')),
        launch_arguments={
            'world': os.path.join(get_package_share_directory('cart_sim'), 'worlds', 'flat.world'),
            'x': '0', 'y': '0', 'z': '0.3', 'yaw': '0',
            'gui': LaunchConfiguration('gui'), 'rviz': LaunchConfiguration('rviz'),
            'use_depth': 'false', 'use_front_camera': 'false',
        }.items())
    wheel = Node(package='mergen_localization', executable='wheel_odometry.py',
                 parameters=[{'use_sim_time': True}], output='screen')
    ev = Node(package='mergen_localization', executable='odom_eval.py',
              parameters=[{'use_sim_time': True, 'estimate_topic': '/wheel/odometry', 'label': 'wheel'}],
              output='screen')
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='false'),
        sim, wheel, ev])
