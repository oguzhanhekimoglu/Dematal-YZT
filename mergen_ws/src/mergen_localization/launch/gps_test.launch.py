"""GPS'li global lokalizasyon testi (Dual-EKF + navsat_transform).

  ros2 launch mergen_localization gps_test.launch.py
  (ayri terminal)  ros2 run mergen_localization drive_pattern.py --ros-args -p use_sim_time:=true

TF:  map --(ekf_global)--> odom --(ekf_local)--> base_link --(robot_state_publisher)--> sensorler
Uc degerlendirici ayni anda:  [wheel] [local] [global]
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
    params = os.path.join(loc_share, 'config', 'dual_ekf.yaml')

    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(sim_share, 'launch', 'cart_sim.launch.py')),
        launch_arguments={
            'world': os.path.join(sim_share, 'worlds', 'flat.world'),
            'x': '0', 'y': '0', 'z': '0.3', 'yaw': LaunchConfiguration('yaw'),
            'gui': LaunchConfiguration('gui'), 'rviz': LaunchConfiguration('rviz'),
            'use_depth': 'false', 'use_front_camera': 'false',
            'publish_gt_tf': 'false',    # odom->base_link: ekf_local
            'publish_map_tf': 'false',   # map->odom: ekf_global
        }.items())

    wheel = Node(package='mergen_localization', executable='wheel_odometry.py',
                 parameters=[{'use_sim_time': True}], output='screen')
    ekf_local = Node(package='robot_localization', executable='ekf_node', name='ekf_local',
                     parameters=[params], remappings=[('odometry/filtered', '/odometry/local')],
                     output='screen')
    ekf_global = Node(package='robot_localization', executable='ekf_node', name='ekf_global',
                      parameters=[params], remappings=[('odometry/filtered', '/odometry/global')],
                      output='screen')
    heading = Node(package='mergen_localization', executable='gps_heading.py',
                   parameters=[{'use_sim_time': True, 'odom_topic': '/odometry/global'}],
                   output='screen')
    navsat = Node(package='robot_localization', executable='navsat_transform_node',
                  name='navsat_transform', parameters=[params],
                  remappings=[('imu', '/imu/heading'), ('imu/data', '/imu/heading'),
                              ('gps/fix', '/gps/fix'),
                              ('odometry/filtered', '/odometry/global'),
                              ('odometry/gps', '/odometry/gps'),
                              ('gps/filtered', '/gps/filtered')],
                  output='screen')
    evals = [
        Node(package='mergen_localization', executable='odom_eval.py', name=f'odom_eval_{lbl}',
             parameters=[{'use_sim_time': True, 'estimate_topic': topic, 'label': lbl}],
             output='screen')
        for lbl, topic in (('wheel', '/wheel/odometry'), ('local', '/odometry/local'),
                           ('global', '/odometry/global'))
    ]
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('yaw', default_value='0.0',
                              description='baslangic yonu (Gazebo); heading tespitini denemek icin degistir'),
        sim, wheel, ekf_local, ekf_global, heading, navsat, *evals])
