"""SEVIYE 3: kayittaki gercekci sensorleri bizim lokalizasyon zincirine verir (sim yok).

gps_test.launch.py (realistic:=true) ile ayni dugumler ve ayni dual_ekf.yaml; tek fark girdinin
Gazebo yerine rosbag'den gelmesi. Uc degerlendirici TUM dosyalarini out_dir'e yazar.
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def nodes(context):
    out_dir = LaunchConfiguration('out_dir').perform(context)
    params = os.path.join(get_package_share_directory('mergen_localization'), 'config', 'dual_ekf.yaml')
    st = {'use_sim_time': True}
    n = [
        Node(package='mergen_localization', executable='imu_bias.py', parameters=[st],
             remappings=[('/imu', '/real/imu')], output='screen'),
        Node(package='mergen_localization', executable='gps_stamp_fix.py',
             parameters=[{**st, 'latency': 0.05}], remappings=[('/gps/fix', '/real/gps/fix')], output='screen'),
        Node(package='mergen_localization', executable='wheel_odometry.py', parameters=[st],
             remappings=[('/joint_states', '/real/joint_states')], output='screen'),
    ]
    for name, topic in (('ekf_local', '/odometry/local'), ('ekf_global', '/odometry/global')):
        n.append(Node(package='robot_localization', executable='ekf_node', name=name, parameters=[params],
                      remappings=[('odometry/filtered', topic), ('/imu', '/imu/corrected')], output='screen'))
    n.append(Node(package='mergen_localization', executable='gps_heading.py',
                  parameters=[{**st, 'odom_topic': '/odometry/global'}],
                  remappings=[('/gps/fix', '/gps/fix_corrected')], output='screen'))
    n.append(Node(package='robot_localization', executable='navsat_transform_node', name='navsat_transform',
                  parameters=[params],
                  remappings=[('imu', '/imu/heading'), ('imu/data', '/imu/heading'),
                              ('gps/fix', '/gps/fix_corrected'), ('odometry/filtered', '/odometry/global'),
                              ('odometry/gps', '/odometry/gps'), ('gps/filtered', '/gps/filtered')],
                  output='screen'))
    for lbl, topic in (('wheel', '/wheel/odometry'), ('local', '/odometry/local'), ('global', '/odometry/global')):
        n.append(Node(package='mergen_localization', executable='odom_eval.py', name=f'odom_eval_{lbl}',
                      parameters=[{**st, 'estimate_topic': topic, 'label': lbl, 'out_dir': out_dir}],
                      output='screen'))
    return n


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('out_dir', default_value='/sonuc'),
                              OpaqueFunction(function=nodes)])
