"""Gazebo lokalizasyonu (Dual-EKF + navsat_transform veya yalniz yerel EKF).

Sim'i BASLATMAZ; calisan cart_sim'e baglanir.
  Once cart_sim (TF yayini lokalizasyona birakilarak):
    ros2 launch cart_sim cart_sim.launch.py publish_gt_tf:=false publish_map_tf:=false
  Sonra bu launch:
    ros2 launch mergen_localization gazebo_lokalizasyon.launch.py

TF:
  gps:=true  -> map --(ekf_global)--> odom --(ekf_local)--> base_link
  gps:=false -> odom --(ekf_local)--> base_link
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def nodes(context):
    """Calisan Gazebo sim'ine baglanan lokalizasyon dugumleri."""
    gps = LaunchConfiguration('gps').perform(context).lower() in ('true', '1')
    real = LaunchConfiguration('realistic').perform(context).lower() in ('true', '1')
    kal = LaunchConfiguration('gps_kalibrasyon').perform(context).lower() in ('true', '1')
    degerlendirme = LaunchConfiguration('degerlendirme').perform(context).lower() in ('true', '1')

    R = (lambda t: '/real' + t) if real else (lambda t: t)
    loc_share = get_package_share_directory('mergen_localization')
    params = os.path.join(loc_share, 'config', 'dual_ekf.yaml')
    sim = {'use_sim_time': True}
    out = []

    if real or gps:
        out.append(Node(
            package='mergen_localization', executable='sensor_model.py', output='screen',
            parameters=[sim, {
                'gps_only': not real,
                'seed': int(LaunchConfiguration('seed').perform(context)),
                'gps_schedule': LaunchConfiguration('gps_schedule').perform(context),
            }],
        ))

    out.append(Node(
        package='mergen_localization', executable='imu_bias.py', output='screen',
        parameters=[sim], remappings=[('/imu', R('/imu'))],
    ))
    out.append(Node(
        package='mergen_localization', executable='wheel_odometry.py', output='screen',
        parameters=[sim], remappings=[('/joint_states', R('/joint_states'))],
    ))
    out.append(Node(
        package='robot_localization', executable='ekf_node', name='ekf_local', output='screen',
        parameters=[params, sim],
        remappings=[('odometry/filtered', '/odometry/local'), ('/imu', '/imu/corrected')],
    ))

    if gps:
        # Gazebo'da ham referans /gps/fix, kalibre edilen /real/gps/fix (GPS her zaman sensor_model'den gecer).
        # ROS 2 tek gecisli yeniden eslemesinde /gps/fix -> /real/gps/fix kurali ref_topic'i de
        # etkilemesin diye referans /gps/fix_ref uzerinden ham /gps/fix'e baglanir.
        kal_aktif = kal
        if kal_aktif:
            out.append(Node(
                package='mergen_localization', executable='gps_ofset_kalibrasyon.py', output='screen',
                parameters=[sim, {'ref_topic': '/gps/fix_ref'}],
                remappings=[('/gps/fix', '/real/gps/fix'), ('/gps/fix_ref', '/gps/fix')],
            ))
        out += [
            Node(
                package='mergen_localization', executable='gps_stamp_fix.py', output='screen',
                parameters=[sim, {'latency': 0.05}],
                remappings=[('/gps/fix', '/gps/fix_kal' if kal_aktif else '/real/gps/fix')],
            ),
            Node(
                package='robot_localization', executable='ekf_node', name='ekf_global', output='screen',
                parameters=[params, sim],
                remappings=[('odometry/filtered', '/odometry/global'), ('/imu', '/imu/corrected')],
            ),
            Node(
                package='mergen_localization', executable='gps_heading.py', output='screen',
                parameters=[sim, {'odom_topic': '/odometry/global'}],
                remappings=[('/gps/fix', '/gps/fix_corrected')],
            ),
            Node(
                package='robot_localization', executable='navsat_transform_node', name='navsat_transform',
                output='screen', parameters=[params, sim],
                remappings=[
                    ('imu', '/imu/heading'),
                    ('imu/data', '/imu/heading'),
                    ('gps/fix', '/gps/fix_corrected'),
                    ('odometry/filtered', '/odometry/global'),
                    ('odometry/gps', '/odometry/gps'),
                    ('gps/filtered', '/gps/filtered'),
                ],
            ),
        ]

    if degerlendirme:
        eval_hedefleri = [('wheel', '/wheel/odometry'), ('local', '/odometry/local')]
        if gps:
            eval_hedefleri.append(('global', '/odometry/global'))
        for lbl, topic in eval_hedefleri:
            out.append(Node(
                package='mergen_localization', executable='odom_eval.py', name=f'odom_eval_{lbl}',
                output='screen', parameters=[sim, {'estimate_topic': topic, 'label': lbl}],
            ))

    return out


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('gps', default_value='true',
                              description='false: yalniz yerel EKF (IMU + teker)'),
        DeclareLaunchArgument('realistic', default_value='true',
                              description='true: sensor_model.py ile IMU/teker hatalari (false iken GPS yine NORTK)'),
        DeclareLaunchArgument('gps_schedule', default_value='0:NORTK',
                              description='GPS durum tablosu "t:NORTK|FIX|FLOAT|SINGLE|NONE,..." '
                                          '(varsayilan 0:NORTK; FIX/RTK aracimizda YOK, yalniz karsilastirma)'),
        DeclareLaunchArgument('seed', default_value='1',
                              description='sensor_model rastgele tohumu'),
        DeclareLaunchArgument('gps_kalibrasyon', default_value='false',
                              description='true: start\'ta ham /gps/fix\'e gore kaymayi olc ve cikar'),
        DeclareLaunchArgument('degerlendirme', default_value='true',
                              description='true: odom_eval [wheel][local][global]'),
        OpaqueFunction(function=nodes),
    ])
