"""GPS'li global lokalizasyon testi (Dual-EKF + navsat_transform).

  ros2 launch mergen_localization gps_test.launch.py
  (ayri terminal)  ros2 run mergen_localization drive_pattern.py --ros-args -p use_sim_time:=true

TF:  map --(ekf_global)--> odom --(ekf_local)--> base_link --(robot_state_publisher)--> sensorler
Uc degerlendirici ayni anda:  [wheel] [local] [global]

realistic:=true  -> sensor_model.py devreye girer (jiro sapmasi, teker olcek + enkoder, RTK GPS hatasi,
                    gecikme); lokalizasyon dugumleri /imu, /joint_states, /gps/fix yerine /real/... okur.
gps_schedule:="0:FIX,60:NONE,75:FIX"  -> GPS durum zaman tablosu (sim saniyesi), sadece realistic'te.
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def nodes(context):
    """Lokalizasyon dugumleri. realistic'te ham sensor topic'leri /real/... ile degistirilir."""
    real = LaunchConfiguration('realistic').perform(context).lower() in ('true', '1')
    R = (lambda t: '/real' + t) if real else (lambda t: t)
    loc_share = get_package_share_directory('mergen_localization')
    params = os.path.join(loc_share, 'config', 'dual_ekf.yaml')
    out = []
    if real:
        out.append(Node(package='mergen_localization', executable='sensor_model.py', output='screen',
                        parameters=[{'use_sim_time': True,
                                     'seed': int(LaunchConfiguration('seed').perform(context)),
                                     'gps_schedule': LaunchConfiguration('gps_schedule').perform(context)}]))
    # Gercek aracta da calisacak on isleme: jiroskop sapmasi (durunca) ve GPS damga gecikmesi.
    # Sim'de kusursuz sensorle sapma ~0, gecikme 0 -> etkisiz. realistic'te sensor_model gecikmesi 50 ms.
    out.append(Node(package='mergen_localization', executable='imu_bias.py', output='screen',
                    parameters=[{'use_sim_time': True}], remappings=[('/imu', R('/imu'))]))
    out.append(Node(package='mergen_localization', executable='gps_stamp_fix.py', output='screen',
                    parameters=[{'use_sim_time': True, 'latency': 0.05 if real else 0.0}],
                    remappings=[('/gps/fix', R('/gps/fix'))]))
    out.append(Node(package='mergen_localization', executable='wheel_odometry.py',
                    parameters=[{'use_sim_time': True}], output='screen',
                    remappings=[('/joint_states', R('/joint_states'))]))
    for name, topic in (('ekf_local', '/odometry/local'), ('ekf_global', '/odometry/global')):
        out.append(Node(package='robot_localization', executable='ekf_node', name=name,
                        parameters=[params], output='screen',
                        remappings=[('odometry/filtered', topic), ('/imu', '/imu/corrected')]))
    out.append(Node(package='mergen_localization', executable='gps_heading.py',
                    parameters=[{'use_sim_time': True, 'odom_topic': '/odometry/global'}],
                    remappings=[('/gps/fix', '/gps/fix_corrected')], output='screen'))
    out.append(Node(package='robot_localization', executable='navsat_transform_node',
                    name='navsat_transform', parameters=[params],
                    remappings=[('imu', '/imu/heading'), ('imu/data', '/imu/heading'),
                                ('gps/fix', '/gps/fix_corrected'),
                                ('odometry/filtered', '/odometry/global'),
                                ('odometry/gps', '/odometry/gps'),
                                ('gps/filtered', '/gps/filtered')],
                    output='screen'))
    return out


def generate_launch_description():
    loc_share = get_package_share_directory('mergen_localization')
    sim_share = get_package_share_directory('cart_sim')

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
        DeclareLaunchArgument('realistic', default_value='false',
                              description='true: sensor_model.py ile gercekci sensor hatalari'),
        DeclareLaunchArgument('gps_schedule', default_value='0:FIX',
                              description='GPS durum tablosu "t:FIX|FLOAT|SINGLE|NORTK|NONE,..." (realistic)'),
        DeclareLaunchArgument('seed', default_value='1',
                              description='sensor_model rastgele tohumu: farkli kosu = farkli hata yonu'),
        sim, OpaqueFunction(function=nodes), *evals])
