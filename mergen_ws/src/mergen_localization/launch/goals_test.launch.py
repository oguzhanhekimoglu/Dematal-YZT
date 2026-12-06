"""GEOJSON hedef testi: GPS'li Dual-EKF (gps_test) + geojson_goals + goal_eval.

  ros2 launch mergen_localization goals_test.launch.py
  (ayri terminal)  ros2 run mergen_localization drive_pattern.py --ros-args -p use_sim_time:=true

Varsayilan hedefler: config/test_goals_flat.geojson (yaw 0 baslangicli standart rota uzerinde 5 nokta).
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('mergen_localization')
    goals = LaunchConfiguration('goals')
    gps = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'gps_test.launch.py')),
        launch_arguments={'gui': LaunchConfiguration('gui'), 'rviz': 'false',   # kendi RViz'imiz asagida
                          'yaw': '0.0', 'realistic': LaunchConfiguration('realistic'),
                          'gps_schedule': LaunchConfiguration('gps_schedule'),
                          'seed': LaunchConfiguration('seed')}.items())
    rviz = LaunchConfiguration('rviz')
    viz = [
        Node(package='rviz2', executable='rviz2', output='log', condition=IfCondition(rviz),
             arguments=['-d', os.path.join(share, 'rviz', 'localization.rviz')],
             parameters=[{'use_sim_time': True}]),
        # SADECE GORSELLESTIRME: GT (world cercevesi) tahminle ust uste gorunsun diye map == world.
        # Olculen fark ~0.1 deg / ~2 cm (err_analyze hizalamasi). Lokalizasyon bu TF'i kullanmaz.
        Node(package='tf2_ros', executable='static_transform_publisher', condition=IfCondition(rviz),
             arguments=['--frame-id', 'map', '--child-frame-id', 'world'],
             parameters=[{'use_sim_time': True}]),
    ]
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('goals', default_value=os.path.join(share, 'config', 'test_goals_flat.geojson')),
        DeclareLaunchArgument('eval_duration', default_value='0.0',
                              description='>0: goal_eval bu kadar sim saniyesi sonra raporlayip cikar'),
        DeclareLaunchArgument('realistic', default_value='false',
                              description='true: IMU ve teker de sensor_model ile bozulur (GPS her zaman NORTK varsayilanli)'),
        DeclareLaunchArgument('gps_schedule', default_value='0:NORTK',
                              description='GPS durum tablosu (varsayilan 0:NORTK; FIX/RTK aracimizda YOK, yalniz karsilastirma)'),
        DeclareLaunchArgument('seed', default_value='1'),
        # scoped grup: include'a verilen rviz:=false burada kalsin, bizim 'rviz' argumanimizi ezmesin
        GroupAction([gps], scoped=True),
        Node(package='mergen_localization', executable='geojson_goals.py', output='screen',
             parameters=[{'use_sim_time': True, 'geojson_file': goals}]),
        Node(package='mergen_localization', executable='goal_eval.py', output='screen',
             parameters=[{'use_sim_time': True, 'geojson_file': goals,
                          'duration': LaunchConfiguration('eval_duration')}]),
        *viz,
    ])
