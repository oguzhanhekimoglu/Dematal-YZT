"""GEOJSON hedef testi: GPS'li Dual-EKF (gps_test) + geojson_goals + goal_eval.

  ros2 launch mergen_localization goals_test.launch.py
  (ayri terminal)  ros2 run mergen_localization drive_pattern.py --ros-args -p use_sim_time:=true

Varsayilan hedefler: config/test_goals_flat.geojson (yaw 0 baslangicli standart rota uzerinde 5 nokta).
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('mergen_localization')
    goals = LaunchConfiguration('goals')
    gps = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'gps_test.launch.py')),
        launch_arguments={'gui': LaunchConfiguration('gui'), 'rviz': LaunchConfiguration('rviz'),
                          'yaw': '0.0'}.items())
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('goals', default_value=os.path.join(share, 'config', 'test_goals_flat.geojson')),
        DeclareLaunchArgument('eval_duration', default_value='0.0',
                              description='>0: goal_eval bu kadar sim saniyesi sonra raporlayip cikar'),
        gps,
        Node(package='mergen_localization', executable='geojson_goals.py', output='screen',
             parameters=[{'use_sim_time': True, 'geojson_file': goals}]),
        Node(package='mergen_localization', executable='goal_eval.py', output='screen',
             parameters=[{'use_sim_time': True, 'geojson_file': goals,
                          'duration': LaunchConfiguration('eval_duration')}]),
    ])
