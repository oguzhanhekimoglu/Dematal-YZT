"""TALOS cart simulasyonu - ROS 2 Humble + Gazebo 11.

Kullanim:
  ros2 launch cart_sim cart_sim.launch.py
  ros2 launch cart_sim cart_sim.launch.py use_lidar:=true rviz:=false
  ros2 launch cart_sim cart_sim.launch.py publish_gt_tf:=false   # kendi EKF'in TF yayinlayacaksa

ROS 1 cart_sim.launch karsiliklari:
  gazebo_ros/empty_world.launch -> gazebo_ros/gazebo.launch.py
  spawn_model                   -> spawn_entity.py
  odom_tf_broadcaster.py        -> ayni (ROS 2 portu), odom->base_link (ground truth)
  fake_localization             -> static_transform_publisher map->odom (birim donusum)
  rviz                          -> rviz2
"""
import os

from ament_index_python.packages import get_package_share_directory, get_package_prefix
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            SetEnvironmentVariable)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _prepend_env(name, *paths):
    old = os.environ.get(name, '')
    return os.pathsep.join([p for p in (*paths, old) if p])


def generate_launch_description():
    pkg_share = get_package_share_directory('cart_sim')
    pkg_prefix = get_package_prefix('cart_sim')

    use_lidar = LaunchConfiguration('use_lidar')
    use_depth = LaunchConfiguration('use_depth')
    use_front_camera = LaunchConfiguration('use_front_camera')
    world = LaunchConfiguration('world')

    args = [
        DeclareLaunchArgument('world', default_value=os.path.join(pkg_share, 'worlds', 'senaryo2.world')),
        DeclareLaunchArgument('gui', default_value='true', description='gzclient penceresi'),
        DeclareLaunchArgument('paused', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('use_lidar', default_value='false',
                              description='VLP-16 (ros-humble-velodyne-* paketleri gerekir)'),
        DeclareLaunchArgument('use_depth', default_value='true'),
        DeclareLaunchArgument('use_front_camera', default_value='true'),
        DeclareLaunchArgument('zed_width', default_value='1280', description='ZED stereo genislik (640 = VGA benzeri)'),
        DeclareLaunchArgument('zed_height', default_value='720'),
        DeclareLaunchArgument('publish_gt_tf', default_value='true',
                              description='odom->base_link TF\'ini ground truth\'tan yayinla'),
        DeclareLaunchArgument('publish_map_tf', default_value='true',
                              description='map->odom birim TF (fake_localization yerine)'),
        # Orijinal spawn noktasi (ROS 1 launch'tan)
        DeclareLaunchArgument('x', default_value='-14.935761'),
        DeclareLaunchArgument('y', default_value='-34.031181'),
        DeclareLaunchArgument('z', default_value='7.7'),
        DeclareLaunchArgument('yaw', default_value='-0.016072'),
    ]

    # Gazebo'nun model://, package:// ve plugin'leri bulabilmesi icin
    env = [
        SetEnvironmentVariable('GAZEBO_MODEL_PATH', _prepend_env(
            'GAZEBO_MODEL_PATH',
            os.path.join(pkg_share, 'models'),            # model://senaryo2, golf...
            os.path.dirname(pkg_share),                   # package://cart_sim/...
            '/opt/ros/humble/share',                      # package://velodyne_description/...
            '/usr/share/gazebo-11/models')),
        SetEnvironmentVariable('GAZEBO_PLUGIN_PATH', _prepend_env(
            'GAZEBO_PLUGIN_PATH', os.path.join(pkg_prefix, 'lib'))),
        SetEnvironmentVariable('GAZEBO_RESOURCE_PATH', _prepend_env(
            'GAZEBO_RESOURCE_PATH', '/usr/share/gazebo-11')),
    ]

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('gazebo_ros'), 'launch', 'gazebo.launch.py')),
        launch_arguments={
            'world': world,
            'verbose': 'true',
            'pause': LaunchConfiguration('paused'),
            'gui': LaunchConfiguration('gui'),
            # /clock 100 Hz (varsayilan 10 Hz, sim saatli zamanlayicilari 10 Hz'e kilitliyordu)
            'params_file': os.path.join(pkg_share, 'config', 'gazebo_params.yaml'),
        }.items(),
    )

    robot_description = ParameterValue(Command([
        'xacro ', PathJoinSubstitution([pkg_share, 'urdf', 'golf.urdf.xacro']),
        ' use_lidar:=', use_lidar,
        ' use_depth:=', use_depth,
        ' use_front_camera:=', use_front_camera,
        ' zed_width:=', LaunchConfiguration('zed_width'),
        ' zed_height:=', LaunchConfiguration('zed_height'),
    ]), value_type=str)

    rsp = Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
        output='screen')

    spawn = Node(
        package='gazebo_ros', executable='spawn_entity.py',
        arguments=['-topic', 'robot_description', '-entity', 'golf',
                   '-x', LaunchConfiguration('x'), '-y', LaunchConfiguration('y'),
                   '-z', LaunchConfiguration('z'), '-Y', LaunchConfiguration('yaw')],
        output='screen')

    gt_tf = Node(
        package='cart_sim', executable='odom_tf_broadcaster.py',
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('publish_gt_tf')),
        output='screen')

    map_tf = Node(
        package='tf2_ros', executable='static_transform_publisher',
        arguments=['--frame-id', 'map', '--child-frame-id', 'odom'],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('publish_map_tf')))

    rviz = Node(
        package='rviz2', executable='rviz2',
        arguments=['-d', os.path.join(pkg_share, 'rviz', 'cart.rviz')],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('rviz')),
        output='screen')

    return LaunchDescription(args + env + [gazebo, rsp, spawn, gt_tf, map_tf, rviz])
