"""Gazebo Visual SLAM (RTAB-Map stereo gorsel odometri + haritalama/lokalizasyon).

Sim'i BASLATMAZ; calisan cart_sim'e (tercihen senaryo2.world; flat.world'de doku yok) baglanir.
  Once cart_sim:
    ros2 launch cart_sim cart_sim.launch.py
    (veya EKF ile birlikte: publish_gt_tf:=false publish_map_tf:=false)
  Sonra bu launch:
    ros2 launch mergen_localization gazebo_vslam.launch.py

Zincir:
  /zed2/stereo/{left,right}/{image_raw,camera_info}
    --[stereo_info_fix.py]--> /zed2/fix/{left,right}/{image_raw,camera_info} (P[3] ve sag frame_id duzeltilmis)
    --[rtabmap_odom/stereo_odometry (publish_tf:=false)]--> /vo, /rtabmap/odom_info
    --[rtabmap_slam/rtabmap (map_frame_id:=vslam_map)]--> /rtabmap/info, TF vslam_map -> vo_odom

TF notu:
  stereo_odometry TF yayinlamaz (publish_tf:=false); odom -> base_link'in tek yayincisi
  EKF (ekf_local) ya da GT (odom_tf_broadcaster) olarak kalir. rtabmap_slam ise kendi
  ayri cercevesinde (vslam_map -> vo_odom) dongu kapatma/konum bulma duzeltmesini yayinlar.
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def nodes(context):
    """Calisan Gazebo sim'ine baglanan stereo_info_fix + RTAB-Map VSLAM dugumleri."""
    loc = LaunchConfiguration('localization').perform(context).lower() in ('true', '1')
    db_path = os.path.expanduser(LaunchConfiguration('database_path').perform(context))
    baseline = float(LaunchConfiguration('baseline').perform(context))
    extra_args = LaunchConfiguration('args').perform(context).split()

    sim = {'use_sim_time': True}
    stereo_remaps = [
        ('left/image_rect', '/zed2/fix/left/image_raw'),
        ('right/image_rect', '/zed2/fix/right/image_raw'),
        ('left/camera_info', '/zed2/fix/left/camera_info'),
        ('right/camera_info', '/zed2/fix/right/camera_info'),
        ('odom', '/vo'),
    ]

    fix_node = Node(
        package='mergen_localization',
        executable='stereo_info_fix.py',
        name='stereo_info_fix',
        output='screen',
        parameters=[sim, {'baseline': baseline}],
    )

    stereo_odom = Node(
        package='rtabmap_odom',
        executable='stereo_odometry',
        name='stereo_odometry',
        namespace='rtabmap',
        output='screen',
        emulate_tty=True,
        parameters=[sim, {
            'frame_id': 'base_link',
            'odom_frame_id': 'vo_odom',
            'publish_tf': False,
            'wait_for_transform': 0.2,
            'wait_imu_to_init': False,
            'always_check_imu_tf': True,
            'approx_sync': False,
            'topic_queue_size': 10,
            'sync_queue_size': 10,
            'qos': 1,
            'qos_camera_info': 1,
            'subscribe_rgbd': False,
            'always_process_most_recent_frame': True,
        }],
        remappings=stereo_remaps,
    )

    rtabmap_kwargs = {
        'package': 'rtabmap_slam',
        'executable': 'rtabmap',
        'name': 'rtabmap',
        'namespace': 'rtabmap',
        'output': 'screen',
        'emulate_tty': True,
        'parameters': [sim, {
            'subscribe_depth': False,
            'subscribe_rgbd': False,
            'subscribe_rgb': False,
            'subscribe_stereo': True,
            'subscribe_scan': False,
            'subscribe_scan_cloud': False,
            'subscribe_user_data': False,
            'subscribe_odom_info': True,
            'frame_id': 'base_link',
            'map_frame_id': 'vslam_map',
            'odom_frame_id': '',
            'publish_tf': True,
            'odom_sensor_sync': True,
            'wait_for_transform': 0.2,
            'database_path': db_path,
            'approx_sync': False,
            'topic_queue_size': 10,
            'sync_queue_size': 10,
            'qos_image': 1,
            'qos_camera_info': 1,
            'qos_odom': 1,
            'Mem/IncrementalMemory': 'false' if loc else 'true',
            'Mem/InitWMWithAllNodes': 'true' if loc else 'false',
        }],
        'remappings': stereo_remaps,
    }
    if extra_args:
        rtabmap_kwargs['arguments'] = extra_args
    rtabmap_node = Node(**rtabmap_kwargs)

    return [fix_node, stereo_odom, rtabmap_node]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'localization', default_value='false',
            description='false: yeni harita cikar (SLAM); true: kayitli haritada konum bul',
        ),
        DeclareLaunchArgument(
            'database_path', default_value='~/.ros/rtabmap.db',
            description='RTAB-Map veritabani (.db) yolu',
        ),
        DeclareLaunchArgument(
            'baseline', default_value='0.12',
            description='ZED2 stereo taban mesafesi (m)',
        ),
        DeclareLaunchArgument(
            'args', default_value='',
            description='rtabmap dugumune ek argumanlar (orn. "-d" ile onceki veritabanini sil)',
        ),
        OpaqueFunction(function=nodes),
    ])
