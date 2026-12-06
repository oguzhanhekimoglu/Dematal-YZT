"""Bizim lokalizasyon zinciri CARLA'da (Bilisim Vadisi). Gazebo'daki gps_test.launch.py'nin karsiligi.

Once CARLA sunucusu + adaptor kopru (kusursuz TF KAPALI, Bee1 sensorleri ACIK):
  carla/calistir.sh control:=dur lane:=false sensors:=bee1 publish_tf:=false gnss_sigma:=0.0 gnss_hz:=10.0
Sonra lokalizasyon + ortak planlama/kontrol + davranis agaci (baslangic beklemesi >= 12 s ve yon arama agacta):
  ros2 launch mergen_localization carla_lokalizasyon.launch.py [gps:=false] [gps_schedule:=0:NORTK]
  (Not: RTK aracimizda YOK; gps_schedule:=0:FIX yalniz eski kosularla karsilastirma icindir.)
  ros2 run mergen_localization geojson_goals.py --ros-args -p geojson_file:=carla/ros2_ws/src/demetal_lane/rotalar/ucuncutur.geojson -p use_sim_time:=true
  ros2 launch mergen_kontrol ortak_kontrol.launch.py sim:=carla
  ros2 launch mergen_davranis davranis_agaci.launch.py sim:=carla uygulayici:=ortak tum_gorevler_gecis:=true
Kopruye GPS icin mutlaka float `gnss_sigma:=0.0 gnss_hz:=10.0` ver (hatayi `sensor_model` ekler).

Zincir (Gazebo ile ayni dugumler):
  /demetal/odom (kusursuz) --carla_adaptor--> /joint_states --sensor_model--> /real/joint_states --wheel_odometry--> /wheel/odometry
  /imu/data (CARLA Xsens) --sensor_model (jiro sapmasi, olcek)--> /real/imu --imu_bias--> /imu/corrected
  ekf_local: teker + IMU -> /odometry/local, TF odom -> base_link
  gps: /gnss --sensor_model--> /real/gps/fix --gps_stamp_fix--> gps_heading (datum, 15 m) + navsat -> ekf_global (map -> odom)
TF: base_link -> xsens_imu vb. koprunun Bee1 modulunden (statik). Saat: koprunun /clock'u (sim saati).
Degerlendirme: /demetal/odom = gercek konum (GT), err_record.py ile (remap /base_pose_ground_truth).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def nodes(context):
    gps = LaunchConfiguration('gps').perform(context).lower() in ('true', '1')
    params = os.path.join(get_package_share_directory('mergen_localization'), 'config', 'dual_ekf.yaml')
    sim = {'use_sim_time': True}
    out = [
        Node(package='mergen_localization', executable='carla_adaptor.py', output='screen', parameters=[sim]),
        # Gazebo'daki gercekci sensor modeli: teker yaricap olcegi + 2000 PPR, jiro sapmasi/olcek/gurultu.
        # IMU girdisi CARLA Xsens (/imu/data). GPS girdisi CARLA /gnss (gps:=true iken kullanilir).
        Node(package='mergen_localization', executable='sensor_model.py', output='screen',
             parameters=[sim, {'seed': int(LaunchConfiguration('seed').perform(context)),
                               'gps_schedule': LaunchConfiguration('gps_schedule').perform(context)}],
             remappings=[('/imu', '/imu/data'), ('/gps/fix', '/gnss')]),
        Node(package='mergen_localization', executable='imu_bias.py', output='screen',
             parameters=[sim], remappings=[('/imu', '/real/imu')]),
        Node(package='mergen_localization', executable='wheel_odometry.py', output='screen',
             parameters=[sim], remappings=[('/joint_states', '/real/joint_states')]),
        Node(package='robot_localization', executable='ekf_node', name='ekf_local', output='screen',
             parameters=[params], remappings=[('odometry/filtered', '/odometry/local'), ('/imu', '/imu/corrected')]),
    ]
    if gps:
        # Gazebo gps_test.launch.py ile ayni: GPS damga duzeltmesi -> yon tespiti (datum modu) -> navsat -> global EKF.
        # /gnss (CARLA, gurultusuz: kopruye gnss_sigma:=0.0) --sensor_model (NORTK ~0,8 m + 50 ms gecikme)--> /real/gps/fix
        kal = LaunchConfiguration('gps_kalibrasyon').perform(context).lower() in ('true', '1')
        if kal:
            # Bilinen noktada ofset: start'ta dururken GPS kaymasini olc, cikar. Sim'de "bilinen nokta" =
            # CARLA'nin gurultusuz /gnss'i (kopru gnss_sigma:=0.0). Gercek aracta ref_lat/ref_lon parametresi.
            out.append(Node(package='mergen_localization', executable='gps_ofset_kalibrasyon.py', output='screen',
                            parameters=[sim, {'ref_topic': '/gnss'}], remappings=[('/gps/fix', '/real/gps/fix')]))
        out += [
            Node(package='mergen_localization', executable='gps_stamp_fix.py', output='screen',
                 parameters=[sim, {'latency': 0.05}],
                 remappings=[('/gps/fix', '/gps/fix_kal' if kal else '/real/gps/fix')]),
            Node(package='robot_localization', executable='ekf_node', name='ekf_global', output='screen',
                 parameters=[params], remappings=[('odometry/filtered', '/odometry/global'), ('/imu', '/imu/corrected')]),
            Node(package='mergen_localization', executable='gps_heading.py', output='screen',
                 parameters=[sim, {'odom_topic': '/odometry/global'}], remappings=[('/gps/fix', '/gps/fix_corrected')]),
            Node(package='robot_localization', executable='navsat_transform_node', name='navsat_transform',
                 parameters=[params], output='screen',
                 remappings=[('imu', '/imu/heading'), ('imu/data', '/imu/heading'), ('gps/fix', '/gps/fix_corrected'),
                             ('odometry/filtered', '/odometry/global'), ('odometry/gps', '/odometry/gps'),
                             ('gps/filtered', '/gps/filtered')]),
        ]
    return out


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('gps', default_value='true', description='false: yalniz yerel EKF (IMU + teker)'),
        DeclareLaunchArgument('seed', default_value='1'),
        DeclareLaunchArgument('gps_kalibrasyon', default_value='false',
                              description='true: start\'ta bilinen noktaya gore GPS kaymasini olc ve cikar'),
        DeclareLaunchArgument('gps_schedule', default_value='0:NORTK',
                              description='Varsayilan 0:NORTK (RTK aracimizda YOK, ~0,8 m ilintili; 0:FIX yalniz karsilastirma)'),
        OpaqueFunction(function=nodes)])
