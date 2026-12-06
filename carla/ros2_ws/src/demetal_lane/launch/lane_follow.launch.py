from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration as L, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    args = [
        DeclareLaunchArgument('host', default_value='127.0.0.1'),
        DeclareLaunchArgument('port', default_value='2000'),
        DeclareLaunchArgument('vehicle', default_value='vehicle.demetal.robotaksi',
                              description='vehicle.demetal.robotaksi | vehicle.beemobs.bee1'),
        DeclareLaunchArgument('spawn', default_value='-0.31,1.24,139', description='x,y,yaw'),
        DeclareLaunchArgument('lane', default_value='true', description='false -> yalnız carla_bridge'),
        DeclareLaunchArgument('detector', default_value='osm', description='yolo | cv | osm'),
        DeclareLaunchArgument('target_speed', default_value='3.0', description='m/s'),
        DeclareLaunchArgument('kp', default_value='0.12', description='derece/piksel'),
        DeclareLaunchArgument('show', default_value='true'),
        DeclareLaunchArgument('conf', default_value='0.4', description='YOLO eşiği (sim için 0.4, gerçek kamerada Talos 0.6)'),
        DeclareLaunchArgument('point_mode', default_value='mask', description='mask | box (Talos)'),
        DeclareLaunchArgument('sensors', default_value='auto',
                              description='auto (beemobs -> bee1) | bee1 | none'),
        DeclareLaunchArgument('lane_camera', default_value='auto',
                              description='auto (bee1 -> zed) | zed | front'),
        DeclareLaunchArgument('control', default_value='otonom',
                              description='otonom (şerit takibi sürer) | waypoint (yalnız rota takibi, şerit düğümü açılmaz) | '
                                          'kumanda (Beemobs kumandası) | harici (köprü sürmez)'),
        DeclareLaunchArgument('rota', default_value='ucuncutur',
                              description='control:=waypoint rotası: rotalar/<ad>.geojson (ucuncutur | birincitur | ikincitur | ornek_sartname_bicimi) ya da tam yol'),
        DeclareLaunchArgument('on_uc_ofset_m', default_value='auto',
                              description='Son noktanin on ucla bitmesi icin rota sonu kisaltma ofseti (auto | sayi m)'),
        DeclareLaunchArgument('joy_dev', default_value='auto', description='auto | /dev/input/eventN'),
        # [Demetal-YZT] false: kusursuz map->base_link TF yayinlanmaz (bizim EKF calisirken)
        DeclareLaunchArgument('publish_tf', default_value='true'),
        DeclareLaunchArgument('plan_yayinla', default_value='false',
                              description='true: koprunun /plan yayinini ac (varsayilan false: mergen_planlama yayinlar)'),
        DeclareLaunchArgument('baslangic_bekleme_s', default_value='0.0', description='waypoint: start bekleme (sim s)'),
        # [Demetal-YZT] Bee1 GNSS: varsayilan Xsens benzeri 1,5 m beyaz gurultu, 4 Hz. Bizim zincir hatayi
        # kendisi ekler (sensor_model NORTK) -> gnss_sigma:=0 gnss_hz:=10
        DeclareLaunchArgument('gnss_sigma', default_value='1.5'),
        DeclareLaunchArgument('gnss_hz', default_value='4.0'),
    ]
    bridge = Node(package='demetal_lane', executable='carla_bridge', output='screen', parameters=[{
        'host': L('host'), 'port': L('port'), 'target_speed': L('target_speed'),
        'vehicle': L('vehicle'), 'spawn': L('spawn'),
        'sensors': L('sensors'), 'lane_camera': L('lane_camera'),
        'control': L('control'), 'joy_dev': L('joy_dev'), 'rota': L('rota'),
        'on_uc_ofset_m': L('on_uc_ofset_m'),
        'publish_tf': L('publish_tf'), 'plan_yayinla': L('plan_yayinla'),
        'baslangic_bekleme_s': L('baslangic_bekleme_s'),
        'gnss_sigma': L('gnss_sigma'), 'gnss_hz': L('gnss_hz')}])
    lane = Node(package='demetal_lane', executable='lane_follow', output='screen', parameters=[{
        'detector': L('detector'), 'kp': L('kp'), 'show': L('show'),
        'conf': L('conf'), 'point_mode': L('point_mode')}], condition=IfCondition(PythonExpression(
        ["'", L('lane'), "'.lower() == 'true' and '", L('control'), "' != 'waypoint'"])))
    return LaunchDescription(args + [bridge, lane])
