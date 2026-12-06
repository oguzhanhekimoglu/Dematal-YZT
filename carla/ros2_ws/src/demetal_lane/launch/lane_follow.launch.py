from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration as L, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    args = [
        DeclareLaunchArgument('host', default_value='127.0.0.1'),
        DeclareLaunchArgument('port', default_value='2000'),
        DeclareLaunchArgument('vehicle', default_value='vehicle.demetal.robotaksi',
                              description='vehicle.demetal.robotaksi | vehicle.beemobs.bee1'),
        DeclareLaunchArgument('spawn', default_value='-0.31,1.24,139', description='x,y,yaw'),
        DeclareLaunchArgument('lane', default_value='false',
                              description='true -> lane_follow serit algilama dugumunu de baslat (varsayilan false: ayri modul)'),
        DeclareLaunchArgument('detector', default_value='osm', description='yolo | cv | osm'),
        DeclareLaunchArgument('kp', default_value='0.12', description='derece/piksel'),
        DeclareLaunchArgument('dingil_m', default_value='auto',
                              description='Dingil mesafesi m (auto: /demetal/arac_olculeri, yoksa 1.50)'),
        DeclareLaunchArgument('kamera_arka_aks_m', default_value='auto',
                              description='Kamera - arka aks x mesafesi m (auto: /demetal/arac_olculeri, yoksa 1.70)'),
        DeclareLaunchArgument('aci_kazanc', default_value='1.0',
                              description='osm Pure Pursuit direksiyon kazanci (varsayilan 1.0, eski 1.85)'),
        DeclareLaunchArgument('max_angle', default_value='auto',
                              description='Maks direksiyon acisi deg (auto: /demetal/arac_olculeri max_steer_deg, yoksa 25.0)'),
        DeclareLaunchArgument('show', default_value='true'),
        DeclareLaunchArgument('conf', default_value='0.4',
                              description='YOLO eşiği (sim için 0.4, gerçek kamerada Talos 0.6)'),
        DeclareLaunchArgument('point_mode', default_value='mask', description='mask | box (Talos)'),
        DeclareLaunchArgument('sensors', default_value='auto',
                              description='auto (beemobs -> bee1) | bee1 | none'),
        DeclareLaunchArgument('lane_camera', default_value='auto',
                              description='auto (bee1 -> zed) | zed | front'),
        DeclareLaunchArgument('control', default_value='ortak',
                              description='Kopru adaptor modu: ortak (/arac/komut) | dur | klavye | kumanda'),
        DeclareLaunchArgument('on_uc_ofset_m', default_value='auto',
                              description='Arka aks -> arac on ucu mesafesi (auto | sayi m)'),
        DeclareLaunchArgument('joy_dev', default_value='auto', description='auto | /dev/input/eventN'),
        # [Demetal-YZT] false: kusursuz map->base_link TF yayinlanmaz (bizim EKF calisirken)
        DeclareLaunchArgument('publish_tf', default_value='true'),
        # [Demetal-YZT] Bee1 GNSS: varsayilan Xsens benzeri 1,5 m beyaz gurultu, 4 Hz. Bizim zincir hatayi
        # kendisi ekler (sensor_model NORTK) -> gnss_sigma:=0.0 gnss_hz:=10.0
        DeclareLaunchArgument('gnss_sigma', default_value='1.5'),
        DeclareLaunchArgument('gnss_hz', default_value='4.0'),
        DeclareLaunchArgument('ideal_algi', default_value='false',
                              description='true -> CARLA dunyasindan /algi/gt/* (vision_msgs) yayinla'),
        DeclareLaunchArgument('test_engeller', default_value='',
                              description='Baslangicta spawn edilecek ENU test engelleri: "x,y,yaw_deg,tur;..."'),
    ]
    bridge = Node(package='demetal_lane', executable='carla_bridge', output='screen', parameters=[{
        'host': ParameterValue(L('host'), value_type=str),
        'port': ParameterValue(L('port'), value_type=int),
        'vehicle': ParameterValue(L('vehicle'), value_type=str),
        'spawn': ParameterValue(L('spawn'), value_type=str),
        'sensors': ParameterValue(L('sensors'), value_type=str),
        'lane_camera': ParameterValue(L('lane_camera'), value_type=str),
        'control': ParameterValue(L('control'), value_type=str),
        'joy_dev': ParameterValue(L('joy_dev'), value_type=str),
        'on_uc_ofset_m': ParameterValue(L('on_uc_ofset_m'), value_type=str),
        'publish_tf': ParameterValue(L('publish_tf'), value_type=bool),
        'gnss_sigma': ParameterValue(L('gnss_sigma'), value_type=float),
        'gnss_hz': ParameterValue(L('gnss_hz'), value_type=float),
        'ideal_algi': ParameterValue(L('ideal_algi'), value_type=bool),
        'test_engeller': ParameterValue(L('test_engeller'), value_type=str)}])
    lane = Node(package='demetal_lane', executable='lane_follow', output='screen', parameters=[{
        'detector': ParameterValue(L('detector'), value_type=str),
        'kp': ParameterValue(L('kp'), value_type=float),
        'show': ParameterValue(L('show'), value_type=bool),
        'conf': ParameterValue(L('conf'), value_type=float),
        'point_mode': ParameterValue(L('point_mode'), value_type=str),
        'dingil_m': ParameterValue(L('dingil_m'), value_type=str),
        'kamera_arka_aks_m': ParameterValue(L('kamera_arka_aks_m'), value_type=str),
        'aci_kazanc': ParameterValue(L('aci_kazanc'), value_type=float),
        'max_angle': ParameterValue(L('max_angle'), value_type=str)}],
        condition=IfCondition(PythonExpression(["'", L('lane'), "'.lower() == 'true'"])))
    return LaunchDescription(args + [bridge, lane])
