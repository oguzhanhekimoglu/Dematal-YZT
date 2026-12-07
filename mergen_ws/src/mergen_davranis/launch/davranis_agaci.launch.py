"""mergen_davranis dugumu icin launch dosyasi (CARLA veya Gazebo).

Ornekler:
  ros2 launch mergen_davranis davranis_agaci.launch.py
  ros2 launch mergen_davranis davranis_agaci.launch.py sim:=gazebo groot:=true
  ros2 launch mergen_davranis davranis_agaci.launch.py sim:=carla surus_modu:=hibrit geojson:=/yol/ucuncutur.geojson
"""
import os

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _varsayilan_geojson(sim):
    if sim == 'arac':
        return ''
    if sim == 'gazebo':
        try:
            return os.path.join(
                get_package_share_directory('mergen_localization'),
                'config',
                'test_goals_flat.geojson',
            )
        except PackageNotFoundError:
            return ''
    try:
        return os.path.join(
            get_package_share_directory('demetal_lane'),
            'rotalar',
            'ucuncutur.geojson',
        )
    except PackageNotFoundError:
        return ''


def _dugum_olustur(context):
    sim = LaunchConfiguration('sim').perform(context).strip().lower()
    if sim not in ('carla', 'gazebo', 'arac'):
        raise RuntimeError(f"Gecersiz sim argumani: {sim!r} (beklenen: carla | gazebo | arac)")

    geojson = LaunchConfiguration('geojson').perform(context).strip()
    if geojson in ('', 'auto'):
        geojson = _varsayilan_geojson(sim)

    on_uc_str = LaunchConfiguration('on_uc_ofset_m').perform(context).strip()
    if on_uc_str in ('', 'auto'):
        on_uc = '2.082' if sim == 'gazebo' else ('1.50' if sim == 'arac' else 'auto')
    else:
        on_uc = str(float(on_uc_str))

    use_sim_time = LaunchConfiguration('use_sim_time').perform(context).lower() in ('true', '1')
    groot = LaunchConfiguration('groot').perform(context).lower() in ('true', '1')
    groot_port = int(LaunchConfiguration('groot_port').perform(context))
    surus_modu = LaunchConfiguration('surus_modu').perform(context).strip()
    uygulayici = LaunchConfiguration('uygulayici').perform(context).strip().lower()
    if uygulayici not in ('kopru', 'ortak'):
        raise RuntimeError(f"Gecersiz uygulayici argumani: {uygulayici!r} (beklenen: kopru | ortak)")
    rota_adi = LaunchConfiguration('rota_adi').perform(context).strip()
    if rota_adi == 'auto':
        if sim == 'carla' and geojson.endswith('.geojson'):
            rota_adi = os.path.splitext(os.path.basename(geojson))[0]
        else:
            rota_adi = 'ucuncutur' if sim == 'carla' else ''
    gorev_turleri = LaunchConfiguration('gorev_turleri').perform(context).strip()
    varsayilan_gorev_turu = LaunchConfiguration('varsayilan_gorev_turu').perform(context).strip()
    tum_gorevler_gecis = LaunchConfiguration('tum_gorevler_gecis').perform(context).lower() in ('true', '1')
    agac_dosyasi = LaunchConfiguration('agac_dosyasi').perform(context).strip()
    baslangic_bekleme_s = float(LaunchConfiguration('baslangic_bekleme_s').perform(context))
    gps_kullan = LaunchConfiguration('gps_kullan').perform(context).lower() in ('true', '1')
    algi_kaynagi = LaunchConfiguration('algi_kaynagi').perform(context).strip().lower()
    if algi_kaynagi not in ('gercek', 'gt'):
        raise RuntimeError(f"Gecersiz algi_kaynagi argumani: {algi_kaynagi!r} (beklenen: gercek | gt)")
    yanal_sinir_m = float(LaunchConfiguration('yanal_sinir_m').perform(context))
    gecis_yanal_sinir_m = float(LaunchConfiguration('gecis_yanal_sinir_m').perform(context))

    return [
        Node(
            package='mergen_davranis',
            executable='davranis_agaci',
            name='davranis_agaci',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'agac_dosyasi': agac_dosyasi,
                'geojson': geojson,
                'on_uc_ofset_m': on_uc,
                'surus_modu': surus_modu,
                'uygulayici': uygulayici,
                'rota_adi': rota_adi,
                'gorev_turleri': gorev_turleri,
                'varsayilan_gorev_turu': varsayilan_gorev_turu,
                'tum_gorevler_gecis': tum_gorevler_gecis,
                'baslangic_bekleme_s': baslangic_bekleme_s,
                'gps_kullan': gps_kullan,
                'algi_kaynagi': algi_kaynagi,
                'yanal_sinir_m': yanal_sinir_m,
                'gecis_yanal_sinir_m': gecis_yanal_sinir_m,
                'groot_etkin': groot,
                'groot_port': groot_port,
            }],
        )
    ]


def generate_launch_description():
    share = get_package_share_directory('mergen_davranis')
    varsayilan_agac = os.path.join(share, 'agaclar', 'yarisma.xml')

    return LaunchDescription([
        DeclareLaunchArgument(
            'sim',
            default_value='carla',
            description='Simulator/platform secimi: carla | gazebo | arac (on_uc_ofset_m ve varsayilan geojson secer)',
        ),
        DeclareLaunchArgument(
            'geojson',
            default_value='auto',
            description='GEOJSON gorev dosyasi (auto: sim secimine gore varsayilan)',
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Sim saati (/clock) kullanimi',
        ),
        DeclareLaunchArgument(
            'surus_modu',
            default_value='waypoint',
            description='Aktif surus modu: waypoint | hibrit',
        ),
        DeclareLaunchArgument(
            'uygulayici',
            default_value='ortak',
            description='Komut uygulayicisi: ortak (/arac/komut, varsayilan) | kopru',
        ),
        DeclareLaunchArgument(
            'rota_adi',
            default_value='auto',
            description='Kopruye gonderilecek rota adi (auto: carla ucuncutur / geojson adi; bos: yalniz mod)',
        ),
        DeclareLaunchArgument(
            'gorev_turleri',
            default_value='',
            description='Gorev turleri eslemesi (or. "gorev_1:yolcu,gorev_2:gecis")',
        ),
        DeclareLaunchArgument(
            'varsayilan_gorev_turu',
            default_value='yolcu',
            description='gorev_turleri disindaki gorevler icin varsayilan tur: yolcu | gecis',
        ),
        DeclareLaunchArgument(
            'tum_gorevler_gecis',
            default_value='false',
            description='true: yolcu*/durak* ve aciklama dahil tum gorev noktalarini gecis say (rota modu)',
        ),
        DeclareLaunchArgument(
            'groot',
            default_value='true',
            description='Groot2Publisher etkinlestirme',
        ),
        DeclareLaunchArgument(
            'groot_port',
            default_value='1667',
            description='Groot2 ZMQ sunucu portu',
        ),
        DeclareLaunchArgument(
            'on_uc_ofset_m',
            default_value='auto',
            description='base_link -> front_tip mesafesi (auto: carla /demetal/arac_olculeri veya 2.10, gazebo 2.082)',
        ),
        DeclareLaunchArgument(
            'agac_dosyasi',
            default_value=varsayilan_agac,
            description='Yuklenecek BehaviorTree.CPP v4 XML dosyasi',
        ),
        DeclareLaunchArgument(
            'baslangic_bekleme_s',
            default_value='12.0',
            description='Ilk konum mesajindan itibaren IMU bias ve duran GPS bekleme suresi (s)',
        ),
        DeclareLaunchArgument(
            'gps_kullan',
            default_value='true',
            description='true: bekleme sonrasi /odometry/gps gelene kadar yon_arama; false: dogrudan hazir',
        ),
        DeclareLaunchArgument(
            'algi_kaynagi',
            default_value='gercek',
            description='Algi kaynagi: gercek (/algi/*) | gt (/algi/gt/*)',
        ),
        DeclareLaunchArgument(
            'yanal_sinir_m',
            default_value='1.75',
            description='Gorev noktasi varis yanal tolerans siniri (m)',
        ),
        DeclareLaunchArgument(
            'gecis_yanal_sinir_m',
            default_value='5.0',
            description='Gecildi/vardi tespiti yanal siniri (m); ustunde hedef kacirildi sayilir',
        ),
        OpaqueFunction(function=_dugum_olustur),
    ])
