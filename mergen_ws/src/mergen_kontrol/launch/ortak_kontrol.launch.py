"""Ortak planlama, yol takip ve adaptor baslaticisi (CARLA, Gazebo veya gercek arac).

Ornekler:
  ros2 launch mergen_kontrol ortak_kontrol.launch.py sim:=carla
  ros2 launch mergen_kontrol ortak_kontrol.launch.py sim:=carla geojson:=/yol/rota.geojson
  ros2 launch mergen_kontrol ortak_kontrol.launch.py sim:=gazebo
  ros2 launch mergen_kontrol ortak_kontrol.launch.py sim:=arac geojson:=/yol/rota.geojson use_sim_time:=false
"""
import os

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _varsayilan_geojson(sim: str) -> str:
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


def _varsayilan_graf(sim: str) -> str:
    if sim != 'carla':
        return ''
    try:
        return os.path.join(
            get_package_share_directory('mergen_planlama'),
            'haritalar',
            'gebze_yol_grafi.json',
        )
    except PackageNotFoundError:
        return ''


def _varsayilan_park_alani(sim: str) -> str:
    if sim != 'carla':
        return ''
    try:
        return os.path.join(
            get_package_share_directory('mergen_planlama'),
            'haritalar',
            'gebze_park_alani.json',
        )
    except PackageNotFoundError:
        return ''


def _dugum_olustur(context):
    sim = LaunchConfiguration('sim').perform(context).strip().lower()
    if sim not in ('carla', 'gazebo', 'arac'):
        raise RuntimeError(f"Gecersiz sim argumani: {sim!r} (beklenen: carla | gazebo | arac)")

    use_sim_time = LaunchConfiguration('use_sim_time').perform(context).lower() in ('true', '1')
    konum_topic = LaunchConfiguration('konum_topic').perform(context).strip()
    if konum_topic in ('', 'auto'):
        konum_topic = '/odometry/global'

    dingil_ham = LaunchConfiguration('dingil_m').perform(context).strip()
    if dingil_ham in ('', 'auto'):
        dingil_param = 'auto' if sim == 'carla' else (1.15 if sim == 'arac' else 1.60)
    else:
        dingil_param = float(dingil_ham)

    geojson = LaunchConfiguration('geojson').perform(context).strip()
    if geojson in ('', 'auto'):
        geojson = _varsayilan_geojson(sim)

    harita_grafi = LaunchConfiguration('harita_grafi').perform(context).strip()
    if harita_grafi == 'auto':
        harita_grafi = _varsayilan_graf(sim)

    park_alani = LaunchConfiguration('park_alani').perform(context).strip()
    if park_alani == 'auto':
        park_alani = _varsayilan_park_alani(sim)

    uzatma_m = float(LaunchConfiguration('uzatma_m').perform(context))
    aralik_m = float(LaunchConfiguration('aralik_m').perform(context))
    varsayilan_hiz = float(LaunchConfiguration('varsayilan_hiz').perform(context))
    max_steer_rad = float(LaunchConfiguration('max_steer_rad').perform(context))
    gazebo_hiz_topic = LaunchConfiguration('gazebo_hiz_topic').perform(context).strip()
    surus_kaynagi = LaunchConfiguration('surus_kaynagi').perform(context).strip().lower()
    serit_agirlik = float(LaunchConfiguration('serit_agirlik').perform(context))
    serit_guven_esik = float(LaunchConfiguration('serit_guven_esik').perform(context))
    serit_zaman_asimi_s = float(LaunchConfiguration('serit_zaman_asimi_s').perform(context))
    hibrit_max_fark_deg = float(LaunchConfiguration('hibrit_max_fark_deg').perform(context))
    yerel_planlama = LaunchConfiguration('yerel_planlama').perform(context).lower() in ('true', '1')
    algi_kaynagi = LaunchConfiguration('algi_kaynagi').perform(context).strip().lower()
    if algi_kaynagi not in ('gercek', 'gt'):
        raise RuntimeError(f"Gecersiz algi_kaynagi: {algi_kaynagi!r} (beklenen: gercek | gt)")
    engel_topic = LaunchConfiguration('engel_topic').perform(context).strip()
    if engel_topic in ('', 'auto'):
        # davranis_agaci ile ayni secim: gt -> CARLA ideal algi (/algi/gt/*), gercek -> /algi/*
        engel_topic = '/algi/gt/engeller' if algi_kaynagi == 'gt' else '/algi/engeller'
    plan_topic = LaunchConfiguration('plan_topic').perform(context).strip()
    if plan_topic in ('', 'auto'):
        plan_topic = '/plan_yerel' if yerel_planlama else '/plan'

    dugumler = [
        Node(
            package='mergen_planlama',
            executable='planlayici.py',
            name='planlayici',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'geojson': geojson,
                'harita_grafi': harita_grafi,
                'park_alani': park_alani,
                'engel_topic': engel_topic,
                'uzatma_m': uzatma_m,
                'aralik_m': aralik_m,
                'konum_topic': konum_topic,
            }],
        ),
    ]

    if yerel_planlama:
        dugumler.append(
            Node(
                package='mergen_planlama',
                executable='yerel_planlayici.py',
                name='yerel_planlayici',
                output='screen',
                parameters=[{
                    'use_sim_time': use_sim_time,
                    'konum_topic': konum_topic,
                    'engel_topic': engel_topic,
                }],
            )
        )

    if sim == 'gazebo':
        dugumler.append(
            Node(
                package='mergen_kontrol',
                executable='gazebo_adaptor.py',
                name='gazebo_adaptor',
                output='screen',
                parameters=[{
                    'use_sim_time': use_sim_time,
                    'max_steer_rad': max_steer_rad,
                    'odom_topic': gazebo_hiz_topic,
                }],
            )
        )

    if sim == 'arac':
        dugumler.append(
            LogInfo(
                msg='UYARI: [sim:=arac] Gercek arac adaptoru (G1: VESC+STM32) harici calismalidir; /arac/komut yayinlanacak.'
            )
        )

    dugumler.append(
        Node(
            package='mergen_kontrol',
            executable='yol_takip.py',
            name='yol_takip',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'konum_topic': konum_topic,
                'plan_topic': plan_topic,
                'dingil_m': dingil_param,
                'varsayilan_hiz': varsayilan_hiz,
                'surus_kaynagi': surus_kaynagi,
                'serit_agirlik': serit_agirlik,
                'serit_guven_esik': serit_guven_esik,
                'serit_zaman_asimi_s': serit_zaman_asimi_s,
                'hibrit_max_fark_deg': hibrit_max_fark_deg,
            }],
        )
    )
    return dugumler


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'sim',
            default_value='carla',
            description='Simulator/platform secimi: carla | gazebo | arac',
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Sim saati (/clock) kullanimi',
        ),
        DeclareLaunchArgument(
            'konum_topic',
            default_value='/odometry/global',
            description='Konum Odometry topic (varsayilan her iki simde ve gercek aracta /odometry/global)',
        ),
        DeclareLaunchArgument(
            'dingil_m',
            default_value='auto',
            description='Dingil mesafesi m (auto: carla /demetal/arac_olculeri, gazebo 1.60; gercek arac 1.15)',
        ),
        DeclareLaunchArgument(
            'geojson',
            default_value='auto',
            description='GEOJSON gorev dosyasi (auto: sim secimine gore varsayilan)',
        ),
        DeclareLaunchArgument(
            'harita_grafi',
            default_value='auto',
            description='Yol grafi JSON yolu (auto: carla gebze_yol_grafi.json, gazebo ""; "" = duz planlayici)',
        ),
        DeclareLaunchArgument(
            'park_alani',
            default_value='auto',
            description='Park alani JSON yolu (auto: carla gebze_park_alani.json, gazebo "")',
        ),
        DeclareLaunchArgument(
            'uzatma_m',
            default_value='3.0',
            description='Planin son hedefin otesine uzatilacagi mesafe (m)',
        ),
        DeclareLaunchArgument(
            'aralik_m',
            default_value='0.5',
            description='Duz cizgi siklastirma araligi (m)',
        ),
        DeclareLaunchArgument(
            'varsayilan_hiz',
            default_value='3.0',
            description='/karar/komut gelmediginde hedef hiz (m/s)',
        ),
        DeclareLaunchArgument(
            'max_steer_rad',
            default_value='0.6458',
            description='Gazebo golf azami on teker acisi (rad)',
        ),
        DeclareLaunchArgument(
            'gazebo_hiz_topic',
            default_value='/odometry/local',
            description='gazebo_adaptor hiz olcum topic',
        ),
        DeclareLaunchArgument(
            'surus_kaynagi',
            default_value='rota',
            description='yol_takip surus kaynagi: rota | serit | hibrit',
        ),
        DeclareLaunchArgument(
            'serit_agirlik',
            default_value='0.6',
            description='hibrit modda seridin direksiyon agirligi (0..1)',
        ),
        DeclareLaunchArgument(
            'serit_guven_esik',
            default_value='0.4',
            description='serit / hibrit modlari icin asgari guven esigi (0..1)',
        ),
        DeclareLaunchArgument(
            'serit_zaman_asimi_s',
            default_value='0.5',
            description='serit durumunun bayat sayilma suresi (s)',
        ),
        DeclareLaunchArgument(
            'hibrit_max_fark_deg',
            default_value='12.0',
            description='hibrit modda serit ile rota arasindaki azami aci farki (deg)',
        ),
        DeclareLaunchArgument(
            'yerel_planlama',
            default_value='true',
            description='true -> yerel_planlayici.py (/plan_yerel) dugumunu baslat',
        ),
        DeclareLaunchArgument(
            'engel_topic',
            default_value='auto',
            description='yerel_planlayici engel algi topic (auto: algi_kaynagi\'na gore; elle /algi/engeller | /algi/gt/engeller)',
        ),
        DeclareLaunchArgument(
            'algi_kaynagi',
            default_value='gercek',
            description='gercek -> /algi/engeller, gt -> CARLA ideal algi /algi/gt/engeller (davranis_agaci ile ayni verin)',
        ),
        DeclareLaunchArgument(
            'plan_topic',
            default_value='auto',
            description='yol_takip izlenecek Path topic (auto: yerel_planlama ise /plan_yerel, degilse /plan)',
        ),
        OpaqueFunction(function=_dugum_olustur),
    ])
