"""Tek komutla yarisma yigini baslaticisi (CARLA, Gazebo veya gercek arac).

CARLA sunucusu ve CARLA koprusunu BASLATMAZ (kopru ayri: carla/calistir.sh).
Baslatilan bilesenler:
  1) Lokalizasyon (carla_lokalizasyon / gazebo_lokalizasyon / arac: yer tutucu + uyari)
  2) geojson_goals.py (/goals)
  3) ortak_kontrol.launch.py (planlayici + yerel_planlayici + yol_takip [+ gazebo_adaptor])
  4) davranis_agaci.launch.py (karar agaci)
  5) H1 serit_ihlal_olcer.py (sim:=carla iken varsayilan acik)
  6) H2 ros2 bag record (kayit:=true -> ~/Desktop/Dematal-YZT-arsiv/kayitlar/yarisma_<tarih>/)

Ornekler (CARLA iki komut):
  1) carla/calistir.sh control:=dur lane:=false sensors:=bee1 publish_tf:=false gnss_sigma:=0.0 gnss_hz:=10.0 ideal_algi:=true
  2) ros2 launch mergen_davranis yarisma.launch.py sim:=carla algi_kaynagi:=gt
"""
import os
import time

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit, OnProcessStart
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _bool_arg(context, ad: str) -> bool:
    val = LaunchConfiguration(ad).perform(context).strip().lower()
    if val in ('true', '1', 'yes', 'on'):
        return True
    if val in ('false', '0', 'no', 'off'):
        return False
    raise RuntimeError(f"Gecersiz mantiksal arguman {ad}={val!r} (beklenen: true | false)")


def _varsayilan_geojson(sim: str) -> str:
    if sim == 'gazebo':
        try:
            return os.path.join(
                get_package_share_directory('mergen_localization'),
                'config',
                'test_goals_flat.geojson',
            )
        except PackageNotFoundError:
            return ''
    if sim == 'carla':
        try:
            return os.path.join(
                get_package_share_directory('demetal_lane'),
                'rotalar',
                'ucuncutur.geojson',
            )
        except PackageNotFoundError:
            return ''
    return ''


def _kayit_regex(kayit_kamera: bool) -> str:
    konular = [
        '/clock',
        '/odometry/global',
        '/odometry/local',
        '/gps/fix',
        '/gnss',
        '/real/gps/fix',
        '/imu',
        '/imu/data',
        '/real/imu',
        '/arac/komut',
        '/karar/durum',
        '/karar/komut',
        '/kontrol/durum',
        '/plan',
        '/plan_yerel',
        '/planlama/.*',
        '/algi/.*',
        '/serit/durum',
        '/tf',
        '/tf_static',
        '/demetal/odom',
        '/demetal/serit_gt',
        '/base_pose_ground_truth',
        '/degerlendirme/.*',
    ]
    if kayit_kamera:
        konular.extend([
            '/demetal/front_camera/image_raw/compressed',
            '/cart/front_camera/image_raw/compressed',
        ])
    return '^(' + '|'.join(konular) + ')$'


def _yigin_olustur(context):
    sim = LaunchConfiguration('sim').perform(context).strip().lower()
    if sim not in ('carla', 'gazebo', 'arac'):
        raise RuntimeError(f"Gecersiz sim argumani: {sim!r} (beklenen: carla | gazebo | arac)")

    algi_kaynagi = LaunchConfiguration('algi_kaynagi').perform(context).strip().lower()
    if algi_kaynagi not in ('gercek', 'gt'):
        raise RuntimeError(f"Gecersiz algi_kaynagi: {algi_kaynagi!r} (beklenen: gercek | gt)")

    surus_kaynagi = LaunchConfiguration('surus_kaynagi').perform(context).strip().lower()
    if surus_kaynagi not in ('rota', 'serit', 'hibrit'):
        raise RuntimeError(f"Gecersiz surus_kaynagi: {surus_kaynagi!r} (beklenen: rota | serit | hibrit)")

    varsayilan_gorev_turu = LaunchConfiguration('varsayilan_gorev_turu').perform(context).strip().lower()
    if varsayilan_gorev_turu not in ('yolcu', 'gecis'):
        raise RuntimeError(
            f"Gecersiz varsayilan_gorev_turu: {varsayilan_gorev_turu!r} (beklenen: yolcu | gecis)"
        )

    kayit = _bool_arg(context, 'kayit')
    kayit_kamera = _bool_arg(context, 'kayit_kamera')
    ideal_algi = _bool_arg(context, 'ideal_algi')
    test_engeller = LaunchConfiguration('test_engeller').perform(context).strip()
    yerel_planlama = _bool_arg(context, 'yerel_planlama')
    gps = _bool_arg(context, 'gps')
    tum_gorevler_gecis = _bool_arg(context, 'tum_gorevler_gecis')
    groot = _bool_arg(context, 'groot')
    gps_kullan = _bool_arg(context, 'gps_kullan')

    varsayilan_hiz = float(LaunchConfiguration('varsayilan_hiz').perform(context))
    serit_agirlik = float(LaunchConfiguration('serit_agirlik').perform(context))
    seed = int(LaunchConfiguration('seed').perform(context))
    groot_port = int(LaunchConfiguration('groot_port').perform(context))
    baslangic_bekleme_s = float(LaunchConfiguration('baslangic_bekleme_s').perform(context))

    use_sim_time_str = LaunchConfiguration('use_sim_time').perform(context).strip().lower()
    if use_sim_time_str == 'auto':
        use_sim_time = (sim != 'arac')
    else:
        use_sim_time = _bool_arg(context, 'use_sim_time')
    use_sim_time_arg = 'true' if use_sim_time else 'false'

    gps_kal_str = LaunchConfiguration('gps_kalibrasyon').perform(context).strip().lower()
    if gps_kal_str == 'auto':
        gps_kalibrasyon = (sim == 'carla')
    else:
        gps_kalibrasyon = _bool_arg(context, 'gps_kalibrasyon')

    serit_ihlal_str = LaunchConfiguration('serit_ihlal').perform(context).strip().lower()
    if serit_ihlal_str == 'auto':
        serit_ihlal = (sim == 'carla')
    else:
        serit_ihlal = _bool_arg(context, 'serit_ihlal')

    geojson = LaunchConfiguration('geojson').perform(context).strip()
    if geojson in ('', 'auto'):
        geojson = _varsayilan_geojson(sim)
    if not geojson:
        raise RuntimeError(
            f"sim:={sim} icin geojson dosyasi bulunamadi veya belirtilmedi (geojson:=/yol/rota.geojson)"
        )
    if not os.path.isfile(geojson):
        raise RuntimeError(f"GEOJSON dosyasi bulunamadi: {geojson!r}")

    harita_grafi = LaunchConfiguration('harita_grafi').perform(context).strip()
    park_alani = LaunchConfiguration('park_alani').perform(context).strip()
    gps_schedule = LaunchConfiguration('gps_schedule').perform(context).strip()
    gorev_turleri = LaunchConfiguration('gorev_turleri').perform(context).strip()

    tarih = time.strftime('%Y%m%d_%H%M%S')
    kayit_klasoru = LaunchConfiguration('kayit_klasoru').perform(context).strip()
    if kayit_klasoru in ('', 'auto'):
        kayit_klasoru = os.path.expanduser(f'~/Desktop/Dematal-YZT-arsiv/kayitlar/yarisma_{tarih}')
    else:
        kayit_klasoru = os.path.expanduser(kayit_klasoru)

    serit_ihlal_csv = LaunchConfiguration('serit_ihlal_csv').perform(context).strip()
    if serit_ihlal_csv in ('', 'auto'):
        if kayit:
            serit_ihlal_csv = f'{kayit_klasoru}_serit_ihlal.csv'
        else:
            serit_ihlal_csv = os.path.expanduser(
                f'~/Desktop/Dematal-YZT-arsiv/kayitlar/serit_ihlal_{tarih}.csv'
            )
    elif serit_ihlal_csv.lower() not in ('none', 'yok'):
        serit_ihlal_csv = os.path.expanduser(serit_ihlal_csv)

    loc_share = get_package_share_directory('mergen_localization')
    kontrol_share = get_package_share_directory('mergen_kontrol')
    davranis_share = get_package_share_directory('mergen_davranis')

    actions = []

    if sim == 'carla':
        if ideal_algi or test_engeller:
            engel_not = f' test_engeller:="{test_engeller}"' if test_engeller else ''
            ideal_not = 'true' if ideal_algi else 'false'
            actions.append(LogInfo(
                msg=(
                    'CARLA koprusu bu launch ile baslatilmaz; ayri terminalde calistirin: '
                    f'carla/calistir.sh control:=dur lane:=false sensors:=bee1 publish_tf:=false '
                    f'gnss_sigma:=0.0 gnss_hz:=10.0 ideal_algi:={ideal_not}{engel_not}'
                )
            ))
        if ideal_algi and algi_kaynagi == 'gercek':
            actions.append(LogInfo(
                msg="UYARI: ideal_algi:=true verildi ama algi_kaynagi:=gercek; CARLA ideal algisi (/algi/gt/*) icin algi_kaynagi:=gt verin."
            ))

    # 1) Lokalizasyon
    if sim == 'carla':
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(loc_share, 'launch', 'carla_lokalizasyon.launch.py')),
            launch_arguments={
                'gps': 'true' if gps else 'false',
                'seed': str(seed),
                'gps_kalibrasyon': 'true' if gps_kalibrasyon else 'false',
                'gps_schedule': gps_schedule,
            }.items(),
        ))
    elif sim == 'gazebo':
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(loc_share, 'launch', 'gazebo_lokalizasyon.launch.py')),
            launch_arguments={
                'gps': 'true' if gps else 'false',
                'realistic': 'true',
                'gps_schedule': gps_schedule,
                'seed': str(seed),
                'gps_kalibrasyon': 'true' if gps_kalibrasyon else 'false',
                'degerlendirme': 'true',
            }.items(),
        ))
    else:
        actions.append(LogInfo(
            msg=(
                'UYARI: [sim:=arac] Lokalizasyon ve donanim adaptoru (G1/G2) yer tutucudur. '
                'Harici olarak /odometry/global, /gps/fix, /imu ve /arac/komut donanim surucusu calismalidir.'
            )
        ))

    # 2) GEOJSON hedefleri (/goals)
    actions.append(Node(
        package='mergen_localization',
        executable='geojson_goals.py',
        name='geojson_goals',
        output='screen',
        parameters=[{
            'geojson_file': ParameterValue(geojson, value_type=str),
            'use_sim_time': ParameterValue(use_sim_time, value_type=bool),
        }],
    ))

    # 3) Planlama + Yerel Planlama + Yol Takip
    actions.append(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(kontrol_share, 'launch', 'ortak_kontrol.launch.py')),
        launch_arguments={
            'sim': sim,
            'use_sim_time': use_sim_time_arg,
            'geojson': geojson,
            'harita_grafi': harita_grafi,
            'park_alani': park_alani,
            'surus_kaynagi': 'rota' if sim == 'gazebo' else surus_kaynagi,
            'varsayilan_hiz': str(varsayilan_hiz),
            'serit_agirlik': str(serit_agirlik),
            'yerel_planlama': 'true' if yerel_planlama else 'false',
            'algi_kaynagi': algi_kaynagi,
        }.items(),
    ))

    # 4) Davranis agaci
    actions.append(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(davranis_share, 'launch', 'davranis_agaci.launch.py')),
        launch_arguments={
            'sim': sim,
            'geojson': geojson,
            'use_sim_time': use_sim_time_arg,
            'uygulayici': 'ortak',
            'algi_kaynagi': algi_kaynagi,
            'tum_gorevler_gecis': 'true' if tum_gorevler_gecis else 'false',
            'gorev_turleri': gorev_turleri,
            'varsayilan_gorev_turu': varsayilan_gorev_turu,
            'groot': 'true' if groot else 'false',
            'groot_port': str(groot_port),
            'baslangic_bekleme_s': str(baslangic_bekleme_s),
            'gps_kullan': 'true' if gps_kullan else 'false',
        }.items(),
    ))

    # 5) H1 Serit ihlali olcer (yalniz simde)
    if serit_ihlal:
        if sim == 'arac':
            actions.append(LogInfo(
                msg='UYARI: serit_ihlal:=true verildi ancak sim:=arac modunda /demetal/serit_gt olmadigindan olcum pasif kalacaktir.'
            ))
        actions.append(Node(
            package='mergen_localization',
            executable='serit_ihlal_olcer.py',
            name='serit_ihlal_olcer',
            output='screen',
            parameters=[{
                'use_sim_time': ParameterValue(use_sim_time, value_type=bool),
                'csv_dosyasi': ParameterValue(serit_ihlal_csv, value_type=str),
            }],
        ))

    # 6) H2 Yarisma kaydi (rosbag2 sqlite3, sikistirmasiz)
    if kayit:
        os.makedirs(os.path.dirname(os.path.abspath(kayit_klasoru)), exist_ok=True)
        regex = _kayit_regex(kayit_kamera)
        bag_proc = ExecuteProcess(
            cmd=[
                'ros2', 'bag', 'record',
                '-s', 'sqlite3',
                '--compression-mode', 'none',
                '-o', kayit_klasoru,
                '-e', regex,
            ],
            output='screen',
        )
        actions.append(bag_proc)
        actions.append(RegisterEventHandler(
            OnProcessStart(
                target_action=bag_proc,
                on_start=[LogInfo(
                    msg=f'[H2 kayit] Basladi: {kayit_klasoru} (sqlite3, sikistirmasiz, kamera={kayit_kamera})'
                )],
            )
        ))
        actions.append(RegisterEventHandler(
            OnProcessExit(
                target_action=bag_proc,
                on_exit=[LogInfo(msg=f'[H2 kayit] Bitti: {kayit_klasoru}')],
            )
        ))

    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'sim',
            default_value='carla',
            choices=['carla', 'gazebo', 'arac'],
            description='Platform secimi: carla | gazebo | arac (arac: lokalizasyon yer tutucu + uyari)',
        ),
        DeclareLaunchArgument(
            'geojson',
            default_value='auto',
            description='GEOJSON gorev dosyasi yolu (auto: carla ucuncutur.geojson, gazebo test_goals_flat.geojson, arac zorunlu)',
        ),
        DeclareLaunchArgument(
            'algi_kaynagi',
            default_value='gercek',
            choices=['gercek', 'gt'],
            description='Algi kaynagi: gercek (/algi/*) | gt (CARLA ideal algi /algi/gt/*)',
        ),
        DeclareLaunchArgument(
            'kayit',
            default_value='true',
            choices=['true', 'false'],
            description='H2 otomatik rosbag2 kaydi (sqlite3, sikistirmasiz)',
        ),
        DeclareLaunchArgument(
            'kayit_kamera',
            default_value='false',
            choices=['true', 'false'],
            description='Kayda sikistirilmis on kamera goruntusunu ekle (varsayilan false)',
        ),
        DeclareLaunchArgument(
            'kayit_klasoru',
            default_value='auto',
            description='Rosbag2 cikti klasoru (auto: ~/Desktop/Dematal-YZT-arsiv/kayitlar/yarisma_<tarih>)',
        ),
        DeclareLaunchArgument(
            'ideal_algi',
            default_value='false',
            choices=['true', 'false'],
            description='CARLA koprusu icin ideal_algi hatirlatma bayragi (kopru ayri baslatilir)',
        ),
        DeclareLaunchArgument(
            'test_engeller',
            default_value='',
            description='CARLA koprusu icin ENU test engelleri hatirlatmasi ("x,y,yaw_deg,tur;...")',
        ),
        DeclareLaunchArgument(
            'surus_kaynagi',
            default_value='rota',
            choices=['rota', 'serit', 'hibrit'],
            description='yol_takip surus kaynagi: rota | serit | hibrit',
        ),
        DeclareLaunchArgument(
            'varsayilan_hiz',
            default_value='3.0',
            description='Varsayilan hedef hiz (m/s)',
        ),
        DeclareLaunchArgument(
            'serit_agirlik',
            default_value='0.6',
            description='hibrit modda serit direksiyon agirligi (0..1)',
        ),
        DeclareLaunchArgument(
            'yerel_planlama',
            default_value='true',
            choices=['true', 'false'],
            description='yerel_planlayici.py (/plan_yerel) etkinlestirme',
        ),
        DeclareLaunchArgument(
            'harita_grafi',
            default_value='auto',
            description='Yol grafi JSON yolu (auto: carla gebze_yol_grafi.json)',
        ),
        DeclareLaunchArgument(
            'park_alani',
            default_value='auto',
            description='Park alani JSON yolu (auto: carla gebze_park_alani.json)',
        ),
        DeclareLaunchArgument(
            'gps',
            default_value='true',
            choices=['true', 'false'],
            description='Lokalizasyonda GPS (Dual-EKF) kullanimi',
        ),
        DeclareLaunchArgument(
            'gps_kalibrasyon',
            default_value='auto',
            choices=['auto', 'true', 'false'],
            description='Startta GPS ofset kalibrasyonu (auto: carla true, gazebo false)',
        ),
        DeclareLaunchArgument(
            'gps_schedule',
            default_value='0:NORTK',
            description='Sim GPS profili (varsayilan 0:NORTK)',
        ),
        DeclareLaunchArgument(
            'seed',
            default_value='1',
            description='Sim sensor_model rastgele tohumu',
        ),
        DeclareLaunchArgument(
            'tum_gorevler_gecis',
            default_value='false',
            choices=['true', 'false'],
            description='true: tum gorev noktalarini gecis say',
        ),
        DeclareLaunchArgument(
            'gorev_turleri',
            default_value='',
            description='Nokta bazli gorev turleri (or. "gorev_1:yolcu,gorev_2:gecis")',
        ),
        DeclareLaunchArgument(
            'varsayilan_gorev_turu',
            default_value='yolcu',
            choices=['yolcu', 'gecis'],
            description='Varsayilan gorev turu: yolcu | gecis',
        ),
        DeclareLaunchArgument(
            'groot',
            default_value='true',
            choices=['true', 'false'],
            description='Groot2Publisher etkinlestirme',
        ),
        DeclareLaunchArgument(
            'groot_port',
            default_value='1667',
            description='Groot2 ZMQ sunucu portu',
        ),
        DeclareLaunchArgument(
            'baslangic_bekleme_s',
            default_value='12.0',
            description='Baslangicta IMU bias / duran GPS bekleme suresi (s)',
        ),
        DeclareLaunchArgument(
            'gps_kullan',
            default_value='true',
            choices=['true', 'false'],
            description='Baslangicta GPS datum yon aramasi kullanimi',
        ),
        DeclareLaunchArgument(
            'serit_ihlal',
            default_value='auto',
            choices=['auto', 'true', 'false'],
            description='H1 serit_ihlal_olcer dugumunu baslat (auto: sim:=carla ise true)',
        ),
        DeclareLaunchArgument(
            'serit_ihlal_csv',
            default_value='auto',
            description='H1 CSV cikti yolu (auto: arsiv/kayitlar altina; none: kapali)',
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='auto',
            choices=['auto', 'true', 'false'],
            description='Sim saati kullanimi (auto: carla/gazebo true, arac false)',
        ),
        OpaqueFunction(function=_yigin_olustur),
    ])
