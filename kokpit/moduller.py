"""Kokpitin baslatip durdurdugu parcalar (moduller).

Her modul bir ya da birkac terminal komutudur. Kokpit komutu kendi oturumunda (setsid) baslatir,
ciktisini carla/veri/loglar/kokpit_<ad>_<zaman>.log'a yazar ve kapatirken once SIGINT (Ctrl-C) gonderir:
ROS dugumleri boylece temiz kapanir (kopru senkron modu geri alir, araci siler). 8 s icinde kapanmazsa
SIGTERM, 12 s'de SIGKILL.

Saglik (isik) yalniz "surec calisiyor mu"ya degil, "veri geliyor mu"ya bakar: calisan ama veri
uretmeyen bir dugum sari gorunur.
"""
import json
import os
import signal
import subprocess
import time

BURASI = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(BURASI)
CARLA = os.path.join(REPO, 'carla')
LOG_DIR = os.path.join(CARLA, 'veri', 'loglar')
ARSIV_VSLAM = os.path.expanduser('~/Desktop/Dematal-YZT-arsiv/vslam')
ARSIV_GAZEBO = os.path.expanduser('~/Desktop/Dematal-YZT-arsiv/gazebo')
VENV_PY = os.path.expanduser('~/.venvs/carla/bin/python')
ROTA_DIR = os.path.join(CARLA, 'ros2_ws', 'src', 'demetal_lane', 'rotalar')

ZED = '/zed2/zed_node'
STEREO = [
    'left_image_topic:=%s/left/image_rect_gray' % ZED,
    'right_image_topic:=%s/right/image_rect_gray' % ZED,
    'left_camera_info_topic:=%s/left/camera_info' % ZED,
    'right_camera_info_topic:=%s/right/camera_info' % ZED,
]

KAYIT_KONULARI = [
    '/clock', '/tf', '/tf_static', '/demetal/odom', '/demetal/speed', '/demetal/surus_modu',
    '/kontrol/durum', '/serit/durum', '/plan', '/arac/komut', '/imu/data', '/gnss',
    ZED + '/left/image_rect_gray', ZED + '/right/image_rect_gray',
    ZED + '/left/camera_info', ZED + '/right/camera_info', ZED + '/imu/data',
    '/vo', '/rtabmap/odom_info', '/odometry/local', '/odometry/global',
]
GZ_KAYIT_KONULARI = [
    '/clock', '/tf', '/tf_static', '/imu', '/joint_states', '/gps/fix',
    '/base_pose_ground_truth', '/cart', '/wheel/odometry',
    '/odometry/local', '/odometry/global', '/odometry/gps',
    '/real/imu', '/real/joint_states', '/real/gps/fix',
]
GZ_ZED_KONULARI = [
    '/zed2/stereo/left/image_raw', '/zed2/stereo/right/image_raw',
    '/zed2/stereo/left/camera_info', '/zed2/stereo/right/camera_info',
]


def port_acik(port=2000):
    """Port dinleniyor mu? CARLA'ya BAGLANMADAN, cekirdegin tablosundan (/proc/net/tcp, = ss -ltn).

    06.12.2026 dersi: once socket.connect ile bakiyorduk; CARLA'nin RPC sunucusu protokol konusmadan
    acilip kapanan bu baglantilarla 1 s icinde segfault verdi. CARLA portuna yalniz carla.Client baglanir.
    """
    hedef = ':%04X' % port
    for dosya in ('/proc/net/tcp', '/proc/net/tcp6'):
        try:
            with open(dosya) as f:
                next(f)
                for satir in f:
                    alan = satir.split()
                    if alan[1].endswith(hedef) and alan[3] == '0A':      # 0A = LISTEN
                        return True
        except (OSError, StopIteration):
            pass
    return False


def cart_sim_paylasim():
    """cart_sim paketinin paylasim klasorunu bulur (worlds, rviz)."""
    try:
        from ament_index_python.packages import get_package_share_directory
        return get_package_share_directory('cart_sim')
    except Exception:
        return os.path.join(REPO, 'mergen_ws', 'src', 'cart_sim')


def mergen_loc_geojson():
    """Gazebo icin mergen_localization/config/test_goals_flat.geojson yolunu bulur."""
    try:
        from ament_index_python.packages import get_package_share_directory
        y = os.path.join(get_package_share_directory('mergen_localization'), 'config', 'test_goals_flat.geojson')
        if os.path.isfile(y):
            return y
    except Exception:
        pass
    return os.path.join(REPO, 'mergen_ws', 'src', 'mergen_localization', 'config', 'test_goals_flat.geojson')


def _proc_argvs():
    """/proc/*/cmdline icindeki tum surec arguman listelerini dondurur (pkill -f yok)."""
    out = []
    for d in os.listdir('/proc'):
        if not d.isdigit():
            continue
        try:
            with open('/proc/%s/cmdline' % d, 'rb') as f:
                argv = [a.decode('utf-8', 'replace') for a in f.read().split(b'\0') if a]
        except OSError:
            continue
        if argv:
            out.append(argv)
    return out


def gz_calisiyor():
    """/proc uzerinden acik gzserver veya gzclient sureci var mi (argv[0] ile, pkill -f yok)."""
    return any(os.path.basename(argv[0]) in ('gzserver', 'gzclient') for argv in _proc_argvs())


def gz_gt_tf_calisiyor():
    """cart_sim ground-truth TF (odom_tf_broadcaster.py veya map->odom static_transform_publisher) calisiyor mu?"""
    for argv in _proc_argvs():
        if any('odom_tf_broadcaster.py' in a for a in argv):
            return True
        if os.path.basename(argv[0]) == 'static_transform_publisher' and '--child-frame-id' in argv:
            i = argv.index('--child-frame-id')
            if i + 1 < len(argv) and argv[i + 1] == 'odom':
                return True
    return False


def zaman():
    return time.strftime('%Y%m%d_%H%M%S')


def rotalar():
    try:
        return sorted(f[:-8] for f in os.listdir(ROTA_DIR) if f.endswith('.geojson'))
    except OSError:
        return ['ucuncutur']


def rota_noktalari(rota_adi):
    """Secili rotanin GEOJSON noktalarini sirayla dondurur: [(ad, aciklama, duzenlenebilir, varsayilan_tur)]."""
    yol = os.path.join(ROTA_DIR, str(rota_adi) + '.geojson')
    try:
        with open(yol, encoding='utf-8') as f:
            d = json.load(f)
    except (OSError, ValueError):
        return []
    features = d.get('features', []) if d.get('type') == 'FeatureCollection' else [d]
    out = []
    for i, ft in enumerate(features):
        geom = ft.get('geometry') or {}
        if geom.get('type') != 'Point':
            continue
        p = ft.get('properties') or {}
        ad = str(p.get('name') or ('hedef_%d' % (i + 1)))
        k = ad.strip().lower()
        if k == 'datum':
            continue
        aciklama = str(p.get('description') or '')
        if k == 'start' or k == 'park_giris' or k.startswith('park'):
            out.append((ad, aciklama, False, ''))
        else:
            out.append((ad, aciklama, True, 'yolcu'))
    return out


def gorev_turleri_metni(ayar, rota_adi):
    """Ayarlardaki rota-bazli secimden davranis_agaci'nin gorev_turleri parametresini uretir."""
    kayitli = (ayar.get('gorev_turleri') or {}).get(rota_adi) or {}
    parcalar = []
    for ad, _aciklama, duzenlenebilir, varsayilan in rota_noktalari(rota_adi):
        if not duzenlenebilir:
            continue
        tur = kayitli.get(ad, varsayilan)
        if tur not in ('yolcu', 'gecis'):
            tur = varsayilan
        parcalar.append('%s:%s' % (ad, tur))
    return ','.join(parcalar)


def haritalar():
    """Arsivdeki RTAB-Map haritalari, en yenisi basta."""
    try:
        d = [os.path.join(ARSIV_VSLAM, f) for f in os.listdir(ARSIV_VSLAM) if f.endswith('.db')]
    except OSError:
        return []
    return sorted(d, key=os.path.getmtime, reverse=True)


def klasor_boyutu(yol):
    t = 0
    for kok, _, dosyalar in os.walk(yol):
        for f in dosyalar:
            try:
                t += os.path.getsize(os.path.join(kok, f))
            except OSError:
                pass
    return t


class Surec:
    def __init__(self, ad, grup_takip=False):
        self.ad = ad
        self.grup_takip = grup_takip
        self.p = None
        self.pgid = None
        self.log_yolu = None
        self.durdurma_t = None
        self.komut = ''

    def basla(self, argv, cwd=None, env=None):
        os.makedirs(LOG_DIR, exist_ok=True)
        self.log_yolu = os.path.join(LOG_DIR, 'kokpit_%s_%s.log' % (self.ad, zaman()))
        self.komut = ' '.join(argv)
        with open(self.log_yolu, 'w') as log:
            log.write('$ %s\n\n' % self.komut)
            log.flush()
            self.p = subprocess.Popen(argv, cwd=cwd or REPO, env=env, stdout=log, stderr=subprocess.STDOUT,
                                      stdin=subprocess.DEVNULL, start_new_session=True)
        self.pgid = self.p.pid
        self.durdurma_t = None

    def grup_calisiyor(self):
        """Oturum/surec grubunda yasayan surec var mi (gzserver/gzclient/robot_state_publisher dahil)."""
        if self.p is not None and self.p.poll() is None:
            return True
        if self.pgid is None:
            return False
        try:
            os.killpg(self.pgid, 0)
            return True
        except ProcessLookupError:
            self.pgid = None
            return False
        except PermissionError:
            return True

    def calisiyor(self):
        if self.grup_takip:
            return self.grup_calisiyor()
        return self.p is not None and self.p.poll() is None

    def cikis_kodu(self):
        return None if self.p is None else self.p.poll()

    def durdur(self):
        if not self.calisiyor():
            return
        self.durdurma_t = time.time()
        self._sinyal(signal.SIGINT)

    def _sinyal(self, s):
        pgid = self.pgid if self.pgid is not None else (self.p.pid if self.p is not None else None)
        if pgid is None:
            return
        try:
            os.killpg(pgid, s)
        except (ProcessLookupError, PermissionError):
            pass

    def bekcilik(self):
        """Zamanlayicidan cagrilir: kapanmakta direnen sureci sertlestirerek durdurur."""
        if self.durdurma_t is None or not self.calisiyor():
            return
        gecen = time.time() - self.durdurma_t
        sigterm_sn = 6 if self.grup_takip else 8
        sigkill_sn = 10 if self.grup_takip else 12
        if gecen > sigkill_sn:
            self._sinyal(signal.SIGKILL)
        elif gecen > sigterm_sn:
            self._sinyal(signal.SIGTERM)

    def log_sonu(self, n=15):
        if not self.log_yolu or not os.path.isfile(self.log_yolu):
            return ''
        with open(self.log_yolu, errors='replace') as f:
            return ''.join(f.readlines()[-n:])


class Modul:
    """Arayuzdeki bir satir. alt siniflar komut() ve saglik() tanimlar."""
    ad = ''
    baslik = ''
    kisa = ''
    uzun = ''
    bagimli = ()             # once acik olmasi gereken moduller

    def __init__(self, kokpit, grup_takip=False):
        self.k = kokpit
        self.s = Surec(self.ad, grup_takip=grup_takip)

    def bagimlilar(self):
        return self.bagimli

    # durumlar: 'kapali' | 'basliyor' | 'calisiyor' | 'uyari' | 'hata' | 'disaridan'
    def durum(self):
        if self.s.calisiyor():
            if self.s.durdurma_t is not None:
                return 'kapaniyor', 'kapatılıyor…'
            return self.saglik()
        kod = self.s.cikis_kodu()
        if self.veri_var():
            return 'disaridan', 'kokpit dışında başlatılmış'
        if kod not in (None, 0, -2, 130) and self.s.durdurma_t is None:
            return 'hata', 'çıkış kodu %s — günlüğe bak' % kod
        return 'kapali', ''

    def veri_var(self):
        return False

    def saglik(self):
        return ('calisiyor', '') if self.veri_var() else ('basliyor', 'veri bekleniyor…')

    def hazir_mi(self):
        for b in self.bagimlilar():
            m = self.k.moduller[b]
            if m.durum()[0] not in ('calisiyor', 'disaridan', 'uyari'):
                return False, 'önce "%s" açılmalı' % m.baslik
        return True, ''

    def ac(self):
        argv, cwd, env = self.komut()
        self.s.basla(argv, cwd, env)
        return self.s.komut

    def kapat(self):
        self.s.durdur()

    def komut(self):
        raise NotImplementedError


def ros_ortam(ek_ws=()):
    """ROS ortami zaten kokpit.sh'ta yuklu; carla venv'i PYTHONPATH'e SIZMASIN (numpy/cv2 cakismasi)."""
    env = dict(os.environ)
    env['PYTHONUNBUFFERED'] = '1'
    env['RCUTILS_COLORIZED_OUTPUT'] = '0'
    return env


# ======================================================================= moduller
class Sim(Modul):
    ad = 'sim'
    baslik = 'CARLA simülatörü'
    kisa = 'Gebze parkurunun 3B dünyası. Her şeyin temeli; ayrı bir pencerede açılır.'
    uzun = ('CARLA 0.9.15 sunucusu (Unreal Engine). Fizik, araç ve sensörlerin görüntüsü burada üretilir.\n'
            'Açılış ~10-20 s. Kapatırken önce bütün modüller kapatılır.\n'
            'Komut: carla/sim/sim_baslat.py [--hava ...]  ·  kapatma: --durdur')

    def __init__(self, k):
        super().__init__(k)
        self.durdurucu = Surec('sim_durdur')

    def veri_var(self):
        return port_acik(self.k.ayar['port'])

    def durum(self):
        acik = port_acik(self.k.ayar['port'])
        if self.durdurucu.calisiyor():
            return 'kapaniyor', 'kapatılıyor…'
        # port acilinca CARLA henuz HAZIR degil: sim_baslat.py haritayi yukleyip havayi ayarliyor.
        # Bu sirada ikinci istemci (kopru) baglanirsa CARLA segfault veriyor (06.12.2026). sim_baslat
        # "hazır" deyip cikana kadar bekle.
        if self.s.calisiyor():
            return 'basliyor', 'harita yükleniyor…' if acik else 'açılıyor (10-20 s)…'
        if acik:
            return 'calisiyor', ''
        kod = self.s.cikis_kodu()
        if kod not in (None, 0):
            return 'hata', 'açılamadı (çıkış %s) — günlüğe bak. nvidia-smi çalışıyor mu?' % kod
        return 'kapali', ''

    def komut(self):
        env = dict(os.environ)
        env['VK_ICD_FILENAMES'] = '/usr/share/vulkan/icd.d/nvidia_icd.json'
        env['__NV_PRIME_RENDER_OFFLOAD'] = '1'
        a = self.k.ayar
        argv = [VENV_PY, os.path.join(CARLA, 'sim', 'sim_baslat.py'), '--hava', a['hava'],
                '--kalite', a['kalite'], '--port', str(a['port'])]
        if a['ekransiz']:
            argv.append('--ekransiz')
        return argv, REPO, env

    def kapat(self):
        self.durdurucu.basla([VENV_PY, os.path.join(CARLA, 'sim', 'sim_baslat.py'), '--durdur',
                              '--port', str(self.k.ayar['port'])])


class GazeboSim(Modul):
    ad = 'gz_sim'
    baslik = 'Gazebo simülatörü'
    kisa = 'cart_sim dünyası ve araç (golf). Açılış ~5-10 s.'
    uzun = ('ros2 launch cart_sim cart_sim.launch.py (Gazebo 11 + araç + sensörler + TF).\n'
            'senaryo2.world varsayılan spawn noktasını kullanır; flat.world x=0, y=0, z=0.3, yaw=0 ile açılır.\n'
            '"TF\'i lokalizasyon yayınlasın" açıkken publish_gt_tf:=false publish_map_tf:=false ile açılır '
            '(EKF kapalıysa TF ağacında odom->base_link olmaz).\n'
            'Kapatırken süreç grubuna SIGINT, gerekirse SIGTERM/SIGKILL gönderilir.')

    def __init__(self, k):
        super().__init__(k, grup_takip=True)

    def veri_var(self):
        return self.k.veri.taze('gz_gt')

    def durum(self):
        if self.s.calisiyor():
            if self.s.durdurma_t is not None:
                return 'kapaniyor', 'kapatılıyor…'
            return self.saglik()
        if self.veri_var() or gz_calisiyor():
            return 'disaridan', 'kokpit dışında başlatılmış'
        kod = self.s.cikis_kodu()
        if kod not in (None, 0, -2, 130) and self.s.durdurma_t is None:
            return 'hata', 'çıkış kodu %s — günlüğe bak' % kod
        return 'kapali', ''

    def komut(self):
        a = self.k.ayar
        dunya = a.get('gz_dunya', 'senaryo2.world')
        dunya_yolu = os.path.join(cart_sim_paylasim(), 'worlds', dunya)
        ekf_tf = a.get('gz_ekf_tf', True)
        argv = ['ros2', 'launch', 'cart_sim', 'cart_sim.launch.py',
                'world:=' + dunya_yolu,
                'gui:=' + ('true' if a.get('gz_gui', True) else 'false'),
                'rviz:=' + ('true' if a.get('gz_rviz', False) else 'false'),
                'publish_gt_tf:=' + ('false' if ekf_tf else 'true'),
                'publish_map_tf:=' + ('false' if ekf_tf else 'true')]
        if dunya == 'flat.world':
            argv += ['x:=0', 'y:=0', 'z:=0.3', 'yaw:=0']
        return argv, REPO, ros_ortam()


class GazeboTestSurus(Modul):
    ad = 'gz_test'
    baslik = 'Test sürüşü (drive_pattern)'
    kisa = 'Tekrarlanabilir test rotası (~54 s): düz → sol → düz → sağ → düz → fren.'
    uzun = ('ros2 run mergen_localization drive_pattern.py --ros-args -p use_sim_time:=true\n'
            'Başlayınca sürüş modu otomatik Harici olur; rota bitince veya durdurulunca Dur\'a döner.')
    bagimli = ('gz_sim',)

    def saglik(self):
        return 'calisiyor', ''

    def komut(self):
        return (['ros2', 'run', 'mergen_localization', 'drive_pattern.py',
                 '--ros-args', '-p', 'use_sim_time:=true'], REPO, ros_ortam())


class Kopru(Modul):
    ad = 'kopru'
    baslik = 'Araç + sensörler (köprü)'
    kisa = 'Aracı dünyaya koyar; kamera, IMU, GPS verisini ROS\'a, /arac/komut\'u araca taşır.'
    uzun = ('demetal_lane/carla_bridge: Bee1 sensör takımı (ZED2 stereo 640x360 15 Hz, Xsens IMU+GNSS).\n'
            'Yalnız adaptör: dur | klavye | kumanda | ortak (/arac/komut + HizPID).\n'
            'Araç DUR modunda başlar; kusursuz konumu yalnız /demetal/odom olarak verir (TF değil).\n'
            'Komut: carla/calistir.sh control:=dur lane:=false sensors:=bee1 publish_tf:=false gnss_sigma:=0.0 gnss_hz:=10.0')
    bagimli = ('sim',)

    def veri_var(self):
        return self.k.veri.taze('kopru')

    def komut(self):
        a = self.k.ayar
        x, y, yaw = self.k.baslangic()
        return (['bash', os.path.join(CARLA, 'calistir.sh'), 'control:=dur', 'lane:=false',
                 'host:=' + a['host'], 'port:=%d' % a['port'], 'vehicle:=' + self.k.arac_bp(),
                 'spawn:=%.2f,%.2f,%.1f' % (x, y, yaw),
                 'sensors:=' + a['sensorler'], 'publish_tf:=false',
                 'gnss_sigma:=0.0', 'gnss_hz:=10.0'], os.path.join(CARLA, 'veri'), ros_ortam())


class Serit(Modul):
    ad = 'serit'
    baslik = 'Şerit algılama'
    kisa = 'Ön kameradan şeridi bulur (/serit/durum). "Şerit" ve "Rota + Şerit" bunu kullanır.'
    uzun = ('Şerit algılama düğümü (demetal_lane/lane_follow, detector=osm|yolo|cv).\n'
            'Girdi: ön kamera. Çıktı: /serit/durum (JSON: aci_rad, guven, kaynak) + çizimli görüntü (/demetal/serit/goruntu).\n'
            'Açık olması aracı sürmez; yol_takip kaynak olarak "serit" veya "hibrit" seçince kullanır.\n'
            'Not: docs/ogrenme/harita/algi-serit-osm.md')
    bagimli = ('kopru',)

    def veri_var(self):
        return self.k.veri.taze('serit') or self.k.veri.taze('serit_durum') or self.k.veri.taze('serit_komut')

    def komut(self):
        a = self.k.ayar
        return (['ros2', 'run', 'demetal_lane', 'lane_follow', '--ros-args', '-p', 'detector:=' + a['dedektor'],
                 '-p', 'pencere:=' + ('true' if a['serit_pencere'] else 'false')],
                os.path.join(CARLA, 'veri'), ros_ortam())


class Vslam(Modul):
    ad = 'vslam'
    baslik = 'Visual SLAM (RTAB-Map)'
    kisa = 'ZED stereo kamerayla konum + harita. Yalnız kamera; GPS, teker kullanmaz.'
    uzun = ('RTAB-Map stereo: görsel odometri (/vo) + harita + döngü kapatma.\n'
            'Gazebo: gazebo_vslam.launch.py (stereo_info_fix ile /zed2/fix/*; yalnız senaryo2.world\'de anlamlı).\n'
            '• Yeni harita: parkuru gezerek harita çıkarır (arşive harita_<zaman>.db).\n'
            '• Haritada konum bul: kayıtlı haritayı değiştirmeden "neredeyim?" sorar (yarış günü modu).\n'
            'TF\'i kendi çerçevelerinde tutar (vslam_map -> vo_odom), bizim EKF zinciriyle çakışmaz.\n'
            'Not: docs/ogrenme/harita/lokalizasyon-rtabmap.md, plan: docs/ogrenme/vslam-plan.md')
    bagimli = ('kopru',)

    def bagimlilar(self):
        return ('gz_sim',) if self.k.sim_turu == 'gazebo' else ('kopru',)

    def veri_var(self):
        return self.k.veri.taze('vslam')

    def saglik(self):
        if not self.veri_var():
            return 'basliyor', 'kamera bekleniyor…'
        oi = self.k.veri.odom_info or {}
        if oi.get('kayip'):
            return 'uyari', 'odometri KAYIP'
        return 'calisiyor', ''

    def komut(self):
        harita = self.k.vslam_harita()          # None -> yeni harita
        if harita is None:
            os.makedirs(ARSIV_VSLAM, exist_ok=True)
            db = os.path.join(ARSIV_VSLAM, 'harita_%s.db' % zaman())
            ek = ['localization:=false']
        else:
            db = harita
            ek = ['localization:=true']
        self.db = db
        self.k.vslam_basladi(db, harita is not None)
        if self.k.sim_turu == 'gazebo':
            return (['ros2', 'launch', 'mergen_localization', 'gazebo_vslam.launch.py',
                     'database_path:=' + db] + ek, REPO, ros_ortam())
        return (['ros2', 'launch', 'rtabmap_launch', 'rtabmap.launch.py', 'stereo:=true'] + STEREO +
                ['frame_id:=base_link', 'approx_sync:=false', 'use_sim_time:=true', 'qos:=1',
                 'odom_topic:=/vo', 'vo_frame_id:=vo_odom', 'publish_tf_odom:=false',
                 'map_frame_id:=vslam_map', 'rtabmap_viz:=false', 'rviz:=false',
                 'database_path:=' + db] + ek, REPO, ros_ortam())


class Lokalizasyon(Modul):
    ad = 'lokalizasyon'
    baslik = 'Lokalizasyon (EKF)'
    kisa = 'Bizim zincir: teker + IMU (+ RTK\'sız GPS). Araç DURURKEN aç (IMU sapması ölçülür).'
    uzun = ('CARLA: carla_lokalizasyon.launch.py gps_kalibrasyon:=true\n'
            'Gazebo: gazebo_lokalizasyon.launch.py (çalışan cart_sim\'e bağlanır; GPS/sensör seçenekleri kartta).\n'
            'Açılışta araç ~12 s durmalı (jiroskop sapması + GPS datum/kalibrasyonu), yön için 15 m düz gitmeli.\n'
            'Kuşbakışında mavi (yerel EKF) ve turuncu (global EKF) izler.')
    bagimli = ('kopru',)

    def bagimlilar(self):
        return ('gz_sim',) if self.k.sim_turu == 'gazebo' else ('kopru',)

    def hazir_mi(self):
        ok, neden = super().hazir_mi()
        if not ok:
            return False, neden
        if self.k.sim_turu == 'gazebo':
            ekf_tf = self.k.gz_ekf_tf_aktif
            if ekf_tf is False or (ekf_tf is None and gz_gt_tf_calisiyor()):
                return False, 'Gazebo\'yu bu seçenekle yeniden aç ("TF\'i lokalizasyon yayınlasın")'
        return True, ''

    def veri_var(self):
        return self.k.veri.taze('ekf')

    def komut(self):
        if self.k.sim_turu == 'gazebo':
            a = self.k.ayar
            gps = bool(a.get('gz_ekf_gps', True))
            real = bool(a.get('gz_ekf_realistic', True))
            kal = bool(a.get('gz_ekf_kalibrasyon', False)) and gps and real
            sched = str(a.get('gz_ekf_gps_schedule', '0:NORTK')).strip() or '0:NORTK'
            seed = int(a.get('gz_ekf_seed', 1))
            return (['ros2', 'launch', 'mergen_localization', 'gazebo_lokalizasyon.launch.py',
                     'gps:=' + ('true' if gps else 'false'),
                     'realistic:=' + ('true' if real else 'false'),
                     'gps_schedule:=' + sched,
                     'seed:=%d' % seed,
                     'gps_kalibrasyon:=' + ('true' if kal else 'false'),
                     'degerlendirme:=true'], REPO, ros_ortam())
        return (['ros2', 'launch', 'mergen_localization', 'carla_lokalizasyon.launch.py',
                 'gps_kalibrasyon:=true'], REPO, ros_ortam())


class OrtakKontrol(Modul):
    ad = 'kontrol'
    baslik = 'Planlama + kontrol'
    kisa = 'Küresel rota planlama (/plan) ve Pure Pursuit / şerit yol takibi (/arac/komut).'
    uzun = ('ros2 launch mergen_kontrol ortak_kontrol.launch.py\n'
            'CARLA: planlayici (gebze_yol_grafi.json) + yol_takip (/arac/komut).\n'
            'Gazebo: planlayici (duz) + gazebo_adaptor (/cart) + yol_takip (/arac/komut).\n'
            'Rota modunda /odometry/global (Lokalizasyon EKF) gereklidir.')
    bagimli = ('kopru',)

    def __init__(self, k):
        super().__init__(k, grup_takip=True)

    def bagimlilar(self):
        return ('gz_sim',) if self.k.sim_turu == 'gazebo' else ('kopru',)

    def veri_var(self):
        return self.k.veri.taze('kontrol')

    def komut(self):
        a = self.k.ayar
        sim = 'gazebo' if self.k.sim_turu == 'gazebo' else 'carla'
        geojson = mergen_loc_geojson() if sim == 'gazebo' else os.path.join(ROTA_DIR, a['rota'] + '.geojson')
        kaynak = self.k.secili_kaynak if sim == 'carla' else 'rota'
        argv = [
            'ros2', 'launch', 'mergen_kontrol', 'ortak_kontrol.launch.py',
            'sim:=' + sim,
            'geojson:=' + geojson,
            'surus_kaynagi:=' + kaynak,
            'varsayilan_hiz:=%.2f' % float(a['hedef_hiz']),
            'serit_agirlik:=%.2f' % float(a['serit_agirlik']),
        ]
        return argv, REPO, ros_ortam()


class DavranisAgaci(Modul):
    ad = 'davranis'
    baslik = 'Davranış ağacı'
    kisa = 'Direksiyon çevirmez, /karar/komut yayınlar; lokalizasyon hazır olana kadar "konum güvenilmez -> dur" dalında bekler.'
    uzun = ('mergen_davranis/davranis_agaci (uygulayici:=ortak) + mergen_localization/geojson_goals.py (/goals).\n'
            'Ağaç direksiyon çevirmez; güvenlik, trafik ışığı, levha ve görev önceliklerine göre /karar/komut üzerinden\n'
            'yol_takip\'e mod ve hedef hız gönderir (her iki simde de Planlama + kontrol üzerinden yürütülür).\n'
            'Lokalizasyon hazır olana kadar "konum güvenilmez -> dur" dalında bekler (normal).')
    bagimli = ('kopru', 'lokalizasyon')

    def __init__(self, k):
        super().__init__(k, grup_takip=True)
        self.goals_s = Surec('davranis_goals', grup_takip=True)
        self.rota_modu = False

    def bagimlilar(self):
        return ('gz_sim', 'lokalizasyon') if self.k.sim_turu == 'gazebo' else ('kopru', 'lokalizasyon')

    def geojson_yolu(self):
        if self.k.sim_turu == 'gazebo':
            return mergen_loc_geojson()
        return os.path.join(ROTA_DIR, self.k.ayar['rota'] + '.geojson')

    def hazir_mi(self):
        ok, neden = super().hazir_mi()
        if not ok:
            return False, neden
        y = self.geojson_yolu()
        if not os.path.isfile(y):
            return False, 'GEOJSON rota dosyası bulunamadı: %s' % y
        return True, ''

    def veri_var(self):
        return self.k.veri.taze('karar')

    def durum(self):
        if self.s.calisiyor() or self.goals_s.calisiyor():
            if self.s.durdurma_t is not None or self.goals_s.durdurma_t is not None:
                return 'kapaniyor', 'kapatılıyor…'
            gkod = self.goals_s.cikis_kodu()
            if not self.goals_s.calisiyor() and gkod not in (None, 0, -2, 130):
                return 'uyari', 'geojson_goals durdu (çıkış %s)' % gkod
            return self.saglik()
        return super().durum()

    def ac(self):
        self.k.agac_yeniden_baslat_gerekli = False
        goals_argv = ['ros2', 'run', 'mergen_localization', 'geojson_goals.py',
                      '--ros-args', '-p', 'geojson_file:=' + self.geojson_yolu(), '-p', 'use_sim_time:=true']
        self.goals_s.basla(goals_argv, REPO, ros_ortam())
        try:
            ana_komut = super().ac()
        except Exception:
            self.goals_s.durdur()
            raise
        return ana_komut + '\n    $ ' + self.goals_s.komut

    def kapat(self):
        self.s.durdur()
        self.goals_s.durdur()
        self.rota_modu = False

    def komut(self):
        sim = 'gazebo' if self.k.sim_turu == 'gazebo' else 'carla'
        geojson = 'auto' if sim == 'gazebo' else self.geojson_yolu()
        argv = ['ros2', 'launch', 'mergen_davranis', 'davranis_agaci.launch.py',
                'sim:=' + sim, 'uygulayici:=ortak', 'geojson:=' + geojson]
        if sim == 'carla':
            rota = self.k.ayar['rota']
            argv.append('rota_adi:=' + rota)
            if self.rota_modu:
                argv.extend(['gorev_turleri:=', 'varsayilan_gorev_turu:=gecis', 'tum_gorevler_gecis:=true'])
            else:
                turler = gorev_turleri_metni(self.k.ayar, rota)
                if turler:
                    argv.append('gorev_turleri:=' + turler)
        else:
            argv.append('rota_adi:=')
            if self.rota_modu:
                argv.extend(['gorev_turleri:=', 'varsayilan_gorev_turu:=gecis', 'tum_gorevler_gecis:=true'])
        return argv, REPO, ros_ortam()


class Kayit(Modul):
    ad = 'kayit'
    baslik = 'Kayıt (rosbag)'
    kisa = 'Sensör ve konum konularını arşive kaydeder; sonra aynı veriyle tekrar deneriz.'
    uzun = ('ros2 bag record -> ~/Desktop/Dematal-YZT-arsiv/{vslam|gazebo}/kayit_<zaman>/\n'
            'Repo içine yazmaz; git\'e girmez.\n'
            'Gazebo: ' + ' '.join(GZ_KAYIT_KONULARI) + ' (+ isteğe bağlı ZED stereo)')
    bagimli = ('kopru',)

    def __init__(self, k):
        super().__init__(k)
        self.klasor = None

    def bagimlilar(self):
        return ('gz_sim',) if self.k.sim_turu == 'gazebo' else ('kopru',)

    def saglik(self):
        return 'calisiyor', ''

    def komut(self):
        if self.k.sim_turu == 'gazebo':
            os.makedirs(ARSIV_GAZEBO, exist_ok=True)
            self.klasor = os.path.join(ARSIV_GAZEBO, 'kayit_%s' % zaman())
            konular = list(GZ_KAYIT_KONULARI)
            if self.k.ayar.get('gz_kayit_zed', False):
                konular += GZ_ZED_KONULARI
            return (['ros2', 'bag', 'record', '-s', 'sqlite3', '-o', self.klasor] + konular,
                    ARSIV_GAZEBO, ros_ortam())
        os.makedirs(ARSIV_VSLAM, exist_ok=True)
        self.klasor = os.path.join(ARSIV_VSLAM, 'kayit_%s' % zaman())
        return (['ros2', 'bag', 'record', '-s', 'sqlite3', '-o', self.klasor] + KAYIT_KONULARI,
                ARSIV_VSLAM, ros_ortam())


class RtabmapPencere(Modul):
    ad = 'rtabmap_viz'
    baslik = 'RTAB-Map penceresi'
    kisa = 'RTAB-Map\'in kendi arayüzü: 3B harita, döngü kapatmalar, ayrıntılı istatistik.'
    uzun = ('rtabmap_viz (ayrı pencere). VSLAM\'i ayrıntılı incelemek için; sürüş için kokpitteki VSLAM\n'
            'ekranı yeterli. Çerçeve kenarı yeşil yanarsa döngü kapatma, arka plan kırmızıysa odometri kayıp.')
    bagimli = ('vslam',)

    def saglik(self):
        return 'calisiyor', ''

    def komut(self):
        if self.k.sim_turu == 'gazebo':
            l_img, r_img = '/zed2/fix/left/image_raw', '/zed2/fix/right/image_raw'
            l_info, r_info = '/zed2/fix/left/camera_info', '/zed2/fix/right/camera_info'
        else:
            l_img, r_img = '%s/left/image_rect_gray' % ZED, '%s/right/image_rect_gray' % ZED
            l_info, r_info = '%s/left/camera_info' % ZED, '%s/right/camera_info' % ZED
        argv = ['ros2', 'run', 'rtabmap_viz', 'rtabmap_viz', os.path.expanduser('~/.ros/rtabmap_gui.ini'),
                '--ros-args', '-r', '__ns:=/rtabmap', '-p', 'use_sim_time:=true',
                '-p', 'subscribe_stereo:=true', '-p', 'subscribe_odom_info:=true', '-p', 'frame_id:=base_link',
                '-p', 'approx_sync:=false', '-p', 'qos_image:=1', '-p', 'qos_camera_info:=1', '-p', 'qos_odom:=1',
                '-p', 'odometry_node_name:=stereo_odometry',
                '-r', 'left/image_rect:=' + l_img,
                '-r', 'right/image_rect:=' + r_img,
                '-r', 'left/camera_info:=' + l_info,
                '-r', 'right/camera_info:=' + r_info,
                '-r', 'odom:=/vo']
        return argv, REPO, ros_ortam()


class Rviz(Modul):
    ad = 'rviz'
    baslik = 'RViz'
    kisa = 'ROS\'un genel 3B görüntüleyicisi: TF ağacı, konular, nokta bulutları.'
    uzun = ('CARLA: carla/calistir.sh rviz (demetal.rviz). Gazebo: cart_sim/rviz/cart.rviz.\n'
            'Gazebo\'da "TF\'i lokalizasyon yayınlasın" açıkken EKF kapalıysa TF ağacında odom->base_link olmaz.\n'
            'TF ve ham konuları incelemek için aç.')
    bagimli = ('kopru',)

    def bagimlilar(self):
        return ('gz_sim',) if self.k.sim_turu == 'gazebo' else ('kopru',)

    def saglik(self):
        return 'calisiyor', ''

    def komut(self):
        if self.k.sim_turu == 'gazebo':
            rviz_yolu = os.path.join(cart_sim_paylasim(), 'rviz', 'cart.rviz')
            return ['rviz2', '-d', rviz_yolu, '--ros-args', '-p', 'use_sim_time:=true'], REPO, ros_ortam()
        return ['bash', os.path.join(CARLA, 'calistir.sh'), 'rviz'], REPO, ros_ortam()


class Bee1Ek(Modul):
    """Arkadasin panelindeki Bee1 ek zincirleri. calistir.sh engel|can Humble'da yok (exit 1);
    arayuzde gorunur ama acilamaz, nedenini soyler."""
    bagimli = ('kopru',)
    desteklenmiyor = ('Humble\'a uyarlanmadı: bizim araçta LiDAR yok, CAN Bee1\'e özel. '
                      'Orijinali ~/demetal_carla/demetal_sim_kurulum_v1 (Foxy).')

    def durum(self):
        return 'yok', 'Humble\'a uyarlanmadı'

    def hazir_mi(self):
        return False, self.desteklenmiyor

    def komut(self):
        return ['bash', os.path.join(CARLA, 'calistir.sh'), self.ad], REPO, ros_ortam()


class Engel(Bee1Ek):
    ad = 'engel'
    baslik = 'LiDAR engel zinciri (Bee1)'
    kisa = 'Velodyne nokta bulutundan engel çıkarır (Patchwork++ + DBSCAN → /obstacles).'
    uzun = 'calistir.sh engel. ' + Bee1Ek.desteklenmiyor


class Can(Bee1Ek):
    ad = 'can'
    baslik = 'CAN emülatörü (Bee1)'
    kisa = 'Aracı gerçek Bee1\'in CAN mesajlarıyla sürer; köprü "Harici" moda geçer.'
    uzun = 'calistir.sh can. ' + Bee1Ek.desteklenmiyor


SIRA = [Sim, GazeboSim, Kopru, GazeboTestSurus, Serit, Vslam, Lokalizasyon, OrtakKontrol, DavranisAgaci, Kayit, RtabmapPencere, Rviz, Engel, Can]
