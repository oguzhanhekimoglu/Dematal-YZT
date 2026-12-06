"""Kokpitin baslatip durdurdugu parcalar (moduller).

Her modul bir ya da birkac terminal komutudur. Kokpit komutu kendi oturumunda (setsid) baslatir,
ciktisini carla/veri/loglar/kokpit_<ad>_<zaman>.log'a yazar ve kapatirken once SIGINT (Ctrl-C) gonderir:
ROS dugumleri boylece temiz kapanir (kopru senkron modu geri alir, araci siler). 8 s icinde kapanmazsa
SIGTERM, 12 s'de SIGKILL.

Saglik (isik) yalniz "surec calisiyor mu"ya degil, "veri geliyor mu"ya bakar: calisan ama veri
uretmeyen bir dugum sari gorunur.
"""
import os
import signal
import subprocess
import time

BURASI = os.path.dirname(os.path.abspath(__file__))
CARLA = os.path.dirname(BURASI)
REPO = os.path.dirname(CARLA)
LOG_DIR = os.path.join(CARLA, 'veri', 'loglar')
ARSIV_VSLAM = os.path.expanduser('~/Desktop/Dematal-YZT-arsiv/vslam')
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
    '/demetal/waypoint_durum', '/imu/data', '/gnss',
    ZED + '/left/image_rect_gray', ZED + '/right/image_rect_gray',
    ZED + '/left/camera_info', ZED + '/right/camera_info', ZED + '/imu/data',
    '/vo', '/rtabmap/odom_info', '/odometry/local', '/odometry/global',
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


def zaman():
    return time.strftime('%Y%m%d_%H%M%S')


def rotalar():
    try:
        return sorted(f[:-8] for f in os.listdir(ROTA_DIR) if f.endswith('.geojson'))
    except OSError:
        return ['ucuncutur']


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
    def __init__(self, ad):
        self.ad = ad
        self.p = None
        self.log_yolu = None
        self.durdurma_t = None
        self.komut = ''

    def basla(self, argv, cwd=None, env=None):
        os.makedirs(LOG_DIR, exist_ok=True)
        self.log_yolu = os.path.join(LOG_DIR, 'kokpit_%s_%s.log' % (self.ad, zaman()))
        log = open(self.log_yolu, 'w')
        self.komut = ' '.join(argv)
        log.write('$ %s\n\n' % self.komut)
        log.flush()
        self.p = subprocess.Popen(argv, cwd=cwd or REPO, env=env, stdout=log, stderr=subprocess.STDOUT,
                                  stdin=subprocess.DEVNULL, start_new_session=True)
        self.durdurma_t = None

    def calisiyor(self):
        return self.p is not None and self.p.poll() is None

    def cikis_kodu(self):
        return None if self.p is None else self.p.poll()

    def durdur(self):
        if not self.calisiyor():
            return
        self.durdurma_t = time.time()
        self._sinyal(signal.SIGINT)

    def _sinyal(self, s):
        try:
            os.killpg(self.p.pid, s)
        except (ProcessLookupError, PermissionError):
            pass

    def bekcilik(self):
        """Zamanlayicidan cagrilir: kapanmakta direnen sureci sertlestirerek durdurur."""
        if self.durdurma_t is None or not self.calisiyor():
            return
        gecen = time.time() - self.durdurma_t
        if gecen > 12:
            self._sinyal(signal.SIGKILL)
        elif gecen > 8:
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

    def __init__(self, kokpit):
        self.k = kokpit
        self.s = Surec(self.ad)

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
        for b in self.bagimli:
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


class Kopru(Modul):
    ad = 'kopru'
    baslik = 'Araç + sensörler (köprü)'
    kisa = 'Aracı dünyaya koyar; kamera, IMU, GPS verisini ROS\'a, sürüş komutlarını araca taşır.'
    uzun = ('demetal_lane/carla_bridge: Bee1 sensör takımı (ZED2 stereo 640x360 15 Hz, Xsens IMU+GNSS).\n'
            'Araç DUR modunda başlar; kim süreceğini aşağıdan istediğin an değiştirebilirsin.\n'
            'Kusursuz konumu yalnız /demetal/odom konusu olarak verir (TF değil): TF zincirini\n'
            'bizim lokalizasyon kullanır.\n'
            'Komut: carla/calistir.sh control:=dur lane:=false sensors:=bee1 publish_tf:=false gnss_sigma:=0.0 gnss_hz:=10.0')
    bagimli = ('sim',)

    def veri_var(self):
        return self.k.veri.taze('kopru')

    def komut(self):
        a = self.k.ayar
        x, y, yaw = self.k.baslangic()
        return (['bash', os.path.join(CARLA, 'calistir.sh'), 'control:=dur', 'lane:=false',
                 'host:=' + a['host'], 'port:=%d' % a['port'], 'vehicle:=' + self.k.arac_bp(),
                 'spawn:=%.2f,%.2f,%.1f' % (x, y, yaw), 'target_speed:=%.2f' % a['hedef_hiz'],
                 'rota:=' + a['rota'], 'sensors:=' + a['sensorler'], 'publish_tf:=false',
                 'gnss_sigma:=0.0', 'gnss_hz:=10.0'], os.path.join(CARLA, 'veri'), ros_ortam())


class Serit(Modul):
    ad = 'serit'
    baslik = 'Şerit algılama'
    kisa = 'Ön kameradan şeridi bulur, direksiyon önerir. "Şerit takibi" sürüşü bunu kullanır.'
    uzun = ('Arkadaşın osm şerit takipçisi (demetal_lane/lane_follow, detector=osm).\n'
            'Girdi: ön kamera. Çıktı: /line (direksiyon açısı) + çizimli görüntü (/demetal/serit/goruntu).\n'
            'Açık olması aracı sürmez; sadece "Şerit takibi" modu seçilince araç onun önerisiyle gider.\n'
            'Not: docs/ogrenme/harita/algi-serit-osm.md')
    bagimli = ('kopru',)

    def veri_var(self):
        return self.k.veri.taze('serit') or self.k.veri.taze('serit_komut')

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
            '• Yeni harita: parkuru gezerek harita çıkarır (arşive harita_<zaman>.db).\n'
            '• Haritada konum bul: kayıtlı haritayı değiştirmeden "neredeyim?" sorar (yarış günü modu).\n'
            'TF\'i kendi çerçevelerinde tutar (vslam_map -> vo_odom), bizim EKF zinciriyle çakışmaz.\n'
            'Not: docs/ogrenme/harita/lokalizasyon-rtabmap.md, plan: docs/ogrenme/vslam-plan.md')
    bagimli = ('kopru',)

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
        return (['ros2', 'launch', 'rtabmap_launch', 'rtabmap.launch.py', 'stereo:=true'] + STEREO +
                ['frame_id:=base_link', 'approx_sync:=false', 'use_sim_time:=true', 'qos:=1',
                 'odom_topic:=/vo', 'vo_frame_id:=vo_odom', 'publish_tf_odom:=false',
                 'map_frame_id:=vslam_map', 'rtabmap_viz:=false', 'rviz:=false',
                 'database_path:=' + db] + ek, REPO, ros_ortam())


class Lokalizasyon(Modul):
    ad = 'lokalizasyon'
    baslik = 'Lokalizasyon (EKF)'
    kisa = 'Bizim zincir: teker + IMU (+ RTK\'sız GPS). Araç DURURKEN aç (IMU sapması ölçülür).'
    uzun = ('mergen_localization/carla_lokalizasyon.launch.py gps_kalibrasyon:=true\n'
            'Yerel EKF: teker + IMU. Global EKF: + RTK\'sız GPS (~0,8 m kayan), start\'ta ofset kalibrasyonu.\n'
            'Açılışta araç ~10 s durmalı (jiroskop sapması + GPS kalibrasyonu), yön için 15 m düz gitmeli.\n'
            'Kuşbakışında turuncu çizgi. Sonuçlar: mergen_ws/README.md "CARLA\'da lokalizasyon"')
    bagimli = ('kopru',)

    def veri_var(self):
        return self.k.veri.taze('ekf')

    def komut(self):
        return (['ros2', 'launch', 'mergen_localization', 'carla_lokalizasyon.launch.py',
                 'gps_kalibrasyon:=true'], REPO, ros_ortam())


class Kayit(Modul):
    ad = 'kayit'
    baslik = 'Kayıt (rosbag)'
    kisa = 'Kamera + IMU + GPS + konumları arşive kaydeder; sonra aynı veriyle tekrar deneriz.'
    uzun = ('ros2 bag record -> ~/Desktop/Dematal-YZT-arsiv/vslam/kayit_<zaman>/\n'
            'İki gri kamera 15 Hz ~7 MB/s: 2 dakika ≈ 1 GB. Git\'e girmez.\n'
            'Konular: ' + ' '.join(KAYIT_KONULARI))
    bagimli = ('kopru',)

    def __init__(self, k):
        super().__init__(k)
        self.klasor = None

    def saglik(self):
        return 'calisiyor', ''

    def komut(self):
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
        argv = ['ros2', 'run', 'rtabmap_viz', 'rtabmap_viz', os.path.expanduser('~/.ros/rtabmap_gui.ini'),
                '--ros-args', '-r', '__ns:=/rtabmap', '-p', 'use_sim_time:=true',
                '-p', 'subscribe_stereo:=true', '-p', 'subscribe_odom_info:=true', '-p', 'frame_id:=base_link',
                '-p', 'approx_sync:=false', '-p', 'qos_image:=1', '-p', 'qos_camera_info:=1', '-p', 'qos_odom:=1',
                '-p', 'odometry_node_name:=stereo_odometry',
                '-r', 'left/image_rect:=%s/left/image_rect_gray' % ZED,
                '-r', 'right/image_rect:=%s/right/image_rect_gray' % ZED,
                '-r', 'left/camera_info:=%s/left/camera_info' % ZED,
                '-r', 'right/camera_info:=%s/right/camera_info' % ZED,
                '-r', 'odom:=/vo']
        return argv, REPO, ros_ortam()


class Rviz(Modul):
    ad = 'rviz'
    baslik = 'RViz'
    kisa = 'ROS\'un genel 3B görüntüleyicisi: TF ağacı, konular, nokta bulutları.'
    uzun = ('carla/calistir.sh rviz (demetal.rviz düzeni). Kokpitteki kuşbakışı çoğu iş için yeterli;\n'
            'RViz\'i TF ve ham konuları incelemek için aç.')
    bagimli = ('kopru',)

    def saglik(self):
        return 'calisiyor', ''

    def komut(self):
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


SIRA = [Sim, Kopru, Serit, Vslam, Lokalizasyon, Kayit, RtabmapPencere, Rviz, Engel, Can]
