#!/usr/bin/env python3
"""Demetal-YZT CARLA kokpiti, surum 2 (06.12.2026).

Aydinlik tema, solda sayfalar:
  Baslarken      simulator + arac (+ "Hepsini sirayla ac"), ne calisiyor ozeti
  Surus          kim suruyor: Dur / Klavye / Kumanda / Rota / Serit / Rota+Serit / Harici (calisirken degisir),
                 hiz ve serit payi canli ayar, on kamera + kusbakisi
  Konum & VSLAM  RTAB-Map, EKF, anlik hata, VSLAM kamerasi + kusbakisi
  Senaryo        arkadasin panelinin harita/engel/baslangic duzenleyicisi (ayni dosya bicimi)
  Kayitlar       rosbag (sensor) + CARLA kaydedici (oynatma dahil)
  Sistem         butun parcalar + gunlukleri, gomulu RViz, kokpit gunlugu
  Yardim         kullanim, sozluk, sorun cozme
Ekranlar "Ayri pencere" ile ikinci monitore alinabilir.

CARLA baglantisi kurallari (06.12.2026 dersleri):
  * Porta TCP ile "acik mi" diye baglanma -> CARLA segfault. /proc/net/tcp'ye bakilir (moduller.port_acik).
  * Port acik != hazir. sim_baslat.py "hazir" deyip cikana kadar kimse baglanmaz.
  * Kopru senkron moddayken YENI istemci sunucuyu kilitler. Kokpit baglantisini kopruden ONCE kurar ve korur
    (senaryo, hava, CARLA kaydi icin); kopru aciksa yeniden baglanmaz.

Calistirma: ./kokpit.sh
"""
import json
import os
import signal
import sys
import time

BURASI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, BURASI)
# carla Python paketi venv'de. SONA eklenir: sistemin numpy/cv2'si (ROS 2 Humble'inki) once bulunur.
sys.path.append(os.path.expanduser('~/.venvs/carla/lib/python3.10/site-packages'))

from PyQt5 import QtCore, QtGui, QtWidgets  # noqa: E402
from PyQt5.QtCore import Qt  # noqa: E402

import moduller as M  # noqa: E402
import tema as T  # noqa: E402
from carla_baglanti import Carla  # noqa: E402
from ortak import ARACLAR, KAYITLAR, yeni_senaryo  # noqa: E402
from ros_veri import RosIs, Veri  # noqa: E402
from sayfalar import (MOD_AD, BaslarkenSayfasi, KayitSayfasi, KonumSayfasi,  # noqa: E402
                      SistemSayfasi, SurusSayfasi, YardimSayfasi)
from senaryo import SenaryoSayfasi  # noqa: E402

AYAR_DOSYASI = os.path.expanduser('~/.config/demetal_kokpit.json')
VARSAYILAN = {
    'simulator': 'carla', 'gz_dunya': 'senaryo2.world', 'gz_gui': True, 'gz_rviz': False,
    'gz_ekf_tf': True, 'gz_ekf_gps': True, 'gz_ekf_realistic': True,
    'gz_ekf_gps_schedule': '0:NORTK', 'gz_ekf_seed': 1, 'gz_ekf_kalibrasyon': False,
    'gz_kayit_zed': False,
    'host': '127.0.0.1', 'port': 2000, 'kalite': 'Yuksek', 'ekransiz': False, 'sensorler': 'bee1',
    'rota': 'ucuncutur', 'gorev_turleri': {},
    'dedektor': 'osm', 'serit_pencere': False, 'serit_agirlik': 0.6,
    'rviz_otomatik': False, 'senaryo_yolu': None, 'groot2_yolu': '',
}
SAYFALAR = [('baslarken', '⌂', 'Başlarken'), ('surus', '◎', 'Sürüş'), ('konum', '⌖', 'Konum ve VSLAM'),
            ('senaryo', '✎', 'Senaryo'), ('kayit', '●', 'Kayıtlar'), ('sistem', '⚙', 'Sistem'),
            ('yardim', '?', 'Yardım')]


class Kokpit(QtWidgets.QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle('Demetal-YZT Kokpit')
        self.veri = Veri()
        self.ros = RosIs(self.veri)
        self.c = Carla()
        self._ayar = dict(VARSAYILAN)
        try:
            self._ayar.update(json.load(open(AYAR_DOSYASI)))
        except (OSError, ValueError):
            pass
        self.senaryo, self.senaryo_yolu, self.senaryo_kirli = yeni_senaryo(), None, False
        if self._ayar.get('senaryo_yolu') and os.path.isfile(self._ayar['senaryo_yolu']):
            try:
                self.senaryo.update(json.load(open(self._ayar['senaryo_yolu'], encoding='utf-8')))
                self.senaryo_yolu = self._ayar['senaryo_yolu']
            except (OSError, ValueError):
                pass
        self.moduller = {}
        for sinif in M.SIRA:
            m = sinif(self)
            self.moduller[m.ad] = m
        self.tuslar = set()
        self.geri_vites = False
        self.yon = 0.0
        self.gz_ekf_tf_aktif = None
        self.agac_yeniden_baslat_gerekli = False
        self.secili_kaynak = 'rota'
        self._kontrol_onceki = False
        self._bekleyen_davranis = None
        self._onceki_durum = {}
        if self.moduller['gz_sim'].durum()[0] == 'disaridan':
            self.gz_mod = 'harici'
            self._onceki_durum['gz_sim'] = 'disaridan'
        else:
            self.gz_mod = 'dur'
        self.veri.sim_turu = self.sim_turu
        self.carla_kayit_yolu = None
        self._oto = None                 # "Hepsini sirayla ac" adimi
        self._son_baglanma = 0.0
        self._kopru_onceki = False
        self._kayit_yazi = 'rosbag'
        self._arayuz()
        self.resize(1680, 1000)
        t = QtCore.QTimer(self)
        t.timeout.connect(self.tazele)
        t.start(100)
        t2 = QtCore.QTimer(self)
        t2.timeout.connect(self.klavye_dongusu)
        t2.start(50)
        QtWidgets.QApplication.instance().installEventFilter(self)
        self.gunluk('Kokpit açıldı (%s). Başlamak için: Başlarken.' %
                    ('Gazebo' if self.sim_turu == 'gazebo' else 'CARLA → "Hepsini sırayla aç"'))
        if self.sim_turu == 'gazebo' and self.gz_mod == 'harici':
            self.gunluk('Dışarıda açık Gazebo algılandı: başlangıç sürüş modu Harici (kokpit /cart\'a yayınlamaz).')

    # ================================================================== simulator secimi
    @property
    def sim_turu(self):
        t = self._ayar.get('simulator', 'carla')
        return t if t in ('carla', 'gazebo') else 'carla'

    def sim_aktif_mi(self):
        if self._oto is not None or M.port_acik(self._ayar['port']) or M.gz_calisiyor():
            return True
        if self.moduller['sim'].durdurucu.calisiyor():
            return True
        return any(m.s.calisiyor() or (hasattr(m, 'goals_s') and m.goals_s.calisiyor())
                   or m.durum()[0] in ('basliyor', 'calisiyor', 'uyari', 'kapaniyor', 'disaridan')
                   for m in self.moduller.values())

    def davranis_acik_mi(self):
        return self.moduller['davranis'].durum()[0] in ('basliyor', 'calisiyor', 'uyari', 'disaridan')

    def simulator_sec(self, tur):
        if tur not in ('carla', 'gazebo') or tur == self.sim_turu:
            return
        if self.sim_aktif_mi():
            self.durum_mesaji('Simülatör değiştirilemez: önce çalışan simülatörü ve parçaları durdur.')
            return
        self.ayar_yaz('simulator', tur)
        self.veri.sim_turu = tur
        self.gz_mod = 'harici' if (tur == 'gazebo' and self.moduller['gz_sim'].durum()[0] == 'disaridan') else 'dur'
        self.secili_kaynak = 'rota'
        self._kontrol_onceki = False
        self._bekleyen_davranis = None
        self.tuslar.clear()
        self.yon = 0.0
        self.geri_vites = False
        self._sim_modu_uygula()
        self.gunluk('Simülatör seçildi: %s' % ('Gazebo' if tur == 'gazebo' else 'CARLA'))

    def _sim_modu_uygula(self):
        gz = self.sim_turu == 'gazebo'
        self.marka_alt.setText('Gazebo simülasyonu · TEKNOFEST Robotaksi' if gz
                               else 'CARLA simülasyonu · TEKNOFEST Robotaksi')
        self.senaryo_uyari.setVisible(gz)
        self.senaryo_sayfasi.setEnabled(not gz)
        self.senaryo_sayfasi.setToolTip(
            'yalnız CARLA: başlangıç noktası, engeller ve hava CARLA API\'sine bağlıdır.' if gz else '')
        for s in self.sayfalar.values():
            if hasattr(s, 'sim_modu_uygula'):
                s.sim_modu_uygula(gz)
        for s in ('surus', 'konum'):
            self.sayfalar[s].kus.update()
        self.sayfalar['surus'].serit_ekran.update()
        self.sayfalar['konum'].vslam_ekran.update()

    # ================================================================== ayarlar
    @property
    def ayar(self):
        """Modullerin okudugu ayarlar (senaryodaki hava ve hiz dahil)."""
        a = dict(self._ayar)
        a['hava'] = self.senaryo.get('hava', 'gebze_sabah')
        a['hedef_hiz'] = float(self.senaryo.get('hedef_hiz', 3.0))
        return a

    def ayar_yaz(self, k, v):
        self._ayar[k] = v
        try:
            os.makedirs(os.path.dirname(AYAR_DOSYASI), exist_ok=True)
            with open(AYAR_DOSYASI, 'w') as f:
                json.dump(self._ayar, f, indent=1)
        except OSError:
            pass

    def baslangic(self):
        return self.senaryo['baslangic']

    def arac_bp(self):
        return ARACLAR.get(self.senaryo.get('arac', 'demetal'), ARACLAR['demetal'])[1]

    def vslam_harita(self):
        return self.sayfalar['konum'].vslam_kutu.currentData()

    def vslam_basladi(self, db, konum_bul):
        with self.veri.lock:
            self.veri.vslam.sifirla()
            self.veri.hizalama_dosyasi = db + '.hizalama.json'
            self.veri.hizalama_yukle = konum_bul
            self.veri.son_eslesme = None
            self.veri.eslesme_sayisi = 0
        self.sayfalar['konum'].vslam_ekran.harita_modu = konum_bul

    # ================================================================== arayuz
    def _arayuz(self):
        merkez = QtWidgets.QWidget()
        merkez.setObjectName('sayfa')
        self.setCentralWidget(merkez)
        dikey = QtWidgets.QVBoxLayout(merkez)
        dikey.setContentsMargins(0, 0, 0, 0)
        dikey.setSpacing(0)

        # --- ust serit
        ust = QtWidgets.QFrame()
        ust.setObjectName('ust')
        ul = QtWidgets.QHBoxLayout(ust)
        ul.setContentsMargins(18, 10, 18, 10)
        ul.setSpacing(12)
        logo = T.etiket('D')
        logo.setFixedSize(34, 34)
        logo.setAlignment(Qt.AlignCenter)
        logo.setStyleSheet('background: %s; color: white; border-radius: 8px; font-weight: 800; font-size: 14pt;'
                           % T.R['mavi'])
        ul.addWidget(logo)
        mk = QtWidgets.QVBoxLayout()
        mk.setSpacing(0)
        mk.addWidget(T.etiket('Demetal-YZT Kokpit', 'marka'))
        self.marka_alt = T.etiket('CARLA simülasyonu · TEKNOFEST Robotaksi', 'marka_alt')
        mk.addWidget(self.marka_alt)
        ul.addLayout(mk)
        ul.addSpacing(24)
        self.ust_hap = {}
        for ad, yazi in (('sim', 'Simülatör'), ('kopru', 'Araç'), ('mod', 'Sürüş'), ('hiz', 'Hız'),
                         ('kayit', 'Kayıt')):
            k = QtWidgets.QVBoxLayout()
            k.setSpacing(1)
            k.addWidget(T.etiket(yazi.upper(), 'ust_yazi'))
            h = T.Hap()
            k.addWidget(h)
            ul.addLayout(k)
            self.ust_hap[ad] = h
        ul.addStretch(1)
        ul.addWidget(T.dugme('■  Her şeyi kapat', 'tehlike', 'Bütün parçaları ve simülatörü kapatır.',
                             lambda: self.hepsini_kapat(sim_de=True)))
        dikey.addWidget(ust)

        govde = QtWidgets.QHBoxLayout()
        govde.setContentsMargins(0, 0, 0, 0)
        govde.setSpacing(0)
        dikey.addLayout(govde, 1)

        # --- sol gezinme
        gez = QtWidgets.QFrame()
        gez.setObjectName('gezinme')
        gez.setFixedWidth(210)
        gl = QtWidgets.QVBoxLayout(gez)
        gl.setContentsMargins(10, 14, 10, 14)
        gl.setSpacing(4)
        self.gez_dugmeleri = {}
        grup = QtWidgets.QButtonGroup(self)
        for ad, simge, yazi in SAYFALAR:
            b = QtWidgets.QPushButton('%s   %s' % (simge, yazi))
            b.setObjectName('gez')
            b.setCheckable(True)
            b.setCursor(Qt.PointingHandCursor)
            b.clicked.connect(lambda _c, a=ad: self.sayfa_ac(a))
            grup.addButton(b)
            gl.addWidget(b)
            self.gez_dugmeleri[ad] = b
            if ad == 'kayit':
                gl.addSpacing(10)
                gl.addWidget(T.ayrac())
                gl.addSpacing(10)
        gl.addStretch(1)
        self.gez_alt = T.etiket('', 'aciklama', True)
        gl.addWidget(self.gez_alt)
        govde.addWidget(gez)

        # --- sayfalar
        self.yigin = QtWidgets.QStackedWidget()
        self.sayfalar = {}
        self._kap = {}
        self.sayfalar['sistem'] = None        # gunluk() erken cagrilirsa
        for ad, sinif in (('sistem', SistemSayfasi), ('baslarken', BaslarkenSayfasi), ('surus', SurusSayfasi),
                          ('konum', KonumSayfasi), ('senaryo', None), ('kayit', KayitSayfasi),
                          ('yardim', YardimSayfasi)):
            if ad == 'senaryo':
                s = QtWidgets.QWidget()
                l = QtWidgets.QVBoxLayout(s)
                l.setContentsMargins(24, 18, 24, 18)
                l.setSpacing(14)
                b = T.etiket('Senaryo')
                b.setStyleSheet('font-size: 16pt; font-weight: 700;')
                l.addWidget(b)
                l.addWidget(T.etiket('Aracın başlangıç noktası, yoldaki engeller ve hava. Simülatör kapalıyken de '
                                     'düzenleyip kaydedebilirsin.', 'aciklama'))
                self.senaryo_uyari = T.etiket(
                    '⚠ Senaryo düzenleyici yalnız CARLA içindir (araç spawn, engeller ve hava CARLA\'ya bağlıdır). '
                    'Gazebo dünyasını "Başlarken"den seç.',
                    sar=True)
                self.senaryo_uyari.setStyleSheet(
                    'background: %s; color: #6b4a00; border-radius: 6px; padding: 8px 10px;' % T.R['sari_acik'])
                self.senaryo_uyari.hide()
                l.addWidget(self.senaryo_uyari)
                self.senaryo_sayfasi = SenaryoSayfasi(self)
                l.addWidget(self.senaryo_sayfasi, 1)
                self.sayfalar[ad] = self.senaryo_sayfasi
                self._kap[ad] = s
            else:
                self.sayfalar[ad] = self._kap[ad] = sinif(self)
        for ad, _s, _y in SAYFALAR:
            self.yigin.addWidget(self._kap[ad])
        govde.addWidget(self.yigin, 1)
        self.sayfalar['baslarken'].ayarlari_yukle()
        self.sayfalar['surus'].ayarlari_yukle()
        self.sayfalar['konum'].ayarlari_yukle()
        self.sayfalar['kayit'].ayarlari_yukle()
        self.senaryo_degisti()
        self._sim_modu_uygula()
        self.statusBar().showMessage('Hazır.')
        self.sayfa_ac('baslarken')

    def sayfa_ac(self, ad):
        self.yigin.setCurrentWidget(self._kap[ad])
        self.gez_dugmeleri[ad].setChecked(True)
        if ad == 'kayit':
            self.sayfalar['kayit'].listeleri_doldur()

    def aktif_sayfa(self):
        w = self.yigin.currentWidget()
        return [self.sayfalar[a] for a, k in self._kap.items() if k is w][0]

    def gunluk(self, metin):
        s = self.sayfalar.get('sistem')
        if s is not None:
            s.gunluk_kutu.appendPlainText(time.strftime('[%H:%M:%S] ') + metin)
        self.statusBar().showMessage(metin.split('\n')[0], 8000)

    def durum_mesaji(self, metin):
        self.gunluk(metin)

    def senaryo_degisti(self):
        ad = os.path.basename(self.senaryo_yolu) if self.senaryo_yolu else 'kaydedilmemiş senaryo'
        self.setWindowTitle('Demetal-YZT Kokpit — %s%s' % (ad, ' *' if self.senaryo_kirli else ''))
        if self.senaryo_yolu and self._ayar.get('senaryo_yolu') != self.senaryo_yolu:
            self.ayar_yaz('senaryo_yolu', self.senaryo_yolu)

    # ================================================================== moduller
    def kopru_acik(self):
        if self.sim_turu == 'gazebo':
            return self.moduller['gz_sim'].durum()[0] in ('calisiyor', 'disaridan', 'uyari')
        return self.moduller['kopru'].durum()[0] in ('calisiyor', 'disaridan', 'uyari') or self.veri.taze('kopru')

    def aktif_surus_modu(self):
        if not self.kopru_acik():
            return None
        kontrol_acik = self.moduller['kontrol'].durum()[0] in ('basliyor', 'calisiyor', 'uyari', 'disaridan')
        with self.veri.lock:
            kd = dict(self.veri.kontrol) if self.veri.taze('kontrol', sn=2.0) else {}
        kaynak = kd.get('surus_kaynagi') or self.secili_kaynak
        kaynak_to_mod = {'rota': 'waypoint', 'serit': 'serit', 'hibrit': 'hibrit'}
        if self.sim_turu == 'gazebo':
            if self.gz_mod in ('waypoint', 'serit', 'hibrit') or (kontrol_acik and self.gz_mod != 'harici'):
                return kaynak_to_mod.get(kaynak, 'waypoint')
            return self.gz_mod
        m = self.veri.mod
        if m == 'ortak':
            if kontrol_acik:
                return kaynak_to_mod.get(kaynak, 'waypoint')
            return 'harici'
        return m

    def ac(self, m):
        if m.durum()[0] in ('basliyor', 'calisiyor', 'uyari', 'disaridan'):
            return True
        if m.ad == 'davranis':
            ana_bag = 'gz_sim' if self.sim_turu == 'gazebo' else 'kopru'
            if self.moduller[ana_bag].durum()[0] not in ('calisiyor', 'disaridan', 'uyari'):
                m.rota_modu = False
                self.durum_mesaji('%s açılamadı: önce "%s" açılmalı' % (m.baslik, self.moduller[ana_bag].baslik))
                return False
            y = m.geojson_yolu()
            if not os.path.isfile(y):
                m.rota_modu = False
                self.durum_mesaji('%s açılamadı: GEOJSON rota dosyası bulunamadı: %s' % (m.baslik, y))
                return False
            lm = self.moduller['lokalizasyon']
            ld = lm.durum()[0]
            if ld in ('kapali', 'hata'):
                self.gunluk('"%s" için %s otomatik açılıyor.' % (m.baslik, lm.baslik))
                if not self.ac(lm):
                    m.rota_modu = False
                    return False
                ld = lm.durum()[0]
            if ld == 'basliyor' or m.durum()[0] == 'kapaniyor':
                self._bekleyen_davranis = {'rota_modu': getattr(m, 'rota_modu', False)}
                self.gunluk('%s bekliyor: %s hazır olunca otomatik açılacak.' % (m.baslik, lm.baslik))
                return True
        hazir, neden = m.hazir_mi()
        if not hazir:
            if m.ad == 'davranis':
                m.rota_modu = False
            self.durum_mesaji('%s açılamadı: %s' % (m.baslik, neden))
            return False
        if m.durum()[0] not in ('kapali', 'hata'):
            return True
        if m.ad == 'lokalizasyon':
            hiz = self.veri.gz_hiz if self.sim_turu == 'gazebo' else self.veri.hiz
            if hiz > 0.2:
                self.gunluk('UYARI: araç hareket ederken lokalizasyon açıldı. IMU sapması ve GPS kalibrasyonu araç '
                            'dururken ölçülür. Doğrusu: Dur → aç → ~12 s bekle → sür.')
            if self.sim_turu == 'gazebo':
                with self.veri.lock:
                    self.veri.gz_ekf_sifirla()
        if m.ad == 'kopru' and not self.c.bagli and self.moduller['sim'].durum()[0] == 'calisiyor':
            self.carla_baglan()          # kopruden ONCE baglan (sonra baglanilamaz)
        if m.ad == 'vslam' and self.sim_turu == 'gazebo' \
                and self._ayar.get('gz_dunya', 'senaryo2.world') == 'flat.world':
            self.gunluk('UYARI: flat.world dünyasında görsel doku yok; Gazebo VSLAM yalnız senaryo2.world\'de anlamlıdır.')
        if m.ad == 'gz_sim':
            self.gz_ekf_tf_aktif = bool(self._ayar.get('gz_ekf_tf', True))
            self.tuslar.clear()
            self.yon = 0.0
            self.geri_vites = False
            with self.veri.lock:
                self.veri.gz_gt.clear()
                self.veri.gz_hiz = 0.0
                self.veri.gz_ekf_sifirla()
                self.veri.vslam.sifirla()
                self.veri.odom_info = None
                self.veri.son_eslesme = None
                self.veri.eslesme_sayisi = 0
                self.veri.sol.clear()
        davranis_kontrol_acildi = False
        if m.ad == 'davranis':
            km = self.moduller['kontrol']
            if km.durum()[0] in ('kapali', 'hata'):
                if self.sim_turu == 'gazebo' or self.secili_kaynak not in ('rota', 'hibrit'):
                    self.secili_kaynak = 'rota'
                if self.sim_turu == 'gazebo':
                    if self.moduller['gz_test'].s.calisiyor():
                        self.kapat(self.moduller['gz_test'])
                else:
                    self.ros.dugum.mod_iste('ortak')
                if not self.ac(km):
                    m.rota_modu = False
                    return False
                davranis_kontrol_acildi = True
            self.ros.dugum.kaynak_iste(self.secili_kaynak)
            self.ros.dugum.kontrol_ayar_gonder(
                hedef_hiz=float(self.senaryo.get('hedef_hiz', 3.0)),
                serit_agirlik=float(self._ayar['serit_agirlik']),
            )
        if m.ad == 'gz_test':
            if self.moduller['kontrol'].s.calisiyor():
                self.kapat(self.moduller['kontrol'])
            self.tuslar.clear()
            self.yon = 0.0
            self.gunluk('Test sürüşü başlatılıyor: sürüş modu Harici (drive_pattern /cart\'a yayınlar).')
        try:
            komut = m.ac()
        except Exception as e:
            if m.ad == 'davranis':
                m.rota_modu = False
                if davranis_kontrol_acildi and self.moduller['kontrol'].s.calisiyor():
                    self.kapat(self.moduller['kontrol'])
            self.durum_mesaji('%s açılamadı: %s' % (m.baslik, e))
            return False
        if m.ad == 'gz_sim':
            self.gz_mod = 'dur'
        elif m.ad == 'davranis' and self.sim_turu == 'gazebo':
            self.gz_mod = 'waypoint'
        elif m.ad == 'gz_test':
            self.gz_mod = 'harici'
        self.gunluk('%s başlatılıyor:\n    $ %s' % (m.baslik, komut))
        if m.ad == 'rviz':
            self.sayfalar['sistem'].rviz_basladi()
        return True

    def _surus_dur_yap(self):
        km = self.moduller['kontrol']
        if km.s.calisiyor():
            self.kapat(km)
        self.tuslar.clear()
        self.yon = 0.0
        if self.sim_turu == 'gazebo':
            self.gz_mod = 'dur'
            self.ros.dugum.cart_gonder(0.0, 1.0, 0.0, False)
        else:
            self.ros.dugum.mod_iste('dur')

    def kapat(self, m):
        if m.ad in ('sim', 'gz_sim', 'kopru', 'lokalizasyon', 'kontrol', 'davranis'):
            self._bekleyen_davranis = None
        for b in self.moduller.values():            # once ona bagli olanlar
            if m.ad in b.bagimlilar() and b.s.calisiyor():
                self.kapat(b)
        kontrol_acik = (
            m.ad == 'davranis'
            and self.moduller['kontrol'].durum()[0] in ('basliyor', 'calisiyor', 'uyari', 'disaridan')
        )
        if m.ad == 'sim':
            self._oto = None
            if self.carla_kayit_yolu:
                self.carla_kayit()
            self._carla_birak()
        if m.ad == 'gz_sim':
            if self.gz_mod != 'harici':
                self.ros.dugum.cart_gonder(0.0, 1.0, 0.0, False)
            self.gz_mod = 'dur'
            self.gz_ekf_tf_aktif = None
            self.tuslar.clear()
            self.yon = 0.0
        m.kapat()
        self.gunluk('%s kapatılıyor.' % m.baslik)
        if kontrol_acik and self.kopru_acik():
            self._surus_dur_yap()
            self.gunluk('Davranış ağacı kapatıldığı için sürüş modu "Dur"a alındı.')
        if m.ad == 'vslam':
            QtCore.QTimer.singleShot(3000, self.sayfalar['konum'].haritalari_doldur)
        if m.ad == 'kayit' and getattr(m, 'klasor', None):
            self.gunluk('    kayıt: %s' % m.klasor)
            QtCore.QTimer.singleShot(2000, self.sayfalar['kayit'].listeleri_doldur)

    def hepsini_kapat(self, sim_de=False):
        self._oto = None
        self._bekleyen_davranis = None
        if self.carla_kayit_yolu:
            self.carla_kayit()
        for ad in reversed(list(self.moduller)):
            m = self.moduller[ad]
            if ad not in ('sim', 'gz_sim') and (m.s.calisiyor() or (hasattr(m, 'goals_s') and m.goals_s.calisiyor())):
                m.kapat()
        if sim_de and self.moduller['gz_sim'].s.calisiyor():
            self.kapat(self.moduller['gz_sim'])
        elif sim_de and M.port_acik(self._ayar['port']):
            self._carla_birak()
            QtCore.QTimer.singleShot(4000, self.moduller['sim'].kapat)
            self.gunluk('Her şey kapatılıyor (simülatör 4 s sonra: araç önce kendini silsin).')
        else:
            self.gunluk('Parçalar kapatılıyor.')

    # --- hepsini sirayla ac
    def hepsini_ac(self):
        self._oto = 'sim'
        self.gunluk('Hepsini sırayla aç: simülatör → senaryo → araç.')

    def otomatik_adim(self):
        return {'sim': 'Simülatör açılıyor…', 'uygula': 'Senaryo uygulanıyor…',
                'kopru': 'Araç yola konuyor…'}.get(self._oto)

    def _otomatik(self):
        if self._oto is None:
            return
        sim = self.moduller['sim'].durum()[0]
        if self._oto == 'sim':
            if sim == 'calisiyor':
                self._oto = 'uygula'
            elif sim == 'hata':
                self.gunluk('Hepsini aç durdu: simülatör açılamadı.')
                self._oto = None
            elif sim == 'kapali' and not self.moduller['sim'].s.calisiyor():
                self.ac(self.moduller['sim'])
        elif self._oto == 'uygula':
            if not self.kopru_acik():
                self.senaryo_sayfasi.uygula(sessiz=True)
            self._oto = 'kopru'
        elif self._oto == 'kopru':
            d = self.moduller['kopru'].durum()[0]
            if d in ('calisiyor', 'disaridan'):
                self.gunluk('Hazır. Sürüş sayfasından kimin süreceğini seç.')
                self._oto = None
            elif d == 'hata':
                self.gunluk('Hepsini aç durdu: araç açılamadı (Sistem → Günlük).')
                self._oto = None
            elif d == 'kapali' and not self.moduller['kopru'].s.calisiyor():
                self.ac(self.moduller['kopru'])

    # ================================================================== CARLA baglantisi
    def carla_baglan(self):
        if self.c.bagli:
            return True
        if self.kopru_acik():
            return False
        try:
            ad = self.c.baglan(self._ayar['host'], self._ayar['port'])
        except Exception as e:
            self._carla_birak()
            self.gunluk('Simülatöre bağlanılamadı: %s' % str(e).split(',')[0])
            return False
        self.gunluk('Kokpit simülatöre bağlandı (harita %s).' % ad.split('/')[-1])
        self.senaryo_sayfasi.blueprintleri_yukle()
        return True

    def _carla_birak(self):
        self.c.client = self.c.world = self.c.cmap = None

    def carla_hazir(self, soru=False):
        if self.c.bagli:
            return True
        if self.kopru_acik():
            if soru:
                QtWidgets.QMessageBox.information(
                    self, 'Simülatöre bağlanılamıyor',
                    'Araç açıkken simülatöre yeni bağlantı kurulamaz (senkron modda sunucuyu kilitler).\n\n'
                    'Önce "Araç"ı kapat, uygula, sonra aracı yeniden aç. "Hepsini sırayla aç" bunu doğru '
                    'sırayla yapar.')
            return False
        if self.moduller['sim'].durum()[0] != 'calisiyor':
            if soru:
                QtWidgets.QMessageBox.information(self, 'Simülatör kapalı', 'Önce simülatörü aç (Başlarken, adım 1).')
            return False
        return self.carla_baglan()

    def carla_kayit(self):
        if self.carla_kayit_yolu:
            try:
                self.c.client.stop_recorder()
            except Exception as e:
                self.gunluk('CARLA kaydı durdurulamadı: %s' % e)
            self.gunluk('CARLA kaydı durdu: %s' % self.carla_kayit_yolu)
            self.carla_kayit_yolu = None
            QtCore.QTimer.singleShot(500, self.sayfalar['kayit'].listeleri_doldur)
            return
        if not self.carla_hazir(soru=True):
            return
        os.makedirs(KAYITLAR, exist_ok=True)
        yol = os.path.join(KAYITLAR, '%s_%s.log' % ((self.senaryo.get('ad') or 'senaryo').replace(' ', '_'),
                                                    time.strftime('%Y%m%d_%H%M%S')))
        try:
            self.c.client.start_recorder(yol, True)
        except Exception as e:
            self.gunluk('CARLA kaydı başlamadı: %s' % e)
            return
        with open(yol[:-4] + '_senaryo.json', 'w', encoding='utf-8') as f:
            json.dump(self.senaryo, f, ensure_ascii=False, indent=2)
        self.carla_kayit_yolu = yol
        self.gunluk('CARLA kaydı başladı: %s' % yol)

    def carla_oynat(self, yol):
        if self.kopru_acik():
            self.durum_mesaji('Oynatmak için önce "Araç"ı kapat.')
            return
        if not self.carla_hazir(soru=True):
            return
        try:
            bilgi = self.c.client.replay_file(yol, 0.0, 0.0, 0)
            self.gunluk('CARLA kaydı oynatılıyor: %s\n    %s' % (os.path.basename(yol), (bilgi or '').split('\n')[0]))
        except Exception as e:
            self.gunluk('Oynatılamadı: %s' % e)

    # ================================================================== surus
    def arac_sec(self, a):
        if self.senaryo.get('arac') != a:
            self.senaryo['arac'] = a
            self.senaryo_sayfasi.kirli()
            self.gunluk('Araç: %s (%s)' % ARACLAR[a])

    def mod_sec(self, ad):
        if not self.kopru_acik():
            self.durum_mesaji('Önce Gazebo simülatörünü aç.' if self.sim_turu == 'gazebo' else 'Önce aracı aç.')
            return
        gz = self.sim_turu == 'gazebo'
        if gz and ad in ('serit', 'hibrit'):
            self.durum_mesaji("Şerit algısı yalnız CARLA'da: osm CARLA haritası, YOLO CARLA görüntüsüyle eğitildi.")
            return
        if gz and ad == 'kumanda':
            self.durum_mesaji('Oyun kumandası yalnız CARLA: kumanda köprüde.')
            return

        if ad in ('waypoint', 'serit', 'hibrit'):
            kaynak = {'waypoint': 'rota', 'serit': 'serit', 'hibrit': 'hibrit'}[ad]
            self.secili_kaynak = kaynak
            if not gz and ad in ('serit', 'hibrit'):
                sm = self.moduller['serit']
                if sm.durum()[0] in ('kapali', 'hata'):
                    self.gunluk('"%s" için %s otomatik açılıyor.' % (MOD_AD[ad], sm.baslik))
                    self.ac(sm)
            if gz:
                if self.moduller['gz_test'].s.calisiyor():
                    self.kapat(self.moduller['gz_test'])
                self.gz_mod = ad
            km = self.moduller['kontrol']
            if km.durum()[0] in ('kapali', 'hata'):
                self.gunluk('"%s" için %s otomatik açılıyor.' % (MOD_AD[ad], km.baslik))
                self.ac(km)
            self.ros.dugum.kaynak_iste(kaynak)
            self.ros.dugum.kontrol_ayar_gonder(
                hedef_hiz=float(self.senaryo.get('hedef_hiz', 3.0)),
                serit_agirlik=float(self._ayar['serit_agirlik']),
            )
            if not gz:
                self.ros.dugum.mod_iste('ortak')
            self.tuslar.clear()
            self.gunluk('Sürüş (%s): %s (kaynak=%s)' % (
                'Gazebo' if gz else 'CARLA', MOD_AD[ad], kaynak))
            dm = self.moduller['davranis']
            if not self.davranis_acik_mi() and self._bekleyen_davranis is None:
                dm.rota_modu = True
                if self.ac(dm):
                    self.gunluk('Rota modu: davranış ağacı başlangıcı yönetir (12 s bekleme, GPS yönü için düz sürüş), '
                                'görev noktalarında durmaz.')
                else:
                    dm.rota_modu = False
            elif self._bekleyen_davranis is not None:
                self._bekleyen_davranis['rota_modu'] = True
            return

        self._bekleyen_davranis = None

        if gz:
            if ad in ('dur', 'klavye') and self.moduller['gz_test'].s.calisiyor():
                self.kapat(self.moduller['gz_test'])
            if self.moduller['kontrol'].s.calisiyor():
                self.kapat(self.moduller['kontrol'])
            self.gz_mod = ad
            self.tuslar.clear()
            if ad == 'dur':
                self.yon = 0.0
                self.ros.dugum.cart_gonder(0.0, 1.0, 0.0, False)
            elif ad == 'harici':
                self.yon = 0.0
            self.gunluk('Sürüş (Gazebo): %s' % MOD_AD[ad])
            if self.davranis_acik_mi():
                self.sayfalar['surus'].elle_mod_uyarisi_goster(MOD_AD[ad])
            return

        if ad == 'harici':
            if self.moduller['kontrol'].s.calisiyor():
                self.kapat(self.moduller['kontrol'])
            self.ros.dugum.mod_iste('ortak')
        else:
            if self.moduller['kontrol'].s.calisiyor():
                self.kapat(self.moduller['kontrol'])
            self.ros.dugum.mod_iste(ad)
        self.tuslar.clear()
        self.gunluk('Sürüş (CARLA): %s' % MOD_AD[ad])
        if self.davranis_acik_mi():
            self.gunluk('UYARI: Davranış ağacı açıkken elle "%s" seçildi — elle sürmek için Davranış ağacını durdur.'
                        % MOD_AD[ad])
            self.sayfalar['surus'].elle_mod_uyarisi_goster(MOD_AD[ad])

    def rota_degisti(self, r):
        self.ayar_yaz('rota', r)
        if 'surus' in self.sayfalar:
            self.sayfalar['surus'].gorevler_yukle()
        if self.sim_turu == 'carla' and self.moduller['kontrol'].s.calisiyor():
            self.gunluk('Not: Rota "%s" seçildi — yeni rotayı yüklemek için "Planlama + kontrol"\'ü yeniden başlat.' % r)
        if self.davranis_acik_mi():
            self.agac_yeniden_baslat_gerekli = True
            self.gunluk('Not: Rota "%s" seçildi — Davranış ağacının yeni rotayı kullanması için ağacı kapatıp yeniden başlat.' % r)

    def gorev_turu_degisti(self, rota, ad, tur):
        gt = dict(self._ayar.get('gorev_turleri') or {})
        rota_map = dict(gt.get(rota) or {})
        rota_map[ad] = tur
        gt[rota] = rota_map
        self.ayar_yaz('gorev_turleri', gt)
        if self.davranis_acik_mi():
            self.agac_yeniden_baslat_gerekli = True
            self.gunluk('Not: Görev türü değişti (%s: %s=%s) — geçerli olması için Davranış ağacını kapatıp yeniden başlat.'
                        % (rota, ad, tur))

    def hiz_ayarla(self, ms):
        self.senaryo['hedef_hiz'] = round(ms, 2)
        if self.kopru_acik():
            self.ros.dugum.kontrol_ayar_gonder(hedef_hiz=ms)

    def pay_ayarla(self, w):
        self.ayar_yaz('serit_agirlik', w)
        if self.kopru_acik():
            self.ros.dugum.kontrol_ayar_gonder(serit_agirlik=w)

    def arac_sifirla(self):
        self.ros.dugum.sifirla()
        for s in ('surus', 'konum'):
            self.sayfalar[s].kus.sifirla()
        self.gunluk('Araç başlangıca alındı (sürüş: Dur).')

    def eventFilter(self, nesne, e):
        if e.type() in (QtCore.QEvent.KeyPress, QtCore.QEvent.KeyRelease) and self.aktif_surus_modu() == 'klavye' \
                and QtWidgets.QApplication.activeWindow() is not None \
                and not isinstance(QtWidgets.QApplication.focusWidget(),
                                   (QtWidgets.QLineEdit, QtWidgets.QAbstractSpinBox, QtWidgets.QPlainTextEdit)):
            k = e.key()
            if k in (Qt.Key_W, Qt.Key_A, Qt.Key_S, Qt.Key_D, Qt.Key_R, Qt.Key_Space, Qt.Key_Up, Qt.Key_Down,
                     Qt.Key_Left, Qt.Key_Right):
                if e.isAutoRepeat():
                    return True
                if e.type() == QtCore.QEvent.KeyPress:
                    if k == Qt.Key_R:
                        self.geri_vites = not self.geri_vites
                    else:
                        self.tuslar.add(k)
                else:
                    self.tuslar.discard(k)
                return True
        return super().eventFilter(nesne, e)

    def klavye_dongusu(self):
        if self.sim_turu == 'gazebo':
            if not self.kopru_acik() or self.gz_mod == 'harici':
                self.tuslar.clear()
                return
            if self.gz_mod == 'dur':
                self.ros.dugum.cart_gonder(0.0, 1.0, 0.0, False)
                return
            if self.gz_mod != 'klavye':
                self.tuslar.clear()
                return
            if QtWidgets.QApplication.activeWindow() is None:
                self.tuslar.clear()
                self.yon += max(-0.1, min(0.1, 0.0 - self.yon))
                self.ros.dugum.cart_gonder(0.0, 1.0, -self.yon, self.geri_vites)
                return
            ts, Q = self.tuslar, Qt
            fren_basili = (Q.Key_S in ts or Q.Key_Down in ts or Q.Key_Space in ts)
            gaz = 0.0 if fren_basili else (0.55 if (Q.Key_W in ts or Q.Key_Up in ts) else 0.0)
            fren = 1.0 if fren_basili else 0.0
            hedef = (-0.75 if (Q.Key_A in ts or Q.Key_Left in ts) else 0.0) + \
                    (0.75 if (Q.Key_D in ts or Q.Key_Right in ts) else 0.0)
            self.yon += max(-0.1, min(0.1, hedef - self.yon))
            # CartControl: +1 sol (A), -1 sag (D)
            self.ros.dugum.cart_gonder(gaz, fren, -self.yon, self.geri_vites)
            return
        if self.veri.mod != 'klavye':
            self.tuslar.clear()
            return
        if QtWidgets.QApplication.activeWindow() is None:
            self.tuslar.clear()
            self.yon += max(-0.1, min(0.1, 0.0 - self.yon))
            self.ros.dugum.klavye_gonder(0.0, 1.0, self.yon, 1.0 if self.geri_vites else 0.0, 0.0)
            return
        ts, Q = self.tuslar, Qt
        gaz = 0.55 if (Q.Key_W in ts or Q.Key_Up in ts) else 0.0
        fren = 1.0 if (Q.Key_S in ts or Q.Key_Down in ts) else 0.0
        hedef = (-0.75 if (Q.Key_A in ts or Q.Key_Left in ts) else 0.0) + \
                (0.75 if (Q.Key_D in ts or Q.Key_Right in ts) else 0.0)
        self.yon += max(-0.1, min(0.1, hedef - self.yon))
        el = 1.0 if Q.Key_Space in ts else 0.0
        self.ros.dugum.klavye_gonder(gaz, fren, self.yon, 1.0 if self.geri_vites else 0.0, el)

    # ================================================================== periyodik
    def tazele(self):
        for m in self.moduller.values():
            m.s.bekcilik()
            if hasattr(m, 'goals_s'):
                m.goals_s.bekcilik()
            if hasattr(m, 'durdurucu'):
                m.durdurucu.bekcilik()
            d = m.durum()[0]
            onceki = self._onceki_durum.get(m.ad)
            if d != onceki:
                self._onceki_durum[m.ad] = d
                if m.ad == 'gz_sim':
                    if d == 'disaridan' and onceki != 'disaridan':
                        self.gz_mod = 'harici'
                        self.tuslar.clear()
                        self.yon = 0.0
                        self.gz_ekf_tf_aktif = None
                        self.gunluk('Dışarıda açık Gazebo algılandı: sürüş modu Harici (kokpit /cart\'a yayınlamaz).')
                    elif d == 'kapali' and onceki not in (None, 'kapali'):
                        self.gz_ekf_tf_aktif = None
                if m.ad == 'gz_test' and onceki in ('basliyor', 'calisiyor', 'kapaniyor') and d in ('kapali', 'hata'):
                    if self.sim_turu == 'gazebo' and self.kopru_acik():
                        self.gz_mod = 'dur'
                        self.tuslar.clear()
                        self.yon = 0.0
                        self.ros.dugum.cart_gonder(0.0, 1.0, 0.0, False)
                        self.gunluk('Test sürüşü %s: sürüş modu Dur.' % ('bitti' if d == 'kapali' else 'durduruldu'))
                if m.ad == 'davranis' and d in ('kapali', 'hata') and onceki not in (None, 'kapali', 'hata'):
                    m.rota_modu = False
                    if d == 'hata':
                        kontrol_acik = self.moduller['kontrol'].durum()[0] in (
                            'basliyor', 'calisiyor', 'uyari', 'disaridan')
                        if kontrol_acik:
                            if self.kopru_acik():
                                self._surus_dur_yap()
                                self.gunluk('Davranış ağacı hata ile kapandığı için sürüş modu "Dur"a alındı.')
                            else:
                                self.kapat(self.moduller['kontrol'])
                if d == 'hata':
                    self.gunluk('HATA: %s durdu. Günlüğün sonu (%s):\n%s' % (m.baslik, m.s.log_yolu, m.s.log_sonu(8)))
                    self.statusBar().showMessage('HATA: %s durdu — Sistem sayfasında "Günlük"e bak.' % m.baslik, 15000)
                elif d == 'calisiyor' and onceki in ('basliyor', None, 'kapali'):
                    self.gunluk('%s hazır.' % m.baslik)
        if self._bekleyen_davranis is not None:
            lm_d = self.moduller['lokalizasyon'].durum()[0]
            dm = self.moduller['davranis']
            dm_d = dm.durum()[0]
            if not self.kopru_acik() or lm_d in ('kapali', 'hata'):
                self._bekleyen_davranis = None
            elif dm_d in ('basliyor', 'calisiyor', 'uyari', 'disaridan'):
                self._bekleyen_davranis = None
            elif lm_d in ('calisiyor', 'disaridan', 'uyari') and dm_d in ('kapali', 'hata'):
                bilgi = self._bekleyen_davranis
                self._bekleyen_davranis = None
                dm.rota_modu = bool(bilgi.get('rota_modu', False))
                if not self.ac(dm):
                    dm.rota_modu = False
        if self.sim_turu == 'carla':
            sim = self.moduller['sim'].durum()[0]
            if sim == 'kapali' and self.c.bagli:
                self._carla_birak()
                self.carla_kayit_yolu = None
            # simulator hazir olunca (kopruden once) baglan: senaryo, hava, kayit icin
            if sim == 'calisiyor' and not self.c.bagli and not self.kopru_acik() \
                    and not self.moduller['kopru'].s.calisiyor() and time.time() - self._son_baglanma > 10:
                self._son_baglanma = time.time()
                self.carla_baglan()
            kopru = self.kopru_acik()
            if kopru and not self._kopru_onceki and self.veri.taze('kopru'):
                self._kopru_onceki = True
                if self._ayar['rviz_otomatik'] and self.moduller['rviz'].durum()[0] == 'kapali':
                    self.ac(self.moduller['rviz'])
            elif not kopru:
                self._kopru_onceki = False
            self._otomatik()
        else:
            sim = self.moduller['gz_sim'].durum()[0]
            kopru = self.kopru_acik()
        kontrol_taze = self.veri.taze('kontrol')
        if kontrol_taze and not self._kontrol_onceki:
            self._kontrol_onceki = True
            self.ros.dugum.kaynak_iste(self.secili_kaynak if self.sim_turu == 'carla' else 'rota')
            self.ros.dugum.kontrol_ayar_gonder(
                hedef_hiz=float(self.senaryo.get('hedef_hiz', 3.0)),
                serit_agirlik=float(self._ayar['serit_agirlik']),
            )
        elif not kontrol_taze and not self.moduller['kontrol'].s.calisiyor():
            self._kontrol_onceki = False
        sayfa = self.aktif_sayfa()
        sayfa.tazele()
        for s in self.sayfalar.values():                 # ayri penceredeki ekranlar da aksin
            if s is sayfa:
                continue
            for e in ('serit_ekran', 'kus', 'vslam_ekran'):
                w = getattr(s, e, None)
                if w is not None and w.window() is not self:
                    w.guncelle()
        self._ust_tazele(sim, kopru)

    def _ust_tazele(self, sim, kopru):
        H = self.ust_hap
        H['sim'].ayarla(sim)
        if self.sim_turu == 'gazebo':
            H['kopru'].ayarla(sim, 'Gazebo' if sim in ('calisiyor', 'disaridan') else None)
            mod = self.aktif_surus_modu()
            H['mod'].ayarla('disaridan' if mod and mod != 'dur' else 'kapali', MOD_AD.get(mod, mod) if mod else '—')
            H['hiz'].ayarla('kapali', '%.1f km/sa' % (self.veri.gz_hiz * 3.6) if kopru else '—')
            k = self.moduller['kayit']
            if k.s.calisiyor() and k.klasor:
                if int(time.time() * 10) % 10 == 0:
                    self._kayit_yazi = 'rosbag %.0f MB' % (M.klasor_boyutu(k.klasor) / 1e6)
                H['kayit'].ayarla('hata', self._kayit_yazi)
            else:
                H['kayit'].ayarla('kapali', 'Yok')
            calisan = sum(1 for ad in ('gz_sim', 'gz_test', 'vslam', 'rtabmap_viz', 'lokalizasyon', 'kontrol',
                                       'davranis', 'kayit', 'rviz')
                          if self.moduller[ad].durum()[0] in ('calisiyor', 'uyari', 'basliyor'))
            self.gez_alt.setText('%d parça çalışıyor' % calisan if calisan else 'Hiçbir şey çalışmıyor')
            return
        kd = self.moduller['kopru'].durum()
        H['kopru'].ayarla(kd[0], 'Yolda' if kd[0] == 'calisiyor' else None)
        mod = self.aktif_surus_modu() if kopru else None
        H['mod'].ayarla('disaridan' if mod and mod != 'dur' else 'kapali', MOD_AD.get(mod, mod) if mod else '—')
        H['hiz'].ayarla('kapali', '%.1f km/sa' % (self.veri.hiz * 3.6) if kopru else '—')
        k = self.moduller['kayit']
        parca = []
        if k.s.calisiyor() and k.klasor:
            if int(time.time() * 10) % 10 == 0:
                self._kayit_yazi = 'rosbag %.0f MB' % (M.klasor_boyutu(k.klasor) / 1e6)
            parca.append(self._kayit_yazi)
        if self.carla_kayit_yolu:
            parca.append('CARLA')
        H['kayit'].ayarla('hata' if parca else 'kapali', ' + '.join(parca) if parca else 'Yok')
        calisan = sum(1 for m in self.moduller.values() if m.durum()[0] in ('calisiyor', 'uyari', 'basliyor'))
        self.gez_alt.setText('%d parça çalışıyor' % calisan if calisan else 'Hiçbir şey çalışmıyor')

    def closeEvent(self, e):
        if not self.senaryo_sayfasi.kaybetme_onayi():
            e.ignore()
            return
        calisan = [m for m in self.moduller.values()
                   if m.s.calisiyor() or (hasattr(m, 'goals_s') and m.goals_s.calisiyor())] or M.port_acik(self._ayar['port'])
        if calisan:
            c = QtWidgets.QMessageBox.question(
                self, 'Kokpiti kapat', 'Açık parçalar var. Hepsini (simülatör dahil) kapatayım mı?\n\n'
                'Evet: her şeyi kapat · Hayır: açık bırak, sadece kokpiti kapat',
                QtWidgets.QMessageBox.Yes | QtWidgets.QMessageBox.No | QtWidgets.QMessageBox.Cancel)
            if c == QtWidgets.QMessageBox.Cancel:
                e.ignore()
                return
            if c == QtWidgets.QMessageBox.Yes:
                if self.carla_kayit_yolu:
                    self.carla_kayit()
                if self.moduller['gz_sim'].s.calisiyor() and self.gz_mod != 'harici':
                    self.ros.dugum.cart_gonder(0.0, 1.0, 0.0, False)
                for m in self.moduller.values():
                    if m.ad != 'sim' and (m.s.calisiyor() or (hasattr(m, 'goals_s') and m.goals_s.calisiyor())):
                        m.kapat()
                bitis = time.time() + 14
                while any(m.s.calisiyor() or (hasattr(m, 'goals_s') and m.goals_s.calisiyor())
                          for m in self.moduller.values() if m.ad != 'sim') and time.time() < bitis:
                    for m in self.moduller.values():
                        m.s.bekcilik()
                        if hasattr(m, 'goals_s'):
                            m.goals_s.bekcilik()
                    QtWidgets.QApplication.processEvents()
                    time.sleep(0.1)
                if M.port_acik(self._ayar['port']):
                    self._carla_birak()
                    self.moduller['sim'].kapat()
        for s in self.sayfalar.values():
            for kutu in s.findChildren(QtWidgets.QFrame):
                if hasattr(kutu, 'geri_al'):
                    kutu.geri_al()
        self.ros.kapat()
        e.accept()


def main():
    signal.signal(signal.SIGINT, signal.SIG_DFL)
    QtWidgets.QApplication.setAttribute(Qt.AA_EnableHighDpiScaling, True)
    uyg = QtWidgets.QApplication(sys.argv)
    uyg.setApplicationName('Demetal-YZT Kokpit')
    uyg.setStyle('Fusion')
    pal = uyg.palette()
    for rol, renk in ((QtGui.QPalette.Window, T.R['zemin']), (QtGui.QPalette.Base, '#ffffff'),
                      (QtGui.QPalette.Text, T.R['yazi']), (QtGui.QPalette.WindowText, T.R['yazi']),
                      (QtGui.QPalette.Button, '#ffffff'), (QtGui.QPalette.ButtonText, T.R['yazi']),
                      (QtGui.QPalette.Highlight, T.R['mavi']), (QtGui.QPalette.ToolTipBase, '#ffffff'),
                      (QtGui.QPalette.ToolTipText, T.R['yazi'])):
        pal.setColor(rol, QtGui.QColor(renk))
    uyg.setPalette(pal)
    uyg.setStyleSheet(T.STIL)
    k = Kokpit()
    k.show()
    sys.exit(uyg.exec_())


if __name__ == '__main__':
    main()
