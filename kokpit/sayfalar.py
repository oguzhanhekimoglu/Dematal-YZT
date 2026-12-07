"""Kokpit sayfalari: Baslarken, Surus, Konum & VSLAM, Kayitlar, Sistem, Yardim (+ ortak bilesenler).

Her sayfa tazele() ile 10 Hz guncellenir (yalniz gorunen sayfa). Bir modul (ornegin Serit algilama)
birden fazla sayfada satir olarak gorunebilir; hepsi ayni modulu gosterir.
"""
import glob
import math
import os
import shutil
import subprocess
import time

from PyQt5 import QtCore, QtGui, QtWidgets
from PyQt5.QtCore import Qt

import moduller as M
import tema as T
from ekranlar import KusbakisiEkrani, SeritEkrani, VslamEkrani
from ortak import ARACLAR, AYARLAR, GORSELLER, KAYITLAR

HAVA_ADLARI = {
    'gebze_sabah': 'Sabah, açık (Gebze)', 'gebze_ogle_bulutlu': 'Öğle, bulutlu (Gebze)',
    'gebze_aksam': 'Akşam, alçak güneş (Gebze)', 'ClearNoon': 'Öğle, açık', 'CloudyNoon': 'Öğle, bulutlu',
    'WetNoon': 'Öğle, ıslak yol', 'HardRainNoon': 'Öğle, sağanak', 'ClearSunset': 'Gün batımı',
}
KALITE_ADLARI = {'Dusuk': 'Düşük (zayıf ekran kartı)', 'Orta': 'Orta', 'Yuksek': 'Yüksek (önerilen)',
                 'Epic': 'En yüksek (veri seti)'}

# (ad, baslik, kisa, uzun, gerekenler)
SURUS_MODLARI = [
    ('dur', 'Dur', 'Araç fren yapar, bekler.',
     'Araç durur ve el freni çekilir. Lokalizasyonu açarken araç dururken açılmalı.', ()),
    ('klavye', 'Klavye', 'Sen sürersin: W A S D.',
     'W gaz · S fren · A / D direksiyon · R ileri/geri vites · Boşluk el freni.\n'
     'Kokpit penceresi seçiliyken (odakta) çalışır; pencereden çıkınca araç fren yapar.', ()),
    ('kumanda', 'Oyun kumandası', 'Beemobs kumandasıyla sür.',
     'USB oyun kumandası takılı olmalı.\nSTART: kontak · X/1: ileri · A/2: geri · B/3: el freni indir · '
     'Y/4: el freni çek\nSol çubuk: direksiyon · Sağ çubuk: yukarı gaz, aşağı fren · SELECT: stop', ()),
    ('waypoint', 'Rota takibi', 'Haritadaki rotayı izler. Kamera kullanmaz.',
     'Araç seçili rotanın (GEOJSON görev noktaları) üzerinden gider: Pure Pursuit direksiyon + hız kontrolü.\n'
     'Her iki simülatörde de çalışır (mergen_planlama + mergen_kontrol); lokalizasyon (/odometry/global) gerektirir.', ()),
    ('serit', 'Şerit takibi', 'Kamera şeridi görür, görüntü işlemeyle sürer.',
     'Şerit algılama (/serit/durum) ön kamerada şeridi bulur, yol_takip üzerinden sürer.\n'
     'Rota bilmez: kavşakta hangi yöne döneceğini seçemez. "Şerit algılama" açılır (yalnız CARLA).',
     ('serit',)),
    ('hibrit', 'Rota + Şerit', 'Rota yön verir, şerit ince ayar yapar.',
     'İkisi birlikte: direksiyon = şerit payı × şerit önerisi + (1 − pay) × rota önerisi; hız rotadan.\n'
     'Şerit emin değilse (güven düşük), bayatsa (>0,5 s) ya da rotadan çok ayrışırsa yalnız rota sürer.\n'
     '"Şerit algılama" ve "Planlama + kontrol" açılır (yalnız CARLA).', ('serit',)),
    ('harici', 'Harici', 'Başka bir yazılım sürer.',
     'Kokpitin Planlama + kontrol düğümü durdurulur; aracı başka bir ROS düğümü '
     '(CARLA: /arac/komut; Gazebo: /cart veya drive_pattern.py) sürer.', ()),
]
MOD_AD = {m[0]: m[1] for m in SURUS_MODLARI}
MOD_AD['ortak'] = 'Ortak (/arac/komut)'
CARLA_MOD_IPUCU = {
    'kumanda': 'yalnız CARLA: Beemobs kumanda sürücüsü CARLA köprüsüne bağlıdır.',
    'serit': "şerit algısı yalnız CARLA'da: osm CARLA haritası, YOLO CARLA görüntüsüyle eğitildi",
    'hibrit': "şerit algısı yalnız CARLA'da: osm CARLA haritası, YOLO CARLA görüntüsüyle eğitildi",
}


# ====================================================================== ortak bilesenler
class ModulSatiri(QtWidgets.QFrame):
    """Bir modul: anahtar + baslik + durum hapi + (i) + kisa aciklama + not satiri."""

    def __init__(self, modul, kokpit, ek=None, kisa=True):
        super().__init__()
        self.m, self.k = modul, kokpit
        lay = QtWidgets.QGridLayout(self)
        lay.setContentsMargins(0, 4, 0, 4)
        lay.setHorizontalSpacing(10)
        lay.setVerticalSpacing(3)
        self.anahtar = T.Anahtar()
        self.anahtar.toggled.connect(self._degisti)
        lay.addWidget(self.anahtar, 0, 0, Qt.AlignTop)
        ust = QtWidgets.QHBoxLayout()
        ust.setSpacing(6)
        b = T.etiket(modul.baslik)
        b.setStyleSheet('font-weight: 600;')
        ust.addWidget(b)
        ust.addWidget(T.BilgiDugmesi(modul.baslik, modul.kisa + '\n\n' + modul.uzun))
        ust.addStretch(1)
        self.hap = T.Hap()
        ust.addWidget(self.hap)
        lay.addLayout(ust, 0, 1)
        if kisa:
            lay.addWidget(T.etiket(modul.kisa, 'aciklama', True), 1, 1)
        self.not_ = T.etiket('', 'aciklama', True)
        self.not_.hide()
        lay.addWidget(self.not_, 2, 1)
        if ek is not None:
            lay.addWidget(ek, 3, 1)
        lay.setColumnStretch(1, 1)
        self._onceki = None

    def _degisti(self, acik):
        if acik:
            if self.m.ad == 'davranis':
                self.m.rota_modu = False
            self.k.ac(self.m)
        else:
            self.k.kapat(self.m)
        self.tazele()

    def tazele(self):
        if not self.isEnabled():
            return
        d, aciklama = self.m.durum()
        hazir, neden = self.m.hazir_mi()
        acik = d in ('calisiyor', 'basliyor', 'uyari', 'disaridan', 'kapaniyor')
        self.anahtar.bekliyor = d in ('basliyor', 'kapaniyor')
        self.anahtar.sessiz_ayarla(acik and d != 'kapaniyor')
        self.anahtar.setEnabled(d not in ('kapaniyor', 'disaridan', 'yok') and (acik or hazir))
        self.anahtar.setToolTip('Kokpit dışında (terminalden) başlatılmış; oradan kapat.' if d == 'disaridan'
                                else ('' if acik or hazir else 'Açılamaz: ' + neden))
        self.hap.ayarla(d)
        metin = aciklama
        if not metin and d == 'kapali' and not hazir:
            metin = 'Açmak için ' + neden
        if metin != self._onceki:
            self._onceki = metin
            renk = {'hata': T.R['kirmizi'], 'uyari': T.R['turuncu'], 'basliyor': T.R['sari'],
                    'yok': T.R['soluk']}.get(d, T.R['ikincil'])
            self.not_.setStyleSheet('color: %s; font-size: 9pt;' % renk)
            self.not_.setText(metin)
            self.not_.setVisible(bool(metin))
        self.anahtar.update()


class AyriPencere(QtWidgets.QWidget):
    kapandi = QtCore.pyqtSignal()

    def closeEvent(self, e):
        self.kapandi.emit()
        e.accept()


class EkranKutusu(QtWidgets.QFrame):
    """Baslikli ekran karti; "Ayrı pencere" ile kendi penceresine tasinir, kapatinca geri gelir."""

    def __init__(self, baslik, ekran, bilgi=None):
        super().__init__()
        self.setObjectName('kart')
        T.golge(self)
        self.ekran, self.baslik = ekran, baslik
        d = QtWidgets.QVBoxLayout(self)
        d.setContentsMargins(12, 10, 12, 12)
        d.setSpacing(8)
        ust = QtWidgets.QHBoxLayout()
        b = T.etiket(baslik, 'kart_baslik')
        ust.addWidget(b)
        if bilgi:
            ust.addWidget(T.BilgiDugmesi(baslik, bilgi))
        ust.addStretch(1)
        self.sag = QtWidgets.QHBoxLayout()
        ust.addLayout(self.sag)
        self.ayir_dugme = T.dugme('⧉  Ayrı pencere', ipucu='Bu ekranı ayrı bir pencerede aç (ikinci monitör için).',
                                  tik=self.ayir)
        ust.addWidget(self.ayir_dugme)
        d.addLayout(ust)
        self.yigin = QtWidgets.QStackedWidget()
        self.yigin.addWidget(ekran)
        yer = T.BosDurum('Ayrı pencerede açık', 'Bu ekran şu an kendi penceresinde.', 'Buraya geri al', self.geri_al)
        self.yigin.addWidget(yer)
        d.addWidget(self.yigin, 1)
        self.pencere = None

    def ayir(self):
        if self.pencere is not None:
            self.pencere.raise_()
            self.pencere.activateWindow()
            return
        self.pencere = AyriPencere()
        self.pencere.setWindowTitle('Demetal-YZT · ' + self.baslik)
        l = QtWidgets.QVBoxLayout(self.pencere)
        l.setContentsMargins(0, 0, 0, 0)
        l.addWidget(self.ekran)
        self.pencere.kapandi.connect(self.geri_al)
        self.pencere.resize(max(640, self.ekran.width()), max(420, self.ekran.height()))
        self.yigin.setCurrentIndex(1)
        self.ayir_dugme.setEnabled(False)
        self.pencere.show()

    def geri_al(self):
        if self.pencere is None:
            return
        p, self.pencere = self.pencere, None
        self.yigin.insertWidget(0, self.ekran)
        self.yigin.setCurrentIndex(0)
        self.ayir_dugme.setEnabled(True)
        p.kapandi.disconnect()
        p.close()
        p.deleteLater()


def kaydirilir(w, genislik=None):
    """Kaydirilabilir sutun. Acilir listeler uzun yazilariyla sutunu genisletmesin (kart kenari kirpilir)."""
    for c in w.findChildren(QtWidgets.QComboBox):
        c.setSizeAdjustPolicy(QtWidgets.QComboBox.AdjustToMinimumContentsLengthWithIcon)
        c.setMinimumContentsLength(8)
    k = QtWidgets.QScrollArea()
    k.setWidget(w)
    k.setWidgetResizable(True)
    k.setFrameShape(QtWidgets.QFrame.NoFrame)
    k.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
    if genislik:
        k.setFixedWidth(genislik)
    return k


def sutun(bosluk=14):
    w = QtWidgets.QWidget()
    w.setObjectName('sayfa')
    l = QtWidgets.QVBoxLayout(w)
    l.setContentsMargins(0, 0, 8, 0)
    l.setSpacing(bosluk)
    return w, l


def form():
    f = QtWidgets.QFormLayout()
    f.setLabelAlignment(Qt.AlignLeft)
    f.setHorizontalSpacing(12)
    f.setVerticalSpacing(8)
    f.setFieldGrowthPolicy(QtWidgets.QFormLayout.AllNonFixedFieldsGrow)
    return f


class Sayfa(QtWidgets.QWidget):
    baslik = ''
    alt = ''

    def __init__(self, kokpit):
        super().__init__()
        self.k = kokpit
        self.satirlar = []
        d = QtWidgets.QVBoxLayout(self)
        d.setContentsMargins(24, 18, 24, 18)
        d.setSpacing(14)
        ust = QtWidgets.QHBoxLayout()
        bl = QtWidgets.QVBoxLayout()
        bl.setSpacing(2)
        b = T.etiket(self.baslik)
        b.setStyleSheet('font-size: 16pt; font-weight: 700;')
        bl.addWidget(b)
        bl.addWidget(T.etiket(self.alt, 'aciklama', True))
        ust.addLayout(bl, 1)
        self.ust_sag = QtWidgets.QHBoxLayout()
        ust.addLayout(self.ust_sag)
        d.addLayout(ust)
        self.govde = QtWidgets.QHBoxLayout()
        self.govde.setSpacing(16)
        d.addLayout(self.govde, 1)

    def satir(self, ad, ek=None, kisa=True):
        s = ModulSatiri(self.k.moduller[ad], self.k, ek, kisa)
        self.satirlar.append(s)
        return s

    def tazele(self):
        for s in self.satirlar:
            s.tazele()


# ====================================================================== 1. Baslarken
class BaslarkenSayfasi(Sayfa):
    baslik = 'Başlarken'
    alt = 'Üç adım: simülatörü aç → aracı yola koy → "Sürüş" sayfasında kimin süreceğini seç.'

    def __init__(self, k):
        super().__init__(k)
        self.hepsi = T.dugme('▶  Hepsini sırayla aç', 'birincil',
                             'Simülatör → senaryoyu uygula (engeller, hava) → araç. Açık olanları atlar.',
                             k.hepsini_ac)
        self.hepsi.setMinimumHeight(38)
        self.ust_sag.addWidget(self.hepsi)

        sol, sl = sutun()
        # ---- simulator secimi (CARLA / Gazebo)
        kart = T.Kart('Hangi simülatör?', aciklama='Kullanacağın simülatörü seç; seçim kokpit kapanınca hatırlanır.')
        self.sim_secim_karti = kart
        sec = QtWidgets.QHBoxLayout()
        sec.setSpacing(8)
        self.sim_secim_dugmeleri = {}
        sim_grup = QtWidgets.QButtonGroup(self)
        for tur, ad_yazi, acik_yazi in (
                ('carla', 'CARLA', 'Bilişim Vadisi (Gebze) · Unreal Engine'),
                ('gazebo', 'Gazebo', 'TALOS cart_sim (Gazebo 11) · hızlı test')):
            mk = ModKarti(ad_yazi, acik_yazi)
            mk.clicked.connect(lambda _c, t=tur: k.simulator_sec(t))
            sim_grup.addButton(mk)
            sec.addWidget(mk, 1)
            self.sim_secim_dugmeleri[tur] = mk
        kart.ekle(sec)
        self.sim_kilit_notu = T.etiket('', 'aciklama', True)
        kart.ekle(self.sim_kilit_notu)
        sl.addWidget(kart)

        # ---- 1 simulator (CARLA)
        kart = T.Kart('Simülatör (CARLA)', no=1, aciklama='3B dünya: yollar, fizik, araç ve sensör görüntüleri burada '
                      'üretilir. Ayrı bir pencerede açılır; açılması 10–20 s sürer.')
        self.k1 = kart
        ayar = QtWidgets.QWidget()
        f = form()
        ayar.setLayout(f)
        f.setContentsMargins(0, 4, 0, 0)
        self.hava = QtWidgets.QComboBox()
        for h in AYARLAR['hava_on_ayarlari']:
            self.hava.addItem(HAVA_ADLARI.get(h, h), h)
        self.hava.setToolTip('Gün saati ve hava. Simülatör açıkken değiştirirsen hemen uygulanır.\n'
                             'VSLAM ışık testi: haritayı sabah çıkar, öğle/akşam konum bul.')
        self.hava.currentIndexChanged.connect(self._hava)
        f.addRow('Hava', self.hava)
        self.kalite = QtWidgets.QComboBox()
        for q, v in AYARLAR['kalite_on_ayarlari'].items():
            self.kalite.addItem(KALITE_ADLARI.get(q, q), q)
            self.kalite.setItemData(self.kalite.count() - 1, v.get('aciklama', ''), Qt.ToolTipRole)
        self.kalite.currentIndexChanged.connect(lambda: k.ayar_yaz('kalite', self.kalite.currentData()))
        f.addRow('Grafik kalitesi', self.kalite)
        sat = QtWidgets.QHBoxLayout()
        self.ekransiz = T.Anahtar()
        self.ekransiz.toggled.connect(lambda v: k.ayar_yaz('ekransiz', v))
        sat.addWidget(self.ekransiz)
        sat.addWidget(T.etiket('Simülatör penceresini açma (daha hızlı)', 'aciklama'))
        sat.addStretch(1)
        f.addRow('Ekransız', sat)
        gel = T.Katlanir('Gelişmiş: sunucu adresi')
        self.host = QtWidgets.QLineEdit()
        self.host.editingFinished.connect(lambda: k.ayar_yaz('host', self.host.text().strip() or '127.0.0.1'))
        self.port = QtWidgets.QSpinBox()
        self.port.setRange(1, 65535)
        self.port.valueChanged.connect(lambda v: k.ayar_yaz('port', v))
        gel.form.addRow('Adres', self.host)
        gel.form.addRow('Port', self.port)
        gel.form.addRow(T.etiket('Kalite ve ekransız, simülatör bir sonraki açılışında geçerli olur.', 'aciklama', True))
        f.addRow(gel)
        kart.ekle(self.satir('sim', ayar, kisa=False))
        self.baglanti = T.etiket('', 'aciklama', True)
        kart.ekle(self.baglanti)
        sl.addWidget(kart)

        # ---- 1 simulator (Gazebo)
        kart = T.Kart('Simülatör ve araç (Gazebo)', no=1,
                      aciklama='cart_sim.launch.py ile Gazebo 11 dünyasını ve golf aracını birlikte başlatır.')
        self.gz_k1 = kart
        ayar = QtWidgets.QWidget()
        f = form()
        ayar.setLayout(f)
        f.setContentsMargins(0, 4, 0, 0)
        self.gz_dunya = QtWidgets.QComboBox()
        self.gz_dunya.addItem('senaryo2.world — parkur (varsayılan spawn)', 'senaryo2.world')
        self.gz_dunya.addItem('flat.world — düz zemin (x=0, y=0, z=0.3, yaw=0)', 'flat.world')
        self.gz_dunya.setToolTip('senaryo2: launch varsayılan spawn noktasını kullanır.\n'
                                 'flat: x=0, y=0, z=0.3, yaw=0 konumunda başlar.')
        self.gz_dunya.currentIndexChanged.connect(lambda: k.ayar_yaz('gz_dunya', self.gz_dunya.currentData()))
        f.addRow('Dünya', self.gz_dunya)
        self.gz_gui = QtWidgets.QCheckBox('Gazebo 3B penceresini aç (gui:=true)')
        self.gz_gui.toggled.connect(lambda v: k.ayar_yaz('gz_gui', v))
        f.addRow('Görüntü', self.gz_gui)
        self.gz_rviz = QtWidgets.QCheckBox('Açılışta RViz\'i de başlat (rviz:=true)')
        self.gz_rviz.toggled.connect(lambda v: k.ayar_yaz('gz_rviz', v))
        f.addRow('RViz', self.gz_rviz)
        self.gz_ekf_tf = QtWidgets.QCheckBox('TF\'i lokalizasyon yayınlasın (EKF kullanacağım)')
        self.gz_ekf_tf.setToolTip(
            'Açık: cart_sim publish_gt_tf:=false publish_map_tf:=false ile açılır; odom→base_link ve map→odom\n'
            'TF\'lerini Lokalizasyon (EKF) yayınlar. Seçenek açıkken EKF kapalıysa TF ağacında odom→base_link olmaz.')
        self.gz_ekf_tf.toggled.connect(lambda v: k.ayar_yaz('gz_ekf_tf', v))
        f.addRow('TF (EKF)', self.gz_ekf_tf)
        kart.ekle(self.satir('gz_sim', ayar, kisa=False))
        kart.ekle(T.etiket(
            'Not: "TF\'i lokalizasyon yayınlasın" açıkken EKF kapalıysa TF ağacında odom→base_link olmaz '
            '(RViz açılınca Fixed Frame uyarısı verebilir).', 'aciklama', True))
        self.gz_rviz_ac = T.dugme('RViz aç (cart.rviz)',
                                   ipucu='cart_sim/rviz/cart.rviz düzeniyle RViz2 açar.',
                                   tik=self._gz_rviz_tik)
        kart.ekle(self.gz_rviz_ac)
        sl.addWidget(kart)

        # ---- 2 arac
        kart = T.Kart('Araç', no=2, aciklama='Aracı senaryodaki başlangıç noktasına koyar; kamera, IMU ve GPS '
                      'verisini ROS\'a, sürüş komutlarını araca taşır (köprü). Araç "Dur" modunda başlar.')
        self.k2 = kart
        secim = QtWidgets.QHBoxLayout()
        self.arac_dugmeleri = {}
        grup = QtWidgets.QButtonGroup(self)
        for anahtar, (ad, bp) in ARACLAR.items():
            b = QtWidgets.QToolButton()
            b.setObjectName('arac')
            b.setText(ad)
            b.setToolTip(bp)
            b.setCheckable(True)
            b.setToolButtonStyle(Qt.ToolButtonTextUnderIcon)
            b.setSizePolicy(QtWidgets.QSizePolicy.Expanding, QtWidgets.QSizePolicy.Preferred)
            g = os.path.join(GORSELLER, anahtar + '.png')
            if os.path.exists(g):
                b.setIcon(QtGui.QIcon(g))
                b.setIconSize(QtCore.QSize(150, 84))
            b.clicked.connect(lambda _c, a=anahtar: k.arac_sec(a))
            grup.addButton(b)
            secim.addWidget(b)
            self.arac_dugmeleri[anahtar] = b
        kart.ekle(secim)
        self.arac_not = T.etiket('', 'aciklama', True)
        kart.ekle(self.arac_not)
        ayar = QtWidgets.QWidget()
        f = form()
        ayar.setLayout(f)
        f.setContentsMargins(0, 4, 0, 0)
        bas = QtWidgets.QHBoxLayout()
        self.bas_etiket = T.etiket('', 'aciklama', True)
        bas.addWidget(self.bas_etiket, 1)
        bas.addWidget(T.dugme('Senaryoyu düzenle →', 'baglanti', tik=lambda: k.sayfa_ac('senaryo')))
        f.addRow('Başlangıç', bas)
        gel = T.Katlanir('Gelişmiş: sensörler, RViz')
        self.sensor = QtWidgets.QComboBox()
        self.sensor.addItem('Bee1 takımı: ZED2 stereo + IMU + GPS (önerilen)', 'bee1')
        self.sensor.addItem('Aracın kendi profili', 'auto')
        self.sensor.setToolTip('VSLAM ve lokalizasyon Bee1 takımını (ZED2 stereo, Xsens IMU + GNSS) kullanır.\n'
                               '"Aracın kendi profili": Demetal aracında yalnız ön kamera vardır.')
        self.sensor.currentIndexChanged.connect(lambda: k.ayar_yaz('sensorler', self.sensor.currentData()))
        gel.form.addRow('Sensörler', self.sensor)
        self.rviz_oto = QtWidgets.QCheckBox('Araç açılınca RViz\'i de aç')
        self.rviz_oto.toggled.connect(lambda v: k.ayar_yaz('rviz_otomatik', v))
        gel.form.addRow(self.rviz_oto)
        f.addRow(gel)
        kart.ekle(self.satir('kopru', ayar, kisa=False))
        self.sifirla = T.dugme('⟲  Aracı başlangıca al', ipucu='Aracı başlangıç noktasına ışınlar, sürüşü "Dur" yapar.',
                               tik=k.arac_sifirla)
        kart.ekle(self.sifirla)
        sl.addWidget(kart)

        # ---- 3 sur
        kart = T.Kart('Sür', no=3, aciklama='Araç hazır olunca "Sürüş" sayfasından kimin süreceğini seç: klavye, '
                      'rota takibi, şerit takibi ya da ikisi birlikte. İstediğin an değiştirebilirsin.')
        self.k3 = kart
        kart.ekle(T.dugme('Sürüş sayfasına git →', 'birincil', tik=lambda: k.sayfa_ac('surus')))
        sl.addWidget(kart)
        sl.addStretch(1)
        self.govde.addWidget(kaydirilir(sol), 3)

        # ---- sag: ne calisiyor
        sag, sr = sutun()
        kart = T.Kart('Ne çalışıyor?', aciklama='Kokpitin açıp kapattığı her parça. Yeşil: çalışıyor ve veri geliyor. '
                      'Sarı: açılıyor ya da veri bekliyor. Kırmızı: hata (Sistem sayfasında günlüğü var).')
        self.ozet = {}
        self.ozet_satirlar = {}
        g = QtWidgets.QGridLayout()
        g.setVerticalSpacing(8)
        for i, m in enumerate(k.moduller.values()):
            if isinstance(m, M.Bee1Ek):
                continue
            l = T.etiket(m.baslik)
            g.addWidget(l, i, 0)
            h = T.Hap()
            g.addWidget(h, i, 1, Qt.AlignRight)
            self.ozet[m.ad] = h
            self.ozet_satirlar[m.ad] = (l, h)
        kart.ekle(g)
        kart.ekle(T.dugme('Hepsini Sistem sayfasında yönet →', 'baglanti', tik=lambda: k.sayfa_ac('sistem')))
        sr.addWidget(kart)
        kart = T.Kart('İlk kez mi kullanıyorsun?')
        self.ilk_kez_yazi = T.etiket('', 'aciklama', True)
        kart.ekle(self.ilk_kez_yazi)
        sr.addWidget(kart)
        sr.addStretch(1)
        self.govde.addWidget(kaydirilir(sag), 2)

    def _gz_rviz_tik(self):
        rv = self.k.moduller['rviz']
        if rv.s.calisiyor():
            self.k.kapat(rv)
        else:
            self.k.ac(rv)

    def _hava(self):
        h = self.hava.currentData()
        if self.k.senaryo.get('hava') != h:
            self.k.senaryo['hava'] = h
            self.k.sayfalar['senaryo'].kirli()
            if self.k.c.bagli:
                try:
                    self.k.c.hava_uygula(h)
                    self.k.gunluk('Hava uygulandı: %s' % HAVA_ADLARI.get(h, h))
                except Exception as e:
                    self.k.gunluk('Hava uygulanamadı: %s' % e)

    def ayarlari_yukle(self):
        a, s = self.k._ayar, self.k.senaryo
        for kutu, deger in ((self.hava, s.get('hava')), (self.kalite, a['kalite']), (self.sensor, a['sensorler']),
                            (self.gz_dunya, a.get('gz_dunya', 'senaryo2.world'))):
            kutu.blockSignals(True)
            kutu.setCurrentIndex(max(0, kutu.findData(deger)))
            kutu.blockSignals(False)
        self.ekransiz.sessiz_ayarla(a['ekransiz'])
        self.host.setText(a['host'])
        self.port.blockSignals(True)
        self.port.setValue(a['port'])
        self.port.blockSignals(False)
        self.rviz_oto.setChecked(a['rviz_otomatik'])
        self.gz_gui.blockSignals(True)
        self.gz_gui.setChecked(a.get('gz_gui', True))
        self.gz_gui.blockSignals(False)
        self.gz_rviz.blockSignals(True)
        self.gz_rviz.setChecked(a.get('gz_rviz', False))
        self.gz_rviz.blockSignals(False)
        self.gz_ekf_tf.blockSignals(True)
        self.gz_ekf_tf.setChecked(a.get('gz_ekf_tf', True))
        self.gz_ekf_tf.blockSignals(False)

    def sim_modu_uygula(self, gz):
        self.hepsi.setVisible(not gz)
        self.k1.setVisible(not gz)
        self.k2.setVisible(not gz)
        self.gz_k1.setVisible(gz)
        if self.k3.no is not None:
            adim_no = '2' if gz else '3'
            self.k3.no.setProperty('n', adim_no)
            if not self.k3.no.property('bitti'):
                self.k3.no.setText(adim_no)
        carla_ozel = {
            'serit': "şerit algısı yalnız CARLA'da: osm CARLA haritası, YOLO CARLA görüntüsüyle eğitildi",
        }
        for ad, (l, h) in self.ozet_satirlar.items():
            if ad in ('gz_sim', 'gz_test'):
                l.setVisible(gz)
                h.setVisible(gz)
            elif ad in ('sim', 'kopru'):
                l.setVisible(not gz)
                h.setVisible(not gz)
            elif ad in carla_ozel:
                l.setEnabled(not gz)
                h.setEnabled(not gz)
                ip = carla_ozel[ad] if gz else ''
                l.setToolTip(ip)
                h.setToolTip(ip)
        if gz:
            self.ilk_kez_yazi.setText(
                '1) Dünya ve TF seçeneğini ayarlayıp <b>Gazebo simülatörü</b> anahtarını aç.<br>'
                '2) <b>Konum ve VSLAM</b> sayfasında <b>Lokalizasyon (EKF)</b>\'i araç <b>Dur</b> modundayken aç '
                've ~12 s bekle; <b>senaryo2.world</b>\'de <b>Visual SLAM (RTAB-Map)</b>\'i de açabilirsin.<br>'
                '3) <b>Sürüş</b> sayfasında <b>Rota takibi</b>, <b>Davranış ağacı</b>, <b>Klavye</b> veya '
                '<b>Test sürüşü</b> ile sür; <b>Kayıtlar</b>\'da rosbag al.<br><br>'
                'Kumanda, şerit algılama, senaryo ve CARLA kaydı yalnız CARLA içindir.')
        else:
            self.ilk_kez_yazi.setText(
                '1) "Hepsini sırayla aç"a bas ve sarı ışıkların yeşile dönmesini bekle.<br>'
                '2) "Sürüş" sayfasında <b>Rota + Şerit</b>\'i seç: araç parkuru kendi gider.<br>'
                '3) "Konum & VSLAM" sayfasında Visual SLAM\'i aç: kameranın gördüğü noktaları ve '
                'tahmin ettiği yolu izle.<br><br>Her şeyin yanında <b>i</b> düğmesi var: üstüne gel, '
                'ne olduğunu anlatır. Ayrıntılı anlatım: <b>Yardım</b> sayfası.')

    def tazele(self):
        super().tazele()
        k = self.k
        kilitli = k.sim_aktif_mi()
        for tur, mk in self.sim_secim_dugmeleri.items():
            mk.setEnabled(not kilitli)
            mk.blockSignals(True)
            mk.setChecked(tur == k.sim_turu)
            mk.blockSignals(False)
            mk._stil(tur == k.sim_turu)
            mk.setToolTip('Önce çalışan simülatörü durdur.' if kilitli else '')
        self.sim_kilit_notu.setText(
            '⚠ Çalışan simülatör veya parça varken değiştirilemez — önce durdur.' if kilitli
            else 'Seçim kokpit kapanınca hatırlanır.')
        for ad, h in self.ozet.items():
            h.ayarla(k.moduller[ad].durum()[0])
        if k.sim_turu == 'gazebo':
            gz_d = k.moduller['gz_sim'].durum()[0]
            gz_acik = gz_d != 'kapali'
            self.gz_dunya.setEnabled(not gz_acik)
            self.gz_gui.setEnabled(not gz_acik)
            self.gz_rviz.setEnabled(not gz_acik)
            self.gz_ekf_tf.setEnabled(not gz_acik)
            rviz_calisiyor = k.moduller['rviz'].s.calisiyor()
            self.gz_rviz_ac.setEnabled(k.kopru_acik())
            self.gz_rviz_ac.setText('■  RViz\'i kapat' if rviz_calisiyor else 'RViz aç (cart.rviz)')
            self.gz_k1.bitti(gz_d == 'calisiyor')
            mod = k.aktif_surus_modu()
            self.k3.bitti(bool(mod and mod != 'dur' and k.kopru_acik()))
            return
        sim = k.moduller['sim'].durum()[0]
        kopru = k.kopru_acik()
        self.k1.bitti(sim == 'calisiyor')
        self.k2.bitti(kopru)
        self.k3.bitti(bool(k.veri.mod and k.veri.mod != 'dur' and kopru))
        if k.c.bagli:
            self.baglanti.setText('✓ Kokpit simülatöre bağlı (senaryo, hava ve CARLA kaydı için).')
        elif sim == 'calisiyor' and kopru:
            self.baglanti.setText('Kokpit simülatöre bağlı değil (araç açıkken bağlanmaz). Senaryo uygulamak ve '
                                  'CARLA kaydı için aracı kapatıp yeniden aç.')
        else:
            self.baglanti.setText('')
        self.baglanti.setVisible(bool(self.baglanti.text()))
        arac = k.senaryo.get('arac', 'demetal')
        for a, b in self.arac_dugmeleri.items():
            b.setChecked(a == arac)
            b.setEnabled(not kopru)
        self.arac_not.setText('Araç açıkken değiştirilemez; önce kapat.' if kopru else
                              'Seçtiğin araç, "Araç" açılınca yola konur.')
        self.sensor.setEnabled(not kopru)
        x, y, yaw = k.senaryo['baslangic']
        self.bas_etiket.setText('x %.1f, y %.1f, yön %.0f° · %d engel · senaryo "%s"' % (
            x, y, yaw, len(k.senaryo.get('engeller', [])), k.senaryo.get('ad', '')))
        self.sifirla.setEnabled(kopru)
        i = self.hava.findData(k.senaryo.get('hava'))
        if i >= 0 and i != self.hava.currentIndex():
            self.hava.blockSignals(True)
            self.hava.setCurrentIndex(i)
            self.hava.blockSignals(False)
        adim = k.otomatik_adim()
        self.hepsi.setEnabled(adim is None)
        self.hepsi.setText('▶  Hepsini sırayla aç' if adim is None else '…  %s' % adim)


# ====================================================================== 2. Surus
class ModKarti(QtWidgets.QPushButton):
    def __init__(self, baslik, kisa):
        super().__init__()
        self.setCheckable(True)
        self.setCursor(Qt.PointingHandCursor)
        self.setMinimumHeight(64)
        l = QtWidgets.QVBoxLayout(self)
        l.setContentsMargins(12, 8, 12, 8)
        l.setSpacing(2)
        self.b = T.etiket(baslik)
        self.a = T.etiket(kisa, sar=True)
        for w in (self.b, self.a):
            w.setAttribute(Qt.WA_TransparentForMouseEvents)
            w.setSizePolicy(QtWidgets.QSizePolicy.Ignored, QtWidgets.QSizePolicy.Preferred)
            l.addWidget(w)
        self.toggled.connect(self._stil)
        self._stil(False)

    def _stil(self, secili):
        if not self.isEnabled():
            self.setStyleSheet('QPushButton { background: #f6f8fa; border: 1px solid %s; border-radius: 10px; }'
                               % T.R['cizgi'])
            self.b.setStyleSheet('font-weight: 600; color: %s;' % T.R['soluk'])
            self.a.setStyleSheet('color: %s; font-size: 8.5pt;' % T.R['soluk'])
            return
        if secili:
            self.setStyleSheet('QPushButton { background: %s; border: 2px solid %s; border-radius: 10px; }'
                               % (T.R['mavi_acik'], T.R['mavi']))
            self.b.setStyleSheet('font-weight: 700; color: %s;' % T.R['mavi_koyu'])
        else:
            self.setStyleSheet('QPushButton { background: #ffffff; border: 1px solid %s; border-radius: 10px; }'
                               'QPushButton:hover { border-color: #afb8c1; background: #fafbfc; }'
                               'QPushButton:disabled { background: #f6f8fa; }' % T.R['cizgi2'])
            self.b.setStyleSheet('font-weight: 600;')
        self.a.setStyleSheet('color: %s; font-size: 8.5pt;' % T.R['ikincil'])


class Tus(QtWidgets.QLabel):
    def __init__(self, metin, gen=34):
        super().__init__(metin)
        self.setAlignment(Qt.AlignCenter)
        self.setFixedSize(gen, 30)
        self.bas(False)

    def bas(self, b):
        self.setStyleSheet('QLabel { border: 1px solid %s; border-bottom-width: 3px; border-radius: 6px; '
                           'font-weight: 700; background: %s; color: %s; }' % (
                               T.R['mavi'] if b else T.R['cizgi2'], T.R['mavi'] if b else '#ffffff',
                               'white' if b else T.R['yazi']))


class SurusSayfasi(Sayfa):
    baslik = 'Sürüş'
    alt = 'Aracı kimin süreceğini seç. Araç giderken de değiştirebilirsin.'

    def __init__(self, k):
        super().__init__(k)
        self.sifirla = T.dugme('⟲  Aracı başlangıca al', tik=k.arac_sifirla)
        self.ust_sag.addWidget(self.sifirla)
        sol, sl = sutun()

        # ---- mod secimi
        kart = T.Kart('Kim sürüyor?')
        self.kim = kart
        g = QtWidgets.QGridLayout()
        g.setSpacing(8)
        self.mod_kartlari = {}
        grup = QtWidgets.QButtonGroup(self)
        for i, (ad, baslik, kisa, uzun, _g) in enumerate(SURUS_MODLARI):
            mk = ModKarti(baslik, kisa)
            mk._orijinal_ipucu = '<b>%s</b><br>%s' % (baslik, uzun.replace('\n', '<br>'))
            mk.setToolTip(mk._orijinal_ipucu)
            mk.clicked.connect(lambda _c, a=ad: k.mod_sec(a))
            grup.addButton(mk)
            g.addWidget(mk, i // 2, i % 2)
            self.mod_kartlari[ad] = mk
        kart.ekle(g)
        self.mod_uzun = T.etiket('', 'aciklama', True)
        kart.ekle(self.mod_uzun)
        self.mod_uyari = T.etiket('', sar=True)
        self.mod_uyari.setStyleSheet('color: %s; background: %s; border-radius: 6px; padding: 6px 8px;'
                                     % (T.R['kirmizi'], T.R['kirmizi_acik']))
        self.mod_uyari.hide()
        kart.ekle(self.mod_uyari)
        self.lok_uyari_kutu = QtWidgets.QFrame()
        self.lok_uyari_kutu.setStyleSheet('QFrame { background: %s; border-radius: 6px; }' % T.R['sari_acik'])
        luk = QtWidgets.QHBoxLayout(self.lok_uyari_kutu)
        luk.setContentsMargins(8, 6, 8, 6)
        luk.setSpacing(8)
        self.lok_uyari_yazi = T.etiket(
            '⚠ Rota için lokalizasyon (/odometry/global) gerekli — Pure Pursuit gerçek araçtaki gibi EKF konumunu kullanır.',
            sar=True)
        self.lok_uyari_yazi.setStyleSheet('color: #6b4a00; font-size: 9pt;')
        luk.addWidget(self.lok_uyari_yazi, 1)
        self.lok_ac_dugme = T.dugme('Lokalizasyonu aç', 'birincil',
                                    ipucu='Lokalizasyon (EKF) modülünü başlatır (araç dururken ~12 s bekleyin).',
                                    tik=lambda: self.k.ac(self.k.moduller['lokalizasyon']))
        luk.addWidget(self.lok_ac_dugme)
        self.lok_uyari_kutu.hide()
        kart.ekle(self.lok_uyari_kutu)
        self.agac_surus_bilgi = T.etiket('', sar=True)
        self.agac_surus_bilgi.setStyleSheet('color: %s; background: %s; border-radius: 6px; padding: 6px 8px; '
                                            'font-size: 9pt; font-weight: 600;' % (T.R['mavi_koyu'], T.R['mavi_acik']))
        self.agac_surus_bilgi.hide()
        kart.ekle(self.agac_surus_bilgi)
        self.agac_elle_kutu = QtWidgets.QFrame()
        self.agac_elle_kutu.setStyleSheet('QFrame { background: %s; border-radius: 6px; }' % T.R['turuncu_acik'])
        ael = QtWidgets.QHBoxLayout(self.agac_elle_kutu)
        ael.setContentsMargins(8, 6, 8, 6)
        ael.setSpacing(8)
        self.agac_elle_yazi = T.etiket('', sar=True)
        self.agac_elle_yazi.setStyleSheet('color: %s; font-size: 9pt;' % T.R['turuncu'])
        ael.addWidget(self.agac_elle_yazi, 1)
        ael.addWidget(T.dugme('Ağacı durdur', 'tehlike',
                              ipucu='Davranış ağacını kapatır; böylece seçtiğin sürüş modu kalıcı olur.',
                              tik=lambda: self.k.kapat(self.k.moduller['davranis'])))
        self.agac_elle_kutu.hide()
        kart.ekle(self.agac_elle_kutu)
        sl.addWidget(kart)
        self._takili_t = None
        self._elle_uyari_mod = None

        # ---- klavye / kumanda yardim
        kart = T.Kart('Klavye')
        self.klavye_karti = kart
        tus = QtWidgets.QGridLayout()
        tus.setSpacing(4)
        self.tuslar = {}
        for ad, (r, c) in (('W', (0, 1)), ('A', (1, 0)), ('S', (1, 1)), ('D', (1, 2))):
            t = Tus(ad)
            self.tuslar[ad] = t
            tus.addWidget(t, r, c)
        self.tuslar['R'] = Tus('R')
        tus.addWidget(self.tuslar['R'], 0, 4)
        self.tuslar['␣'] = Tus('Boşluk', 104)
        tus.addWidget(self.tuslar['␣'], 1, 4, 1, 3)
        tus.setColumnMinimumWidth(3, 18)
        tl = QtWidgets.QHBoxLayout()
        tl.addLayout(tus)
        tl.addSpacing(10)
        acik = T.etiket('W gaz · S fren<br>A / D direksiyon<br>R vites (ileri/geri)<br>Boşluk el freni', 'aciklama')
        tl.addWidget(acik)
        tl.addStretch(1)
        kart.ekle(tl)
        self.vites = T.etiket('', 'deger')
        kart.ekle(self.vites)
        kart.ekle(T.etiket('Kokpit penceresi seçili olmalı. Pencereden çıkınca araç fren yapar.', 'aciklama', True))
        sl.addWidget(kart)
        kart = T.Kart('Oyun kumandası')
        self.kumanda_karti = kart
        kart.ekle(T.etiket(SURUS_MODLARI[2][3].replace('\n', '<br>'), 'aciklama', True))
        self.kumanda_durum = T.etiket('', 'deger')
        self.kumanda_durum.setWordWrap(True)
        kart.ekle(self.kumanda_durum)
        sl.addWidget(kart)

        # ---- Gazebo test surusu (drive_pattern)
        kart = T.Kart('Test sürüşü (Gazebo)',
                      aciklama='Tekrarlanabilir rota: düz → sol → düz → sağ → düz → fren (~54 s).')
        self.gz_test_karti = kart
        ust_t = QtWidgets.QHBoxLayout()
        self.gz_test_dugme = T.dugme('▶  Test sürüşü (drive_pattern)', 'birincil',
                                     ipucu='drive_pattern.py ile tekrarlanabilir test sürüşü başlatır. '
                                           'Başlayınca mod otomatik Harici, bitince/durdurulunca Dur olur.',
                                     tik=self._gz_test_tik)
        ust_t.addWidget(self.gz_test_dugme, 1)
        self.gz_test_hap = T.Hap()
        ust_t.addWidget(self.gz_test_hap)
        kart.ekle(ust_t)
        kart.ekle(T.etiket('Başlayınca mod otomatik <b>Harici</b> olur; bitince veya durdurulunca <b>Dur</b>\'a döner.',
                           'aciklama', True))
        sl.addWidget(kart)

        # ---- Karar (Davranis agaci) + Groot2 + Sahte algi
        kart = T.Kart('Karar (Davranış ağacı)')
        self.karar_karti = kart
        kart.ekle(self.satir('davranis', kisa=True))
        self.karar_gz_notu = T.etiket('', sar=True)
        self.karar_gz_notu.hide()
        kart.ekle(self.karar_gz_notu)

        self.karar_kutu = QtWidgets.QFrame()
        kl = QtWidgets.QVBoxLayout(self.karar_kutu)
        kl.setContentsMargins(10, 8, 10, 8)
        kl.setSpacing(6)
        kust = QtWidgets.QHBoxLayout()
        kust.setSpacing(6)
        self.karar_oncelik_rozet = T.etiket('Veri yok')
        self.karar_oncelik_rozet.setStyleSheet('padding: 2px 8px; border-radius: 8px; font-weight: 700; '
                                                'font-size: 9pt;')
        kust.addWidget(self.karar_oncelik_rozet)
        self.karar_agac_durum = T.etiket('—', 'aciklama')
        kust.addWidget(self.karar_agac_durum)
        kust.addStretch(1)
        self.karar_kaynak_etiket = T.etiket('konum: —', 'aciklama')
        kust.addWidget(self.karar_kaynak_etiket)
        kl.addLayout(kust)

        self.karar_yol = T.etiket('—', sar=True)
        self.karar_yol.setStyleSheet('font-family: "Ubuntu Mono", "DejaVu Sans Mono", monospace; font-size: 9pt; '
                                     'font-weight: 600;')
        kl.addWidget(self.karar_yol)

        kf = QtWidgets.QGridLayout()
        kf.setContentsMargins(0, 2, 0, 0)
        kf.setHorizontalSpacing(10)
        kf.setVerticalSpacing(4)
        self.karar_alan = {}
        for satir_i, (anahtar, baslik) in enumerate((
                ('lok_asama', 'Lokalizasyon'),
                ('komut', 'Son komut'),
                ('gorev', 'Görev'),
                ('mesafe', 'Sıradaki hedef'),
                ('son_gorev', 'Son duruş'),
                ('park', 'Park durumu'),
                ('algi', 'Algı özeti'))):
            bl = T.etiket(baslik, 'aciklama')
            dl = T.etiket('—', 'deger', sar=True)
            kf.addWidget(bl, satir_i, 0, Qt.AlignTop)
            kf.addWidget(dl, satir_i, 1)
            self.karar_alan[anahtar] = dl
        kf.setColumnStretch(1, 1)
        kl.addLayout(kf)
        kart.ekle(self.karar_kutu)

        # ---- Groot2
        kart.ekle(T.ayrac())
        gr_ust = QtWidgets.QHBoxLayout()
        gr_ust.setSpacing(6)
        gr_ust.addWidget(T.etiket('Groot2 ile izle: <b>port 1667</b>', 'aciklama'))
        gr_ust.addStretch(1)
        self.groot2_ac = T.dugme('Groot2\'yi aç', ipucu='Groot2 AppImage dosyasını başlatır (Monitor -> localhost:1667).',
                                 tik=self._groot2_baslat)
        gr_ust.addWidget(self.groot2_ac)
        kart.ekle(gr_ust)
        gr_yol = QtWidgets.QHBoxLayout()
        gr_yol.setSpacing(6)
        self.groot2_yol = QtWidgets.QLineEdit()
        self.groot2_yol.setPlaceholderText('~/Applications/Groot2*.AppImage')
        self.groot2_yol.editingFinished.connect(
            lambda: k.ayar_yaz('groot2_yolu', self.groot2_yol.text().strip()))
        gr_yol.addWidget(self.groot2_yol, 1)
        gr_yol.addWidget(T.dugme('Seç…', ipucu='Groot2 AppImage dosyasını seç', tik=self._groot2_sec))
        kart.ekle(gr_yol)
        self.groot2_indir = T.etiket(
            'Groot2 bulunamadı. İndir: <a href="https://www.behaviortree.dev/groot">'
            'https://www.behaviortree.dev/groot</a>', 'aciklama', sar=True)
        self.groot2_indir.setOpenExternalLinks(True)
        kart.ekle(self.groot2_indir)

        # ---- Sahte algi (acilir bolum)
        kart.ekle(T.ayrac())
        sa_kat = T.Katlanir('Sahte algı (test)', acik=False)
        sa_w = QtWidgets.QWidget()
        sal = QtWidgets.QVBoxLayout(sa_w)
        sal.setContentsMargins(0, 2, 0, 0)
        sal.setSpacing(8)
        sa_uyari = T.etiket('⚠ Gerçek algı yok; bunlar test içindir.', sar=True)
        sa_uyari.setStyleSheet('background: %s; color: %s; border-radius: 6px; padding: 5px 8px; '
                               'font-size: 9pt; font-weight: 600;' % (T.R['sari_acik'], '#6b4a00'))
        sal.addWidget(sa_uyari)

        # Isik
        def _sa_btn(metin, vurgu=T.R['mavi']):
            b = QtWidgets.QPushButton(metin)
            b.setCheckable(True)
            b.setCursor(Qt.PointingHandCursor)
            b.setStyleSheet(
                'QPushButton { padding: 4px 8px; font-size: 9pt; }'
                'QPushButton:checked { background: %s; border-color: %s; color: white; font-weight: 600; }'
                % (vurgu, vurgu))
            return b

        # Isik + mesafe / y
        isik_ust = QtWidgets.QHBoxLayout()
        isik_ust.addWidget(T.etiket('Trafik ışığı (/algi/isiklar)', 'aciklama'))
        isik_ust.addStretch(1)
        isik_ust.addWidget(T.etiket('Mesafe:', 'aciklama'))
        self.sa_isik_mesafe = QtWidgets.QDoubleSpinBox()
        self.sa_isik_mesafe.setRange(0.5, 50.0)
        self.sa_isik_mesafe.setSingleStep(0.5)
        self.sa_isik_mesafe.setValue(12.0)
        self.sa_isik_mesafe.setSuffix(' m')
        self.sa_isik_mesafe.valueChanged.connect(self._sa_isik_konum_degisti)
        isik_ust.addWidget(self.sa_isik_mesafe)
        isik_ust.addWidget(T.etiket('y:', 'aciklama'))
        self.sa_isik_y = QtWidgets.QDoubleSpinBox()
        self.sa_isik_y.setRange(-10.0, 10.0)
        self.sa_isik_y.setSingleStep(0.25)
        self.sa_isik_y.setValue(0.0)
        self.sa_isik_y.setSuffix(' m')
        self.sa_isik_y.valueChanged.connect(self._sa_isik_konum_degisti)
        isik_ust.addWidget(self.sa_isik_y)
        sal.addLayout(isik_ust)
        isik_s = QtWidgets.QHBoxLayout()
        isik_s.setSpacing(4)
        self.sa_isik_dugmeler = {}
        self.sa_isik_grup = QtWidgets.QButtonGroup(self)
        for kod, ad, vurgu in (
                ('kirmizi', 'Kırmızı', T.R['kirmizi']),
                ('sari', 'Sarı', T.R['sari']),
                ('yesil', 'Yeşil', T.R['yesil']),
                ('yok', 'Yok', T.R['ikincil'])):
            b = _sa_btn(ad, vurgu)
            b.clicked.connect(lambda _c, c=kod: self._sa_isik_tik(c))
            self.sa_isik_grup.addButton(b)
            isik_s.addWidget(b)
            self.sa_isik_dugmeler[kod] = b
        self.sa_isik_dugmeler['yok'].setChecked(True)
        sal.addLayout(isik_s)

        # Levha + mesafe / y
        lv_ust = QtWidgets.QHBoxLayout()
        lv_ust.addWidget(T.etiket('Trafik levhası (/algi/levhalar)', 'aciklama'))
        lv_ust.addStretch(1)
        lv_ust.addWidget(T.etiket('Mesafe:', 'aciklama'))
        self.sa_levha_mesafe = QtWidgets.QDoubleSpinBox()
        self.sa_levha_mesafe.setRange(0.5, 50.0)
        self.sa_levha_mesafe.setSingleStep(0.5)
        self.sa_levha_mesafe.setValue(5.0)
        self.sa_levha_mesafe.setSuffix(' m')
        self.sa_levha_mesafe.valueChanged.connect(self._sa_levha_mesafe_degisti)
        lv_ust.addWidget(self.sa_levha_mesafe)
        lv_ust.addWidget(T.etiket('y:', 'aciklama'))
        self.sa_levha_y = QtWidgets.QDoubleSpinBox()
        self.sa_levha_y.setRange(-10.0, 10.0)
        self.sa_levha_y.setSingleStep(0.25)
        self.sa_levha_y.setValue(0.0)
        self.sa_levha_y.setSuffix(' m')
        self.sa_levha_y.valueChanged.connect(self._sa_levha_mesafe_degisti)
        lv_ust.addWidget(self.sa_levha_y)
        sal.addLayout(lv_ust)
        lv_grid = QtWidgets.QGridLayout()
        lv_grid.setSpacing(4)
        self.sa_levha_dugmeler = {}
        self.sa_levha_grup = QtWidgets.QButtonGroup(self)
        levha_secenekler = (
            ('dur', 'Dur'), ('yaya_gecidi', 'Yaya geçidi'),
            ('hiz_sinir_20', 'Hız 20'), ('hiz_sinir_30', 'Hız 30'),
            ('durak', 'Durak'), ('girilmez', 'Girilmez'),
            ('sola_donulmez', 'Sola dönülmez'), ('saga_donulmez', 'Sağa dönülmez'),
            ('yok', 'Yok'),
        )
        for idx, (kod, ad) in enumerate(levha_secenekler):
            b = _sa_btn(ad, T.R['ikincil'] if kod == 'yok' else T.R['mavi'])
            b.clicked.connect(lambda _c, c=kod: self._sa_levha_tik(c))
            self.sa_levha_grup.addButton(b)
            lv_grid.addWidget(b, idx // 4, idx % 4)
            self.sa_levha_dugmeler[kod] = b
        self.sa_levha_dugmeler['yok'].setChecked(True)
        sal.addLayout(lv_grid)

        # Engel (/algi/engeller)
        en_s = QtWidgets.QHBoxLayout()
        en_s.setSpacing(4)
        en_s.addWidget(T.etiket('Engel:', 'aciklama'))
        self.sa_engel_tur = QtWidgets.QComboBox()
        self.sa_engel_tur.addItem('statik', 'statik')
        self.sa_engel_tur.addItem('arac', 'arac')
        self.sa_engel_tur.addItem('yaya', 'yaya')
        self.sa_engel_tur.addItem('bilinmeyen', 'bilinmeyen')
        self.sa_engel_tur.currentIndexChanged.connect(self._sa_engel_mesafe_degisti)
        en_s.addWidget(self.sa_engel_tur)
        self.sa_engel_mesafe = QtWidgets.QDoubleSpinBox()
        self.sa_engel_mesafe.setRange(0.5, 50.0)
        self.sa_engel_mesafe.setSingleStep(0.5)
        self.sa_engel_mesafe.setValue(4.0)
        self.sa_engel_mesafe.setSuffix(' m')
        self.sa_engel_mesafe.valueChanged.connect(self._sa_engel_mesafe_degisti)
        en_s.addWidget(self.sa_engel_mesafe)
        en_s.addWidget(T.etiket('y:', 'aciklama'))
        self.sa_engel_y = QtWidgets.QDoubleSpinBox()
        self.sa_engel_y.setRange(-10.0, 10.0)
        self.sa_engel_y.setSingleStep(0.25)
        self.sa_engel_y.setValue(0.0)
        self.sa_engel_y.setSuffix(' m')
        self.sa_engel_y.valueChanged.connect(self._sa_engel_mesafe_degisti)
        en_s.addWidget(self.sa_engel_y)
        self.sa_engel_var = _sa_btn('Engel var', T.R['kirmizi'])
        self.sa_engel_var.clicked.connect(lambda: self._sa_engel_tik(True))
        self.sa_engel_yok = _sa_btn('Yok', T.R['ikincil'])
        self.sa_engel_yok.setChecked(True)
        self.sa_engel_yok.clicked.connect(lambda: self._sa_engel_tik(False))
        eg = QtWidgets.QButtonGroup(self)
        eg.addButton(self.sa_engel_var)
        eg.addButton(self.sa_engel_yok)
        en_s.addWidget(self.sa_engel_var)
        en_s.addWidget(self.sa_engel_yok)
        sal.addLayout(en_s)

        # Yaya (/algi/engeller class_id='yaya')
        yy_s = QtWidgets.QHBoxLayout()
        yy_s.setSpacing(4)
        yy_s.addWidget(T.etiket('Yaya:', 'aciklama'))
        self.sa_yaya_mesafe = QtWidgets.QDoubleSpinBox()
        self.sa_yaya_mesafe.setRange(0.5, 50.0)
        self.sa_yaya_mesafe.setSingleStep(0.5)
        self.sa_yaya_mesafe.setValue(4.0)
        self.sa_yaya_mesafe.setSuffix(' m')
        self.sa_yaya_mesafe.valueChanged.connect(self._sa_yaya_konum_degisti)
        yy_s.addWidget(self.sa_yaya_mesafe)
        yy_s.addWidget(T.etiket('y:', 'aciklama'))
        self.sa_yaya_y = QtWidgets.QDoubleSpinBox()
        self.sa_yaya_y.setRange(-10.0, 10.0)
        self.sa_yaya_y.setSingleStep(0.25)
        self.sa_yaya_y.setValue(0.0)
        self.sa_yaya_y.setSuffix(' m')
        self.sa_yaya_y.valueChanged.connect(self._sa_yaya_konum_degisti)
        yy_s.addWidget(self.sa_yaya_y)
        self.sa_yaya_var = _sa_btn('Yaya var', T.R['kirmizi'])
        self.sa_yaya_var.clicked.connect(lambda: self._sa_yaya_tik(True))
        self.sa_yaya_yok = _sa_btn('Yok', T.R['ikincil'])
        self.sa_yaya_yok.setChecked(True)
        self.sa_yaya_yok.clicked.connect(lambda: self._sa_yaya_tik(False))
        yg = QtWidgets.QButtonGroup(self)
        yg.addButton(self.sa_yaya_var)
        yg.addButton(self.sa_yaya_yok)
        yy_s.addWidget(self.sa_yaya_var)
        yy_s.addWidget(self.sa_yaya_yok)
        yy_s.addStretch(1)
        sal.addLayout(yy_s)

        # Temizle + 5 Hz yayin durumu
        sa_alt = QtWidgets.QHBoxLayout()
        sa_alt.addWidget(T.dugme('Hepsini temizle', 'tehlike',
                                 ipucu='Tüm sahte algıyı sıfırlar (yok/inf/false) ve yayını durdurur.',
                                 tik=self._sa_temizle))
        sa_alt.addStretch(1)
        self.sa_yayin_hap = T.Hap('kapali', 'Yayın kapalı')
        sa_alt.addWidget(self.sa_yayin_hap)
        sal.addLayout(sa_alt)
        sa_kat.form.addRow(sa_w)
        kart.ekle(sa_kat)
        sl.addWidget(kart)

        # ---- Gorevler (secili rotanin GEOJSON noktalari ve gorev_N turleri)
        kart = T.Kart('Görevler', aciklama='Seçili rotanın GEOJSON noktaları. Her gorev_N için yarışma '
                      'günü hakeme göre Geçiş veya Yolcu (dur 15-20 s) seç.')
        self.gorev_karti = kart
        self.gorev_yeniden_baslat_uyari = T.etiket(
            '⚠ Rota veya görev türü değişti — geçerli olması için Davranış ağacını kapatıp yeniden başlat.',
            sar=True)
        self.gorev_yeniden_baslat_uyari.setStyleSheet(
            'color: %s; background: %s; border-radius: 6px; padding: 6px 8px; font-size: 9pt; font-weight: 600;'
            % (T.R['turuncu'], T.R['turuncu_acik']))
        self.gorev_yeniden_baslat_uyari.hide()
        kart.ekle(self.gorev_yeniden_baslat_uyari)
        self.gorev_liste_kutu = QtWidgets.QWidget()
        self.gorev_liste_layout = QtWidgets.QGridLayout(self.gorev_liste_kutu)
        self.gorev_liste_layout.setContentsMargins(0, 2, 0, 2)
        self.gorev_liste_layout.setHorizontalSpacing(10)
        self.gorev_liste_layout.setVerticalSpacing(6)
        self.gorev_liste_layout.setColumnStretch(1, 1)
        kart.ekle(self.gorev_liste_kutu)
        sl.addWidget(kart)

        # ---- ayarlar (moda gore)
        kart = T.Kart('Sürüş ayarları')
        self.ayar_karti = kart
        kart.ekle(self.satir('kontrol', kisa=True))
        kart.ekle(T.ayrac())
        f = form()
        self.rota = QtWidgets.QComboBox()
        self.rota.addItems(M.rotalar())
        self.rota.setToolTip('carla/ros2_ws/src/demetal_lane/rotalar/*.geojson\n'
                             'ucuncutur: baştan sona sorunsuz (~150 m). birincitur: haritadaki kopuklukta takılır.\n'
                             'ornek_sartname_bicimi: yalnız coordinates + name/description/nokta_id.')
        self.rota.currentTextChanged.connect(k.rota_degisti)
        self.rota_satir = ('Rota', self.rota)
        f.addRow(*self.rota_satir)
        hz = QtWidgets.QHBoxLayout()
        self.hiz = QtWidgets.QSlider(Qt.Horizontal)
        self.hiz.setRange(5, 100)          # 0,1 m/s adim
        self.hiz.valueChanged.connect(self._hiz)
        self.hiz_etiket = T.etiket('', 'deger')
        self.hiz_etiket.setMinimumWidth(110)
        hz.addWidget(self.hiz, 1)
        hz.addWidget(self.hiz_etiket)
        f.addRow('Hedef hız', hz)
        pz = QtWidgets.QHBoxLayout()
        self.pay = QtWidgets.QSlider(Qt.Horizontal)
        self.pay.setRange(0, 100)
        self.pay.valueChanged.connect(self._pay)
        self.pay_etiket = T.etiket('', 'deger')
        self.pay_etiket.setMinimumWidth(110)
        pz.addWidget(self.pay, 1)
        pz.addWidget(self.pay_etiket)
        self.pay_w = QtWidgets.QWidget()
        self.pay_w.setLayout(pz)
        pz.setContentsMargins(0, 0, 0, 0)
        self.pay_l = QtWidgets.QLabel('Şerit payı')
        self.pay_l.setToolTip('Rota + Şerit modunda direksiyonun ne kadarını şerit önerisi belirlesin.\n'
                              '%0: yalnız rota · %100: yalnız şerit (güvenilir olduğu sürece).')
        f.addRow(self.pay_l, self.pay_w)
        kart.ekle(f)
        kart.ekle(T.etiket('Hız ve şerit payı araç giderken de değişir.', 'aciklama'))
        sl.addWidget(kart)

        # ---- serit algilama
        kart = T.Kart('Şerit algılama (görüntü işleme)')
        self.serit_karti = kart
        ayar = QtWidgets.QWidget()
        f = form()
        f.setContentsMargins(0, 4, 0, 0)
        ayar.setLayout(f)
        self.dedektor = QtWidgets.QComboBox()
        self.dedektor.addItem('osm — klasik görüntü işleme (önerilen)', 'osm')
        self.dedektor.addItem('yolo — yapay zekâ (YOLO segmentasyon)', 'yolo')
        self.dedektor.addItem('cv — basit renk/kenar', 'cv')
        self.dedektor.setToolTip('Değişiklik şerit algılama yeniden açılınca geçerli olur.')
        self.dedektor.currentIndexChanged.connect(lambda: k.ayar_yaz('dedektor', self.dedektor.currentData()))
        f.addRow('Yöntem', self.dedektor)
        self.serit_pencere = QtWidgets.QCheckBox('Algoritmanın kendi ayrıntı penceresini de aç')
        self.serit_pencere.toggled.connect(lambda v: k.ayar_yaz('serit_pencere', v))
        f.addRow(self.serit_pencere)
        kart.ekle(self.satir('serit', ayar))
        sl.addWidget(kart)

        sl.addStretch(1)
        self.govde.addWidget(kaydirilir(sol, 450))

        # ---- sag: canli durum + ekranlar
        sag = QtWidgets.QVBoxLayout()
        sag.setSpacing(14)
        self.canli = CanliSerit(k)
        sag.addWidget(self.canli)
        self.serit_ekran = SeritEkrani(k.veri)
        self.kus = KusbakisiEkrani(k.veri)
        b = EkranKutusu('Ön kamera · şerit algılama', self.serit_ekran,
                        'Şerit algoritmasının gördüğü: bulduğu şerit çizgileri ve önerdiği direksiyon. '
                        'Şerit algılama kapalıyken boştur.')
        self.serit_ekran_kutu = b
        k2 = EkranKutusu('Kuşbakışı', self.kus,
                         'Yukarıdan harita. Gri: yollar (CARLA) · mor: rota (CARLA) / VSLAM (Gazebo) · yeşil: gerçek yol · '
                         'mavi: VSLAM (CARLA) / Yerel EKF (Gazebo) · turuncu: EKF (CARLA) / Global EKF (Gazebo). '
                         'Tahminlerin yeşilden ne kadar ayrıldığı, hatasıdır.')
        temizle = T.dugme('İzleri sil', ipucu='Çizilen yolları sıfırlar.', tik=self.kus.sifirla)
        k2.sag.addWidget(temizle)
        ay = QtWidgets.QSplitter(Qt.Horizontal)
        ay.setChildrenCollapsible(False)
        ay.addWidget(b)
        ay.addWidget(k2)
        ay.setSizes([500, 600])
        sag.addWidget(ay, 1)
        self.govde.addLayout(sag, 1)

    def _gz_test_tik(self):
        m = self.k.moduller['gz_test']
        if m.s.calisiyor():
            self.k.kapat(m)
        else:
            self.k.ac(m)

    def _hiz(self, v):
        ms = v / 10.0
        self.hiz_etiket.setText('%.1f m/s · %.0f km/sa' % (ms, ms * 3.6))
        self.k.hiz_ayarla(ms)

    def _pay(self, v):
        self.pay_etiket.setText('%%%d şerit' % v)
        self.k.pay_ayarla(v / 100.0)

    def ayarlari_yukle(self):
        a = self.k._ayar
        self.hiz.blockSignals(True)
        self.hiz.setValue(int(round(float(self.k.senaryo.get('hedef_hiz', 3.0)) * 10)))
        self.hiz.blockSignals(False)
        self._hiz_etiket()
        self.pay.blockSignals(True)
        self.pay.setValue(int(round(a['serit_agirlik'] * 100)))
        self.pay.blockSignals(False)
        self.pay_etiket.setText('%%%d şerit' % self.pay.value())
        self.rota.blockSignals(True)
        self.rota.setCurrentText(a['rota'])
        self.rota.blockSignals(False)
        self.gorevler_yukle()
        self.dedektor.blockSignals(True)
        self.dedektor.setCurrentIndex(max(0, self.dedektor.findData(a['dedektor'])))
        self.dedektor.blockSignals(False)
        self.serit_pencere.blockSignals(True)
        self.serit_pencere.setChecked(a['serit_pencere'])
        self.serit_pencere.blockSignals(False)
        yol = str(a.get('groot2_yolu', '') or '').strip()
        if not yol or not os.path.isfile(yol):
            bulunan = self._groot2_varsayilan()
            if bulunan:
                yol = bulunan
                self.k.ayar_yaz('groot2_yolu', yol)
        self.groot2_yol.setText(yol)
        self._groot2_durum_tazele()

    def elle_mod_uyarisi_goster(self, mod_adi):
        self._elle_uyari_mod = mod_adi

    @staticmethod
    def _groot2_varsayilan():
        adaylar = sorted(glob.glob(os.path.expanduser('~/Applications/Groot2*.AppImage')), reverse=True)
        for y in adaylar:
            if os.path.isfile(y):
                return y
        for ad in ('Groot2', 'groot2'):
            w = shutil.which(ad)
            if w:
                return w
        return ''

    def _groot2_sec(self):
        basla_dir = os.path.expanduser('~/Applications')
        if not os.path.isdir(basla_dir):
            basla_dir = os.path.expanduser('~')
        yol, _ = QtWidgets.QFileDialog.getOpenFileName(
            self, 'Groot2 AppImage seç', basla_dir, 'AppImage (*.AppImage);;Tüm dosyalar (*)')
        if yol:
            self.groot2_yol.setText(yol)
            self.k.ayar_yaz('groot2_yolu', yol)
            self._groot2_durum_tazele()

    def _groot2_mevcut_yol(self):
        yol = os.path.expanduser(self.groot2_yol.text().strip())
        if yol and os.path.isfile(yol):
            return yol
        return self._groot2_varsayilan()

    def _groot2_durum_tazele(self):
        yol = self._groot2_mevcut_yol()
        var = bool(yol)
        self.groot2_ac.setEnabled(var)
        self.groot2_ac.setToolTip(
            'Groot2 başlatır (Monitor -> localhost:1667)' if var
            else 'Groot2 AppImage bulunamadı. https://www.behaviortree.dev/groot adresinden indirip yolu seç.')
        self.groot2_indir.setVisible(not var)

    def _groot2_baslat(self):
        yol = self._groot2_mevcut_yol()
        if not yol:
            self._groot2_durum_tazele()
            return
        try:
            subprocess.Popen([yol], start_new_session=True,
                             stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            self.k.gunluk('Groot2 açıldı (%s) — Monitor sekmesinde localhost:1667\'ye bağlan.' % yol)
        except OSError as e:
            self.k.gunluk('Groot2 açılamadı (%s): %s (çalıştırılabilir değilse: chmod +x %s)' % (yol, e, yol))

    def _sa_secili_isik(self):
        for kod, b in self.sa_isik_dugmeler.items():
            if b.isChecked():
                return kod
        return 'yok'

    def _sa_secili_levha(self):
        for kod, b in self.sa_levha_dugmeler.items():
            if b.isChecked():
                return kod
        return 'yok'

    def _sa_isik_tik(self, kod):
        self.k.ros.dugum.sahte_algi_yayinla(
            isik=kod,
            isik_mesafe=float(self.sa_isik_mesafe.value()),
            isik_y=float(self.sa_isik_y.value()),
        )

    def _sa_isik_konum_degisti(self, _v):
        kod = self._sa_secili_isik()
        if kod != 'yok':
            self.k.ros.dugum.sahte_algi_yayinla(
                isik=kod,
                isik_mesafe=float(self.sa_isik_mesafe.value()),
                isik_y=float(self.sa_isik_y.value()),
            )

    def _sa_levha_tik(self, kod):
        m = math.inf if kod == 'yok' else float(self.sa_levha_mesafe.value())
        self.k.ros.dugum.sahte_algi_yayinla(
            levha=kod, levha_mesafe=m, levha_y=float(self.sa_levha_y.value())
        )

    def _sa_levha_mesafe_degisti(self, _v):
        kod = self._sa_secili_levha()
        if kod != 'yok':
            self.k.ros.dugum.sahte_algi_yayinla(
                levha=kod,
                levha_mesafe=float(self.sa_levha_mesafe.value()),
                levha_y=float(self.sa_levha_y.value()),
            )

    def _sa_engel_tik(self, var):
        m = float(self.sa_engel_mesafe.value()) if var else math.inf
        self.k.ros.dugum.sahte_algi_yayinla(
            engel_tur=str(self.sa_engel_tur.currentData() or 'statik'),
            engel_mesafe=m,
            engel_y=float(self.sa_engel_y.value()),
        )

    def _sa_engel_mesafe_degisti(self, _v):
        if self.sa_engel_var.isChecked():
            self.k.ros.dugum.sahte_algi_yayinla(
                engel_tur=str(self.sa_engel_tur.currentData() or 'statik'),
                engel_mesafe=float(self.sa_engel_mesafe.value()),
                engel_y=float(self.sa_engel_y.value()),
            )

    def _sa_yaya_tik(self, var):
        self.k.ros.dugum.sahte_algi_yayinla(
            yaya=bool(var),
            yaya_mesafe=float(self.sa_yaya_mesafe.value()),
            yaya_y=float(self.sa_yaya_y.value()),
        )

    def _sa_yaya_konum_degisti(self, _v):
        if self.sa_yaya_var.isChecked():
            self.k.ros.dugum.sahte_algi_yayinla(
                yaya=True,
                yaya_mesafe=float(self.sa_yaya_mesafe.value()),
                yaya_y=float(self.sa_yaya_y.value()),
            )

    def _sa_temizle(self):
        self.sa_isik_dugmeler['yok'].setChecked(True)
        self.sa_levha_dugmeler['yok'].setChecked(True)
        self.sa_engel_yok.setChecked(True)
        self.sa_yaya_yok.setChecked(True)
        self.k.ros.dugum.sahte_algi_temizle()

    @staticmethod
    def _karar_oncelik_renk(yol, eylem, neden):
        y = yol or ''
        e = eylem or ''
        n = neden or ''
        if 'Guvenlik' in y or 'AcilDur' in e or 'EngelDur' in y or n.startswith('acil:') or n in ('engel_yakin', 'dinamik_engel'):
            return 'Güvenlik', T.R['kirmizi'], T.R['kirmizi_acik']
        if 'TrafikIsigi' in y or 'Isik' in y or n in ('kirmizi_isik', 'sari_isik'):
            return 'Işık', T.R['turuncu'], T.R['turuncu_acik']
        if 'Baslangic' in y or n in ('baslangic_bekleme', 'yon_arama'):
            return 'Başlangıç', T.R['mavi'], T.R['mavi_acik']
        if 'Levhalar' in y or any(k in y for k in ('DurLevhasi', 'Girilmez', 'YayaGecidi', 'HizSiniri', 'DurakLevhasi')) \
                or n in ('dur_levhasi', 'dur_levhasi_bekleme', 'girilmez_levhasi'):
            return 'Levha', T.R['sari'], T.R['sari_acik']
        if n in ('park_zaman_asimi', 'park_uygun_degil'):
            return 'Park', T.R['kirmizi'], T.R['kirmizi_acik']
        if n in ('park_alan_dolu', 'park_eksik'):
            return 'Park', T.R['turuncu'], T.R['turuncu_acik']
        if 'Park' in y or n.startswith('park_'):
            return 'Park', T.R['yesil'], T.R['yesil_acik']
        return 'Görev', T.R['yesil'], T.R['yesil_acik']

    def _karar_tazele(self, gz):
        self.karar_gz_notu.setVisible(False)
        self._groot2_durum_tazele()
        v = self.k.veri
        with v.lock:
            taze = v.taze('karar', sn=2.0)
            d = dict(v.karar) if taze else {}
            sa_etkin = v.sahte_algi_etkin
        self.sa_yayin_hap.ayarla('calisiyor' if sa_etkin else 'kapali',
                                  '5 Hz yayınlanıyor' if sa_etkin else 'Yayın kapalı')
        if not taze or not d:
            self.karar_kutu.setStyleSheet(
                'QFrame { background: %s; border: 1px solid %s; border-left: 4px solid %s; border-radius: 8px; }'
                % (T.R['gri_acik'], T.R['cizgi'], T.R['soluk']))
            self.karar_oncelik_rozet.setText('Veri yok (2 s)')
            self.karar_oncelik_rozet.setStyleSheet(
                'background: %s; color: white; border-radius: 8px; padding: 2px 8px; font-weight: 700; font-size: 9pt;'
                % T.R['soluk'])
            self.karar_agac_durum.setText('—')
            self.karar_kaynak_etiket.setText('konum: —')
            self.karar_yol.setText('Davranış ağacından /karar/durum bekleniyor…')
            self.karar_yol.setStyleSheet(
                'font-family: "Ubuntu Mono", "DejaVu Sans Mono", monospace; font-size: 9pt; color: %s;'
                % T.R['soluk'])
            for a in self.karar_alan.values():
                a.setText('—')
                a.setStyleSheet('font-weight: 600; color: %s;' % T.R['soluk'])
            return

        yol_ham = d.get('etkin_dugum') or ''
        yol_goster = yol_ham.replace('::', ' > ').replace('/', ' > ') if yol_ham else '—'
        eylem = d.get('etkin_eylem') or ''
        neden = d.get('neden') or ''
        oncelik_ad, renk, acik_renk = self._karar_oncelik_renk(yol_ham, eylem, neden)
        self.karar_kutu.setStyleSheet(
            'QFrame { background: #ffffff; border: 1px solid %s; border-left: 4px solid %s; border-radius: 8px; }'
            % (T.R['cizgi'], renk))
        self.karar_oncelik_rozet.setText(oncelik_ad)
        self.karar_oncelik_rozet.setStyleSheet(
            'background: %s; color: %s; border-radius: 8px; padding: 2px 8px; font-weight: 700; font-size: 9pt;'
            % (acik_renk, renk))

        agac_durum = d.get('agac_durum') or '—'
        self.karar_agac_durum.setText('%s%s' % (agac_durum, ' · ' + eylem if eylem else ''))

        kt = d.get('kara_tahta') or {}
        konum_kaynak = kt.get('konum_kaynak') or 'yok'
        konum_guv = kt.get('konum_guvenilir')
        self.karar_kaynak_etiket.setText('konum: %s (%s)' % (
            konum_kaynak, 'güvenilir' if konum_guv else 'güvenilmez'))
        lok_asama = kt.get('lok_asama') or d.get('lok_asama') or ''
        lok_yazi = {
            'bekleme': 'Başlangıç: 12 s bekleme',
            'yon_arama': 'GPS yönü aranıyor',
            'hazir': 'Hazır',
        }.get(lok_asama, lok_asama or '—')
        self.karar_alan['lok_asama'].setText(lok_yazi)
        self.karar_yol.setText(yol_goster)
        self.karar_yol.setStyleSheet(
            'font-family: "Ubuntu Mono", "DejaVu Sans Mono", monospace; font-size: 9pt; font-weight: 600; color: %s;'
            % T.R['yazi'])

        komut = d.get('komut') or {}
        kmod = komut.get('mod', '—')
        khiz = komut.get('hedef_hiz')
        khiz_yazi = '%.2f m/s' % khiz if isinstance(khiz, (int, float)) else '—'
        self.karar_alan['komut'].setText('%s · %s%s' % (kmod, khiz_yazi, ' · ' + neden if neden else ''))

        g_idx = kt.get('gorev_indeksi', 0)
        g_top = kt.get('toplam_gorev', 0)
        g_ad = kt.get('mevcut_gorev') or 'yok'
        self.karar_alan['gorev'].setText('%s / %s%s' % (g_idx, g_top, ' (%s)' % g_ad if g_ad != 'yok' else ''))

        hm = kt.get('hedef_mesafe_m')
        pm = kt.get('park_mesafe_m')
        if isinstance(hm, (int, float)) and hm >= 0:
            mesafe_yazi = '%.1f m' % hm
        elif isinstance(pm, (int, float)) and pm >= 0:
            mesafe_yazi = 'park: %.1f m' % pm
        else:
            mesafe_yazi = '—'
        self.karar_alan['mesafe'].setText(mesafe_yazi)

        son_sonuc = d.get('son_gorev_sonucu')
        if isinstance(son_sonuc, dict):
            s_ad = son_sonuc.get('ad') or '—'
            s_durum = son_sonuc.get('durum') or 'tamamlandi'
            s_m = son_sonuc.get('durus_mesafe_m')
            s_tol = son_sonuc.get('tolerans_icinde')
            s_m_yazi = '%.2f m' % s_m if isinstance(s_m, (int, float)) else '—'
            if s_durum == 'kacirildi':
                s_tol_yazi = '✗ kaçırıldı (puan=0)'
            else:
                s_tol_yazi = '✓ tolerans içi' if s_tol else '✗ tolerans dışı'
            self.karar_alan['son_gorev'].setText('%s · %s · %s' % (s_ad, s_m_yazi, s_tol_yazi))
        else:
            self.karar_alan['son_gorev'].setText('—')

        p_durum = d.get('park_durum') or kt.get('park_durum') or 'bekliyor'
        p_yer = d.get('park_yeri', kt.get('park_yeri'))
        p_sonuc = d.get('park_sonucu') or kt.get('park_sonucu')
        p_puan = d.get('park_puan')
        p_teker = d.get('park_icerde_teker')
        p_kalan = d.get('park_kalan_sure_s')
        p_parca = []
        if p_yer is not None:
            p_parca.append('yer #%s' % p_yer)
        p_parca.append(str(p_durum))
        if p_sonuc:
            p_parca.append('(%s/4 teker, %+d p)' % (p_teker if p_teker is not None else '?',
                                                     p_puan if p_puan is not None else 0))
        elif isinstance(p_kalan, (int, float)):
            p_parca.append('kalan %.0f s' % p_kalan)
        self.karar_alan['park'].setText(' · '.join(p_parca))

        isik = kt.get('isik') or 'yok'
        im = kt.get('isik_mesafe_m')
        isik_yazi = '%s (%.1f m)' % (isik, im) if isik != 'yok' and isinstance(im, (int, float)) else isik
        levha = kt.get('levha') or 'yok'
        lm = kt.get('levha_mesafe_m')
        levha_yazi = '%s (%.1f m)' % (levha, lm) if levha != 'yok' and isinstance(lm, (int, float)) else levha
        em = kt.get('engel_mesafe_m')
        dm = kt.get('dinamik_engel_mesafe_m')
        dtur = kt.get('dinamik_engel_tur') or 'yok'
        if kt.get('dinamik_engel_var') and isinstance(dm, (int, float)):
            engel_yazi = '%s %.1f m' % (dtur, dm)
        elif isinstance(em, (int, float)):
            engel_yazi = '%.1f m' % em
        else:
            engel_yazi = 'yok'
        yaya_yazi = 'var' if kt.get('yaya_var') else 'yok'
        hs = kt.get('hiz_siniri_ms')
        hs_ek = ' · hız sınırı %.1f m/s' % hs if isinstance(hs, (int, float)) else ''
        self.karar_alan['algi'].setText(
            'ışık: %s · levha: %s · engel: %s · yaya: %s%s' % (isik_yazi, levha_yazi, engel_yazi, yaya_yazi, hs_ek))
        for k_ad, a in self.karar_alan.items():
            if k_ad == 'son_gorev' and isinstance(d.get('son_gorev_sonucu'), dict):
                renk_s = T.R['yesil'] if d['son_gorev_sonucu'].get('tolerans_icinde') else T.R['turuncu']
                a.setStyleSheet('font-weight: 600; color: %s;' % renk_s)
            elif k_ad == 'park':
                if p_durum in ('tam',):
                    renk_p = T.R['yesil']
                elif p_durum in ('park_zaman_asimi', 'uygun_degil'):
                    renk_p = T.R['kirmizi']
                elif p_durum in ('alan_dolu', 'eksik', 'duzeltme'):
                    renk_p = T.R['turuncu']
                else:
                    renk_p = T.R['yazi']
                a.setStyleSheet('font-weight: 600; color: %s;' % renk_p)
            else:
                a.setStyleSheet('font-weight: 600; color: %s;' % T.R['yazi'])

    def _hiz_etiket(self):
        ms = self.hiz.value() / 10.0
        self.hiz_etiket.setText('%.1f m/s · %.0f km/sa' % (ms, ms * 3.6))

    def gorevler_yukle(self):
        while self.gorev_liste_layout.count():
            oge = self.gorev_liste_layout.takeAt(0)
            if oge.widget() is not None:
                oge.widget().deleteLater()
        rota = self.k._ayar.get('rota', 'ucuncutur')
        noktalar = M.rota_noktalari(rota)
        if not noktalar:
            self.gorev_liste_layout.addWidget(
                T.etiket('Rota dosyasında nokta bulunamadı (%s.geojson).' % rota, 'aciklama', True), 0, 0, 1, 2)
            return
        kayitli = (self.k._ayar.get('gorev_turleri') or {}).get(rota) or {}
        for satir_i, (ad, aciklama, duzenlenebilir, varsayilan) in enumerate(noktalar):
            ad_lbl = T.etiket(ad)
            ad_lbl.setStyleSheet('font-family: "Ubuntu Mono", "DejaVu Sans Mono", monospace; font-weight: 600;')
            if aciklama:
                ad_lbl.setToolTip(aciklama)
            self.gorev_liste_layout.addWidget(ad_lbl, satir_i, 0)
            if duzenlenebilir:
                cb = QtWidgets.QComboBox()
                cb.setSizeAdjustPolicy(QtWidgets.QComboBox.AdjustToMinimumContentsLengthWithIcon)
                cb.setMinimumContentsLength(8)
                cb.addItem('Yolcu (dur 15-20 s)', 'yolcu')
                cb.addItem('Geçiş', 'gecis')
                secili = kayitli.get(ad, varsayilan)
                idx = cb.findData(secili)
                cb.setCurrentIndex(max(0, idx))
                cb.currentIndexChanged.connect(
                    lambda _i, r=rota, a=ad, kutu=cb: self.k.gorev_turu_degisti(r, a, kutu.currentData()))
                self.gorev_liste_layout.addWidget(cb, satir_i, 1)
            else:
                k = ad.strip().lower()
                yapi = 'Başlangıç' if k == 'start' else ('Park girişi' if k == 'park_giris' else 'Park alanı')
                lbl = T.etiket(yapi, 'aciklama')
                self.gorev_liste_layout.addWidget(lbl, satir_i, 1)

    def sim_modu_uygula(self, gz):
        self.gz_test_karti.setVisible(gz)
        self.gorev_karti.setEnabled(not gz)
        self.gorev_karti.setToolTip(
            'Gazebo\'da varsayılan test_goals_flat.geojson görevleri kullanılır.' if gz else '')
        self.ayar_karti.setEnabled(True)
        self.ayar_karti.setToolTip('')
        self.rota.setEnabled(not gz)
        self.rota.setToolTip('Gazebo\'da varsayılan test_goals_flat.geojson kullanılır.' if gz else '')
        serit_ip = "şerit algısı yalnız CARLA'da: osm CARLA haritası, YOLO CARLA görüntüsüyle eğitildi" if gz else ''
        self.serit_karti.setEnabled(not gz)
        self.serit_karti.setToolTip(serit_ip)
        self.serit_ekran_kutu.setEnabled(not gz)
        self.serit_ekran_kutu.setToolTip(serit_ip)
        self.karar_gz_notu.setVisible(False)
        self.canli.sim_modu_uygula(gz)

    def tazele(self):
        super().tazele()
        k = self.k
        gz = k.sim_turu == 'gazebo'
        kopru = k.kopru_acik()
        mod = k.aktif_surus_modu() if kopru else None
        for ad, mk in self.mod_kartlari.items():
            if gz and ad in ('kumanda', 'serit', 'hibrit'):
                mk.setEnabled(False)
                mk.setToolTip(CARLA_MOD_IPUCU.get(ad, 'yalnız CARLA'))
                mk.blockSignals(True)
                mk.setChecked(False)
                mk.blockSignals(False)
                mk._stil(False)
                continue
            mk.setEnabled(kopru)
            mk.setToolTip(mk._orijinal_ipucu)
            mk.blockSignals(True)
            mk.setChecked(ad == mod)
            mk.blockSignals(False)
            mk._stil(ad == mod)
        self.sifirla.setEnabled(kopru and not gz)
        self.sifirla.setToolTip(
            'yalnız CARLA: aracı başlangıca alma servisi CARLA köprüsüne bağlıdır.' if gz else '')
        odom_global_taze = k.veri.taze('odom_global', sn=2.5)
        if kopru and not odom_global_taze:
            lok_d = k.moduller['lokalizasyon'].durum()[0]
            if lok_d in ('basliyor', 'calisiyor'):
                self.lok_uyari_yazi.setText(
                    '⏳ Rota için lokalizasyon (/odometry/global) bekleniyor — araç dururken ~12 s sürer.')
                self.lok_ac_dugme.hide()
            else:
                self.lok_uyari_yazi.setText(
                    '⚠ Rota için lokalizasyon (/odometry/global) gerekli — Pure Pursuit gerçek araçtaki gibi EKF konumunu kullanır.')
                hazir_lok, _ = k.moduller['lokalizasyon'].hazir_mi()
                self.lok_ac_dugme.setEnabled(hazir_lok)
                self.lok_ac_dugme.show()
            self.lok_uyari_kutu.show()
        else:
            self.lok_uyari_kutu.hide()
        if gz:
            td, _ = k.moduller['gz_test'].durum()
            calisiyor = k.moduller['gz_test'].s.calisiyor()
            self.gz_test_hap.ayarla(td)
            self.gz_test_dugme.setEnabled(kopru and td != 'kapaniyor')
            self.gz_test_dugme.setText('■  Test sürüşünü durdur' if calisiyor else '▶  Test sürüşü (drive_pattern)')
            self.gz_test_dugme.setObjectName('tehlike' if calisiyor else 'birincil')
            T.yenile_stil(self.gz_test_dugme)
        if not kopru:
            self.mod_uzun.setText('Önce Gazebo simülatörünü aç ("Başlarken" sayfası, adım 1).' if gz
                                  else 'Önce aracı aç ("Başlarken" sayfası, adım 2).')
        elif mod:
            uzun = next((m[3] for m in SURUS_MODLARI if m[0] == mod), '')
            if not uzun and mod == 'ortak':
                uzun = 'Ortak kontrol arayüzü (/arac/komut): dış kontrol düğümü (yol_takip) sürer.'
            self.mod_uzun.setText(uzun.replace('\n', '<br>'))
        hata = (k.veri.surus or {}).get('hata') if (kopru and not gz) else ''
        kd = k.veri.kontrol if k.veri.taze('kontrol') else {}
        hiz_mevcut = k.veri.gz_hiz if gz else k.veri.hiz
        if kopru and mod in ('serit', 'waypoint', 'hibrit') and (kd.get('hedef_hiz') or 0) > 0.5 and hiz_mevcut < 0.15:
            self._takili_t = self._takili_t or time.time()
        else:
            self._takili_t = None
        if not hata and self._takili_t and time.time() - self._takili_t > 4:
            hata = ('Araç ilerleyemiyor: bir yere takılmış olabilir (kuşbakışına ve simülatör penceresine bak). '
                    'Kurtarmak için sağ üstteki "Aracı başlangıca al".')
        self.mod_uyari.setText('⚠ ' + hata if hata else '')
        self.mod_uyari.setVisible(bool(hata))
        agac_acik = k.davranis_acik_mi()
        bekleyen_rota = bool(k._bekleyen_davranis and k._bekleyen_davranis.get('rota_modu'))
        if not agac_acik:
            k.agac_yeniden_baslat_gerekli = False
        self.gorev_yeniden_baslat_uyari.setVisible(bool(not gz and agac_acik and k.agac_yeniden_baslat_gerekli))
        if not agac_acik and not bekleyen_rota:
            self._elle_uyari_mod = None
            self.agac_surus_bilgi.hide()
            self.agac_elle_kutu.hide()
        else:
            if (agac_acik and k.moduller['davranis'].rota_modu) or bekleyen_rota:
                self.agac_surus_bilgi.setText(
                    'Rota modu: davranış ağacı başlangıcı yönetir (12 s bekleme, GPS yönü için düz sürüş), '
                    'görev noktalarında durmaz.')
            else:
                self.agac_surus_bilgi.setText(
                    'Davranış ağacı sürüyor — kararlar (/karar/komut) yol_takip üzerinden aracı yönetir.')
            if agac_acik and self._elle_uyari_mod:
                self.agac_elle_yazi.setText(
                    '⚠ Elle "%s" seçildi — elle sürmek için Davranış ağacını durdur.'
                    % self._elle_uyari_mod)
                self.agac_elle_kutu.show()
            else:
                self.agac_elle_kutu.hide()
            self.agac_surus_bilgi.show()
        rotali = mod in ('waypoint', 'hibrit')
        self.pay_l.setVisible(mod == 'hibrit' and not gz)
        self.pay_w.setVisible(mod == 'hibrit' and not gz)
        self.rota.setEnabled(not gz)
        self.klavye_karti.setVisible(mod == 'klavye')
        self.kumanda_karti.setVisible(mod == 'kumanda')
        if mod == 'klavye':
            Q = Qt
            ts = k.tuslar
            for ad, kodlar in (('W', (Q.Key_W, Q.Key_Up)), ('A', (Q.Key_A, Q.Key_Left)), ('S', (Q.Key_S, Q.Key_Down)),
                               ('D', (Q.Key_D, Q.Key_Right)), ('␣', (Q.Key_Space,))):
                self.tuslar[ad].bas(any(c in ts for c in kodlar))
            self.tuslar['R'].bas(k.geri_vites)
            self.vites.setText('Vites: %s%s' % ('GERİ' if k.geri_vites else 'İLERİ',
                                                '  ·  el freni çekili' if Q.Key_Space in ts else ''))
        if mod == 'kumanda':
            self.kumanda_durum.setText(k.veri.kumanda_mesaj or 'Kumanda mesajı bekleniyor…')
        _ = rotali
        self._karar_tazele(gz)
        self.canli.tazele()
        self.serit_ekran.guncelle()
        self.kus.guncelle()


class CanliSerit(QtWidgets.QFrame):
    """Surus sayfasinin ustunde canli olcumler: hiz, kim suruyor, direksiyon, serit guveni, rota."""

    def __init__(self, k):
        super().__init__()
        self.k = k
        self.setObjectName('kart')
        T.golge(self)
        l = QtWidgets.QHBoxLayout(self)
        l.setContentsMargins(18, 12, 18, 12)
        l.setSpacing(22)
        self.alan = {}
        self._kolonlar = {}
        for ad, baslik, ipucu in (
                ('hiz', 'HIZ', 'Aracın hızı (simülatörden).'),
                ('hedef_hiz', 'HEDEF HIZ', 'yol_takip (/kontrol/durum) hedef hızı (m/s).'),
                ('mod', 'SÜRÜŞ', 'Seçili sürüş modu.'),
                ('konum', 'KONUM (WORLD)', 'Gazebo /base_pose_ground_truth konumu ve yönü.'),
                ('kaynak', 'KAYNAK (/kontrol/durum)', 'Direksiyon/kontrol komutunun aktif kaynağı.'),
                ('aci', 'DİREKSİYON', 'İstenen teker açısı (REP-103: + sola, − sağa).'),
                ('guven', 'ŞERİT GÜVENİ', 'Şerit algoritmasının emin olma puanı (0–1). Rota + Şerit modunda '
                                         'eşiğin altına düşerse şerit dikkate alınmaz.'),
                ('serit_ihlal', 'ŞERİT İHLALİ', 'GT şerit ihlali sayısı (/degerlendirme/serit_ihlal, yalnız CARLA sim).'),
                ('rota', 'ROTA (kalan_m)', 'Rotanın bitmesine kalan yol ve rotadan yana sapma.')):
            w = QtWidgets.QWidget()
            k_ = QtWidgets.QVBoxLayout(w)
            k_.setContentsMargins(0, 0, 0, 0)
            k_.setSpacing(2)
            b = T.etiket(baslik, 'ust_yazi')
            b.setToolTip(ipucu)
            k_.addWidget(b)
            d = T.etiket('—')
            d.setStyleSheet('font-size: 13pt; font-weight: 600;')
            d.setToolTip(ipucu)
            k_.addWidget(d)
            l.addWidget(w)
            self.alan[ad] = d
            self._kolonlar[ad] = w
        self._kolonlar['konum'].hide()
        l.addStretch(1)

    def sim_modu_uygula(self, gz):
        self._kolonlar['konum'].setVisible(gz)
        self._kolonlar['guven'].setEnabled(not gz)
        self._kolonlar['guven'].setToolTip(
            "şerit algısı yalnız CARLA'da: osm CARLA haritası, YOLO CARLA görüntüsüyle eğitildi" if gz else '')
        self._kolonlar['serit_ihlal'].setVisible(not gz)
        for ad in ('hedef_hiz', 'aci', 'rota', 'kaynak'):
            self._kolonlar[ad].setEnabled(True)

    def tazele(self):
        v = self.k.veri
        kopru = self.k.kopru_acik()
        A = self.alan
        if not kopru:
            for a in A.values():
                a.setText('—')
            return
        gz = self.k.sim_turu == 'gazebo'
        with v.lock:
            d = dict(v.surus) if v.taze('surus') else {}
            kd = dict(v.kontrol) if v.taze('kontrol') else {}
            sd = dict(v.serit_durum) if v.taze('serit_durum') else {}
            si = dict(v.serit_ihlal) if (v.taze('serit_ihlal', sn=5.0) or v.serit_ihlal) else {}
            hiz = v.gz_hiz if gz else v.hiz
            g_gz = v.gz_gt[-1] if v.gz_gt else None
        mod = self.k.aktif_surus_modu()
        A['hiz'].setText('%.1f km/sa' % (hiz * 3.6))
        A['mod'].setText(MOD_AD.get(mod, mod or '—'))
        if gz:
            A['konum'].setText('x %.1f, y %.1f m · %.0f°' % (g_gz[1], g_gz[2], math.degrees(g_gz[3])) if g_gz else '—')

        if kd:
            A['kaynak'].setText(kd.get('kaynak') or '—')
            hh = kd.get('hedef_hiz')
            A['hedef_hiz'].setText('%.2f m/s' % hh if isinstance(hh, (int, float)) else '—')
            adeg = kd.get('aci_deg')
            A['aci'].setText('%+.1f°' % adeg if isinstance(adeg, (int, float)) else '—')
            if kd.get('surus_kaynagi') in ('rota', 'hibrit') or mod in ('waypoint', 'hibrit'):
                if kd.get('bitti'):
                    A['rota'].setText('TAMAMLANDI')
                else:
                    A['rota'].setText('%.1f m · %+.2f m' % (
                        kd.get('kalan_m', 0.0), kd.get('yanal_hata_m', 0.0)))
            else:
                A['rota'].setText('—')
        else:
            A['hedef_hiz'].setText('—')
            A['rota'].setText('—')
            if gz:
                if mod == 'harici':
                    kaynak = 'test sürüşü' if self.k.moduller['gz_test'].s.calisiyor() else 'harici'
                elif mod == 'klavye':
                    kaynak = 'klavye'
                else:
                    kaynak = 'duruyor'
                A['kaynak'].setText(kaynak)
                A['aci'].setText('—')
            else:
                A['kaynak'].setText(d.get('kaynak') or '—')
                A['aci'].setText(
                    '%+.1f°' % (-d['aci']) if 'aci' in d and d.get('kaynak') not in ('duruyor', 'klavye', 'kumanda')
                    else '—')

        if gz:
            A['guven'].setText('—')
            A['guven'].setStyleSheet('font-size: 13pt; font-weight: 600; color: %s;' % T.R['soluk'])
            A['serit_ihlal'].setText('—')
            A['serit_ihlal'].setStyleSheet('font-size: 13pt; font-weight: 600; color: %s;' % T.R['soluk'])
        else:
            g = kd.get('serit_guven') if kd.get('serit_guven') is not None else sd.get('guven')
            A['guven'].setText('—' if g is None else '%.2f' % g)
            A['guven'].setStyleSheet('font-size: 13pt; font-weight: 600; color: %s;' % (
                T.R['yazi'] if g is None else T.R['yesil'] if g >= 0.4 else T.R['turuncu']))
            if si and 'sayi' in si:
                ihlal_sayi = int(si.get('sayi', 0))
                ihlal_aktif = bool(si.get('aktif', False))
                A['serit_ihlal'].setText('%d (AKTİF)' % ihlal_sayi if ihlal_aktif else '%d' % ihlal_sayi)
                A['serit_ihlal'].setStyleSheet('font-size: 13pt; font-weight: 600; color: %s;' % (
                    T.R['kirmizi'] if (ihlal_aktif or ihlal_sayi > 0) else T.R['yesil']))
            else:
                A['serit_ihlal'].setText('—')
                A['serit_ihlal'].setStyleSheet('font-size: 13pt; font-weight: 600; color: %s;' % T.R['soluk'])


# ====================================================================== 3. Konum & VSLAM
class KonumSayfasi(Sayfa):
    baslik = 'Konum ve Visual SLAM'
    alt = 'Araç nerede? Kameradan (VSLAM) ve teker + IMU + GPS\'ten (EKF) iki ayrı tahmin; gerçek konumla karşılaştırılır.'

    def __init__(self, k):
        super().__init__(k)
        sol, sl = sutun()
        kart = T.Kart('Visual SLAM (RTAB-Map)', aciklama='Yalnız ZED stereo kamerayla: gördüğü noktaları kareden kareye '
                      'izleyerek ne kadar ilerlediğini hesaplar ve bir harita çıkarır. GPS, teker, IMU kullanmaz.')
        self.vslam_karti = kart
        ayar = QtWidgets.QWidget()
        f = form()
        f.setContentsMargins(0, 4, 0, 0)
        ayar.setLayout(f)
        self.vslam_kutu = QtWidgets.QComboBox()
        self.vslam_kutu.setToolTip('Yeni harita: parkuru gezerek harita çıkar (arşive kaydedilir).\n'
                                   'Kayıtlı harita: o haritayı değiştirmeden "neredeyim?" diye sorar (yarış günü).')
        f.addRow('Ne yapsın?', self.vslam_kutu)
        kart.ekle(self.satir('vslam', ayar, kisa=False))
        self.gz_vslam_uyari = T.etiket(
            '⚠ Seçili dünya <b>flat.world</b>: düz zeminde görsel doku olmadığı için VSLAM özellik bulamaz. '
            'Gazebo\'da VSLAM yalnız <b>senaryo2.world</b>\'de anlamlıdır (açmak engellenmez).', sar=True)
        self.gz_vslam_uyari.setStyleSheet(
            'background: %s; color: %s; border-radius: 6px; padding: 6px 8px; font-size: 9pt;'
            % (T.R['sari_acik'], '#6b4a00'))
        self.gz_vslam_uyari.hide()
        kart.ekle(self.gz_vslam_uyari)
        kart.ekle(self.satir('rtabmap_viz'))
        sl.addWidget(kart)
        kart = T.Kart('Lokalizasyon (EKF)', aciklama='Bizim asıl lokalizasyon zincirimiz: teker + IMU ile ölü hesap, '
                      'üstüne RTK\'sız GPS ile kaba düzeltme.')
        self.ekf_karti = kart
        self.gz_ekf_ayar = QtWidgets.QWidget()
        ef = form()
        ef.setContentsMargins(0, 4, 0, 0)
        self.gz_ekf_ayar.setLayout(ef)
        self.gz_ekf_gps = QtWidgets.QCheckBox('GPS kullan (Dual-EKF)')
        self.gz_ekf_gps.setToolTip('Açık: teker + IMU + GPS (Dual-EKF). Kapalı: yalnız yerel EKF (teker + IMU).')
        self.gz_ekf_gps.toggled.connect(lambda v: k.ayar_yaz('gz_ekf_gps', v))
        ef.addRow('GPS', self.gz_ekf_gps)
        self.gz_ekf_realistic = QtWidgets.QCheckBox('Gerçekçi sensör hataları (sensor_model)')
        self.gz_ekf_realistic.setToolTip('Açık: jiroskop sapması, teker yarıçap farkı ve 2000 PPR enkoder hataları da eklenir (GPS hep NORTK).')
        self.gz_ekf_realistic.toggled.connect(lambda v: k.ayar_yaz('gz_ekf_realistic', v))
        ef.addRow('Sensör', self.gz_ekf_realistic)
        self.gz_ekf_schedule = QtWidgets.QComboBox()
        self.gz_ekf_schedule.setEditable(True)
        self.gz_ekf_schedule.addItems([
            '0:NORTK',
            '0:FIX',
            '0:NONE',
            '0:NORTK,35:NONE,50:NORTK',
            '0:FIX,35:NONE,50:FIX',
        ])
        self.gz_ekf_schedule.setToolTip(
            'GPS durum zaman tablosu: "sim_saniyesi:DURUM,..."\n'
            'NORTK: RTK yok (~0,8 m kayan, varsayılan) · FIX: RTK (~2 cm; aracımızda YOK, yalnız karşılaştırma) · FLOAT: ~0,3 m · SINGLE: ~1,5 m · NONE: kesinti')
        self.gz_ekf_schedule.editTextChanged.connect(
            lambda t: k.ayar_yaz('gz_ekf_gps_schedule', t.strip() or '0:NORTK'))
        ef.addRow('GPS durumu', self.gz_ekf_schedule)
        self.gz_ekf_seed = QtWidgets.QSpinBox()
        self.gz_ekf_seed.setRange(0, 9999)
        self.gz_ekf_seed.setToolTip('sensor_model rastgele tohumu (farklı tohum = farklı GPS kayma yönü).')
        self.gz_ekf_seed.valueChanged.connect(lambda v: k.ayar_yaz('gz_ekf_seed', v))
        ef.addRow('Tohum (seed)', self.gz_ekf_seed)
        self.gz_ekf_kal = QtWidgets.QCheckBox('Start kalibrasyonu (GPS ofsetini start\'ta ölç)')
        self.gz_ekf_kal.setToolTip('GPS açıkken anlamlı: dururken ham /gps/fix\'e göre kaymayı ölçer.')
        self.gz_ekf_kal.toggled.connect(lambda v: k.ayar_yaz('gz_ekf_kalibrasyon', v))
        ef.addRow('Kalibrasyon', self.gz_ekf_kal)
        kart.ekle(self.satir('lokalizasyon', self.gz_ekf_ayar, kisa=False))
        u = T.etiket('EKF start\'ta <b>dururken</b> ~12 s jiroskop sapması + GPS datum ister (Dur modunda bekle, sonra sür). '
                     'Yön için araç 15 m kadar düz gitmeli.', sar=True)
        u.setStyleSheet('background: %s; color: %s; border-radius: 6px; padding: 6px 8px; font-size: 9pt;'
                        % (T.R['sari_acik'], '#6b4a00'))
        kart.ekle(u)
        sl.addWidget(kart)
        kart = T.Kart('Ne kadar doğru?', aciklama='Tahmin ile simülatörün bildiği gerçek konum arasındaki mesafe '
                      '(şu an). Yarışmada tolerans ±1 m.')
        self.dogruluk_karti = kart
        self.carla_dogruluk_w = QtWidgets.QWidget()
        g = QtWidgets.QGridLayout(self.carla_dogruluk_w)
        g.setContentsMargins(0, 0, 0, 0)
        g.setVerticalSpacing(6)
        self.hata = {}
        for i, (ad, baslik, renk) in enumerate((('vslam', 'VSLAM', '#2563eb'), ('ekf', 'EKF', '#d4620a'))):
            g.addWidget(T.etiket('<span style="color:%s">▬</span>  %s' % (renk, baslik)), i, 0)
            d = T.etiket('—')
            d.setStyleSheet('font-size: 13pt; font-weight: 600;')
            g.addWidget(d, i, 1, Qt.AlignRight)
            self.hata[ad] = d
        kart.ekle(self.carla_dogruluk_w)
        self.gz_dogruluk_w = QtWidgets.QWidget()
        gg = QtWidgets.QGridLayout(self.gz_dogruluk_w)
        gg.setContentsMargins(0, 0, 0, 0)
        gg.setVerticalSpacing(6)
        self.gz_hata = {}
        for i, (ad, baslik, renk, ipucu) in enumerate((
                ('vslam', 'VSLAM (stereo VO)', '#7c3aed',
                 'İlk GT poza (world) hizalı canlı VSLAM hatası.'),
                ('yerel', 'Yerel EKF (teker+IMU)', '#2563eb',
                 'İlk eşleşen poza (odom_eval relative) hizalı canlı hata.'),
                ('global_hizali', 'Global EKF (hizalanmış)', '#d4620a',
                 'GPS datumu sonrası 2D rijit (Kabsch) hizalamalı canlı hata.'),
                ('global_ham', 'Global EKF (ham)', '#9a6700',
                 'Başlangıca göre hizalanmamış hata; GPS\'in sabit kayması hizalamada gizlenir.'))):
            lbl = T.etiket('<span style="color:%s">▬</span>  %s' % (renk, baslik))
            lbl.setToolTip(ipucu)
            gg.addWidget(lbl, i, 0)
            d = T.etiket('—')
            d.setStyleSheet('font-size: 12pt; font-weight: 600;')
            d.setToolTip(ipucu)
            gg.addWidget(d, i, 1, Qt.AlignRight)
            self.gz_hata[ad] = d
        kart.ekle(self.gz_dogruluk_w)
        sl.addWidget(kart)
        sl.addStretch(1)
        self.govde.addWidget(kaydirilir(sol, 450))

        sag = QtWidgets.QSplitter(Qt.Horizontal)
        sag.setChildrenCollapsible(False)
        self.vslam_ekran = VslamEkrani(k.veri)
        self.kus = KusbakisiEkrani(k.veri)
        self.vslam_ekran_kutu = EkranKutusu('VSLAM · ZED sol kamera', self.vslam_ekran,
                                            'Yeşil noktalar: önceki karede de bulunup eşleşen noktalar (konumu bunlar belirler). '
                                            'Sarı: eşleşmeyenler. Eşleşen nokta çok azalırsa VSLAM "KAYIP" olur.')
        sag.addWidget(self.vslam_ekran_kutu)
        kb = EkranKutusu('Kuşbakışı', self.kus,
                         'Yeşil: gerçek yol · mavi: VSLAM (CARLA) / Yerel EKF (Gazebo) · '
                         'turuncu: EKF (CARLA) / Global EKF (Gazebo) · mor: rota (CARLA) / VSLAM (Gazebo).')
        kb.sag.addWidget(T.dugme('İzleri sil', tik=self.kus.sifirla))
        sag.addWidget(kb)
        sag.setSizes([560, 560])
        self.govde.addWidget(sag, 1)
        self.haritalari_doldur()

    def haritalari_doldur(self):
        onceki = self.vslam_kutu.currentData()
        self.vslam_kutu.blockSignals(True)
        self.vslam_kutu.clear()
        self.vslam_kutu.addItem('Yeni harita çıkar', None)
        for h in M.haritalar():
            mb = os.path.getsize(h) / 1e6
            self.vslam_kutu.addItem('Kayıtlı haritada konum bul: %s (%.0f MB)' % (os.path.basename(h), mb), h)
        i = self.vslam_kutu.findData(onceki)
        self.vslam_kutu.setCurrentIndex(max(0, i))
        self.vslam_kutu.blockSignals(False)

    def ayarlari_yukle(self):
        a = self.k._ayar
        for kutu, anahtar, varsayilan in (
                (self.gz_ekf_gps, 'gz_ekf_gps', True),
                (self.gz_ekf_realistic, 'gz_ekf_realistic', True),
                (self.gz_ekf_kal, 'gz_ekf_kalibrasyon', False)):
            kutu.blockSignals(True)
            kutu.setChecked(bool(a.get(anahtar, varsayilan)))
            kutu.blockSignals(False)
        self.gz_ekf_schedule.blockSignals(True)
        self.gz_ekf_schedule.setCurrentText(str(a.get('gz_ekf_gps_schedule', '0:NORTK')))
        self.gz_ekf_schedule.blockSignals(False)
        self.gz_ekf_seed.blockSignals(True)
        self.gz_ekf_seed.setValue(int(a.get('gz_ekf_seed', 1)))
        self.gz_ekf_seed.blockSignals(False)

    def sim_modu_uygula(self, gz):
        for w in (self.vslam_karti, self.vslam_ekran_kutu):
            w.setEnabled(True)
            w.setToolTip('')
        self.gz_vslam_uyari.setVisible(gz and self.k._ayar.get('gz_dunya', 'senaryo2.world') == 'flat.world')
        self.ekf_karti.setEnabled(True)
        self.ekf_karti.setToolTip('')
        self.dogruluk_karti.setEnabled(True)
        self.dogruluk_karti.setToolTip('')
        self.gz_ekf_ayar.setVisible(gz)
        self.carla_dogruluk_w.setVisible(not gz)
        self.gz_dogruluk_w.setVisible(gz)

    @staticmethod
    def _hata_renk(h):
        return (T.R['soluk'] if h is None else T.R['yesil'] if h < 0.5
                else T.R['sari'] if h < 1.0 else T.R['kirmizi'])

    def tazele(self):
        super().tazele()
        v = self.k.veri
        if self.k.sim_turu == 'gazebo':
            self.vslam_kutu.setEnabled(self.k.moduller['vslam'].durum()[0] == 'kapali')
            self.gz_vslam_uyari.setVisible(self.k._ayar.get('gz_dunya', 'senaryo2.world') == 'flat.world')
            lok_d = self.k.moduller['lokalizasyon'].durum()[0]
            ayar_acik = lok_d in ('kapali', 'hata')
            gps = self.gz_ekf_gps.isChecked()
            real = self.gz_ekf_realistic.isChecked()
            self.gz_ekf_gps.setEnabled(ayar_acik)
            self.gz_ekf_realistic.setEnabled(ayar_acik)
            self.gz_ekf_schedule.setEnabled(ayar_acik and gps)
            self.gz_ekf_seed.setEnabled(ayar_acik and (real or gps))
            self.gz_ekf_kal.setEnabled(ayar_acik and gps)
            with v.lock:
                vslam_taze = v.taze('vslam')
                h_vslam = v.vslam.hata if vslam_taze else None
                yerel_taze = v.taze('gz_ekf_yerel')
                glob_taze = v.taze('gz_ekf_global')
                h_yerel = v.gz_ekf_yerel.hata if yerel_taze else None
                h_glob = v.gz_ekf_global.hata if (glob_taze and v.gz_ekf_global_hizali) else None
                h_ham = v.gz_ekf_global_ham_hata if glob_taze else None
                hizali = v.gz_ekf_global_hizali
            dvs = self.gz_hata['vslam']
            dvs.setText('—  (kapalı)' if h_vslam is None else '%.2f m' % h_vslam)
            dvs.setStyleSheet('font-size: 12pt; font-weight: 600; color: %s;' % self._hata_renk(h_vslam))
            dy = self.gz_hata['yerel']
            dy.setText('—  (kapalı)' if h_yerel is None else '%.2f m' % h_yerel)
            dy.setStyleSheet('font-size: 12pt; font-weight: 600; color: %s;' % self._hata_renk(h_yerel))
            dg = self.gz_hata['global_hizali']
            if not glob_taze:
                dg.setText('—  (kapalı)')
            elif not hizali or h_glob is None:
                dg.setText('datum bekleniyor')
            else:
                dg.setText('%.2f m' % h_glob)
            dg.setStyleSheet('font-size: 12pt; font-weight: 600; color: %s;' % self._hata_renk(h_glob))
            dh = self.gz_hata['global_ham']
            dh.setText('—' if h_ham is None else '%.2f m' % h_ham)
            dh.setStyleSheet('font-size: 12pt; font-weight: 600; color: %s;' % self._hata_renk(h_ham))
            self.vslam_ekran.guncelle()
            self.kus.guncelle()
            return
        self.vslam_kutu.setEnabled(self.k.moduller['vslam'].durum()[0] == 'kapali')
        with v.lock:
            h_vslam = v.vslam.hata if v.taze('vslam') else None
            h_ekf = v.ekf.hata if v.taze('ekf') else None
        for ad, h in (('vslam', h_vslam), ('ekf', h_ekf)):
            d = self.hata[ad]
            d.setText('—  (kapalı)' if h is None else '%.2f m' % h)
            d.setStyleSheet('font-size: 13pt; font-weight: 600; color: %s;' % self._hata_renk(h))
        self.vslam_ekran.guncelle()
        self.kus.guncelle()


# ====================================================================== 5. Kayitlar
class KayitSayfasi(Sayfa):
    baslik = 'Kayıtlar'
    alt = 'Bir sürüşü saklayıp sonra aynısıyla tekrar çalışmak için iki tür kayıt var.'

    def __init__(self, k):
        super().__init__(k)
        sol, sl = sutun()
        kart = T.Kart('Sensör kaydı (rosbag)', aciklama='Sensör ve konum konuları. Sonra algoritmayı simülatörsüz, '
                      'aynı veriyle tekrar çalıştırırsın. Arşive (~/Desktop/Dematal-YZT-arsiv) yazılır, git\'e girmez.')
        self.rosbag_karti = kart
        self.gz_kayit_zed = QtWidgets.QCheckBox(
            'ZED stereo kameraları da kaydet (/zed2/stereo/left|right/image_raw ve camera_info)')
        self.gz_kayit_zed.setToolTip('Kapalıyken yalnız sensör ve konum konuları kaydedilir (küçük dosya). '
                                     'Açıkken ZED stereo görüntüler de eklenir.')
        self.gz_kayit_zed.toggled.connect(lambda v: k.ayar_yaz('gz_kayit_zed', v))
        kart.ekle(self.satir('kayit', self.gz_kayit_zed, kisa=False))
        self.bag_liste = self._tablo(['Kayıt', 'Boyut', 'Tarih'])
        kart.ekle(self.bag_liste)
        d = QtWidgets.QHBoxLayout()
        d.addWidget(T.dugme('Klasörü aç', tik=lambda: ac(
            M.ARSIV_GAZEBO if self.k.sim_turu == 'gazebo' else M.ARSIV_VSLAM)))
        d.addWidget(T.dugme('Listeyi yenile', tik=self.listeleri_doldur))
        d.addStretch(1)
        kart.ekle(d)
        sl.addWidget(kart)
        sl.addStretch(1)
        self.govde.addWidget(kaydirilir(sol), 1)

        sag, sr = sutun()
        kart = T.Kart('Simülatör kaydı (CARLA kaydedici)', aciklama='Dünyadaki her nesnenin hareketi (araç, engeller). '
                      'Sensör verisi içermez; küçüktür. Simülatörde aynı sürüşü tekrar oynatıp izlemek için.')
        self.carla_kayit_karti = kart
        self.carla_durum = T.etiket('', 'aciklama', True)
        kart.ekle(self.carla_durum)
        self.carla_dugme = T.dugme('●  Kaydı başlat', 'birincil', tik=k.carla_kayit)
        kart.ekle(self.carla_dugme)
        self.carla_liste = self._tablo(['Kayıt', 'Boyut', 'Tarih'])
        kart.ekle(self.carla_liste)
        d = QtWidgets.QHBoxLayout()
        self.oynat = T.dugme('▶  Seçiliyi oynat', ipucu='Simülatörde tekrar oynatır. Araç (köprü) kapalı olmalı.',
                             tik=self._oynat)
        d.addWidget(self.oynat)
        d.addWidget(T.dugme('Klasörü aç', tik=lambda: ac(KAYITLAR)))
        d.addStretch(1)
        kart.ekle(d)
        sr.addWidget(kart)
        sr.addStretch(1)
        self.govde.addWidget(kaydirilir(sag), 1)
        self.listeleri_doldur()

    @staticmethod
    def _tablo(basliklar):
        t = QtWidgets.QTreeWidget()
        t.setHeaderLabels(basliklar)
        t.setRootIsDecorated(False)
        t.setAlternatingRowColors(True)
        t.setMinimumHeight(220)
        t.header().setSectionResizeMode(0, QtWidgets.QHeaderView.Stretch)
        t.header().setStretchLastSection(False)
        return t

    def ayarlari_yukle(self):
        self.gz_kayit_zed.blockSignals(True)
        self.gz_kayit_zed.setChecked(bool(self.k._ayar.get('gz_kayit_zed', False)))
        self.gz_kayit_zed.blockSignals(False)

    def listeleri_doldur(self):
        def doldur(t, yollar, boyut):
            t.clear()
            for y in sorted(yollar, key=os.path.getmtime, reverse=True):
                it = QtWidgets.QTreeWidgetItem([os.path.basename(y), '%.0f MB' % (boyut(y) / 1e6) if boyut(y) > 1e6
                                                else '%.0f kB' % (boyut(y) / 1e3),
                                                time.strftime('%d.%m %H:%M', time.localtime(os.path.getmtime(y)))])
                it.setData(0, Qt.UserRole, y)
                t.addTopLevelItem(it)
            if not yollar:
                it = QtWidgets.QTreeWidgetItem(['(henüz kayıt yok)', '', ''])
                it.setDisabled(True)
                t.addTopLevelItem(it)
        arsiv = M.ARSIV_GAZEBO if self.k.sim_turu == 'gazebo' else M.ARSIV_VSLAM
        doldur(self.bag_liste, [p for p in glob.glob(os.path.join(arsiv, 'kayit_*')) if os.path.isdir(p)],
               M.klasor_boyutu)
        doldur(self.carla_liste, glob.glob(os.path.join(KAYITLAR, '*.log')), os.path.getsize)

    def _oynat(self):
        it = self.carla_liste.currentItem()
        y = it.data(0, Qt.UserRole) if it else None
        if not y:
            self.k.durum_mesaji('Önce listeden bir CARLA kaydı seç.')
            return
        self.k.carla_oynat(y)

    def sim_modu_uygula(self, gz):
        self.rosbag_karti.setEnabled(True)
        self.rosbag_karti.setToolTip('')
        self.gz_kayit_zed.setVisible(gz)
        self.carla_kayit_karti.setEnabled(not gz)
        self.carla_kayit_karti.setToolTip(
            'yalnız CARLA: CARLA sunucusunun kendi .log dünya kaydını kullanır.' if gz else '')
        self.listeleri_doldur()

    def tazele(self):
        super().tazele()
        k = self.k
        if k.sim_turu == 'gazebo':
            self.gz_kayit_zed.setEnabled(k.moduller['kayit'].durum()[0] in ('kapali', 'hata'))
            self.carla_durum.setText('Yalnız CARLA: CARLA sunucusunun kendi .log dünya kaydını kullanır.')
            return
        k = self.k
        if k.carla_kayit_yolu:
            self.carla_durum.setText('<b style="color:%s">● Kaydediliyor:</b> %s' % (
                T.R['kirmizi'], os.path.basename(k.carla_kayit_yolu)))
            self.carla_dugme.setText('■  Kaydı durdur')
            self.carla_dugme.setEnabled(True)
        else:
            self.carla_dugme.setText('●  Kaydı başlat')
            hazir = k.c.bagli or (k.moduller['sim'].durum()[0] == 'calisiyor' and not k.kopru_acik())
            self.carla_dugme.setEnabled(hazir)
            self.carla_durum.setText('Simülatöre bağlı.' if k.c.bagli else
                                     'Simülatör açık olmalı. Araç açıkken yeni bağlantı kurulmaz: kaydı aracı '
                                     'açmadan önce başlat ya da "Hepsini sırayla aç" kullan (bağlantıyı korur).'
                                     if k.kopru_acik() else 'Simülatör kapalı.')
        self.oynat.setEnabled(not k.kopru_acik() and (k.c.bagli or k.moduller['sim'].durum()[0] == 'calisiyor'))


def ac(yol):
    os.makedirs(yol, exist_ok=True)
    subprocess.Popen(['xdg-open', yol], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


# ====================================================================== 6. Sistem
class SistemSayfasi(Sayfa):
    baslik = 'Sistem'
    alt = 'Bütün parçalar, ek pencereler ve kokpitin yaptığı her şeyin günlüğü. Sorun çıkınca buraya bak.'

    def __init__(self, k):
        super().__init__(k)
        sol, sl = sutun()
        kart = T.Kart('Parçalar', aciklama='Kokpitin başlattığı her parça ayrı bir programdır (ROS düğümü). '
                      'Anahtarla aç/kapat; "Günlük" o programın çıktısını gösterir.')
        self.parca_satirlari = {}
        for m in k.moduller.values():
            if isinstance(m, M.Bee1Ek) or m.ad == 'rviz':
                continue
            w = QtWidgets.QWidget()
            sat = QtWidgets.QHBoxLayout(w)
            sat.setContentsMargins(0, 0, 0, 0)
            s = self.satir(m.ad)
            sat.addWidget(s, 1)
            sat.addWidget(T.dugme('Günlük', ipucu='Bu parçanın son çıktısı', tik=lambda _c, m=m: self.gunluk_goster(m)),
                          0, Qt.AlignTop)
            kart.ekle(w)
            ay = T.ayrac()
            kart.ekle(ay)
            self.parca_satirlari[m.ad] = (w, ay)
        sl.addWidget(kart)
        kart = T.Kart('Beemobs Bee1 ekleri', aciklama='Arkadaşın panelindeki iki ek zincir. Bu bilgisayarda '
                      '(ROS 2 Humble) henüz çalışmıyor; gerekirse uyarlanır.')
        self.bee_karti = kart
        for ad in ('engel', 'can'):
            kart.ekle(self.satir(ad))
        sl.addWidget(kart)
        sl.addStretch(1)
        self.govde.addWidget(kaydirilir(sol, 470))

        sag = QtWidgets.QVBoxLayout()
        sag.setSpacing(14)
        kart = T.Kart('RViz (ROS\'un 3B görüntüleyicisi)', aciklama='TF ağacı, konular, nokta bulutları. '
                      'Kokpitin içine yerleştirilir; "Ayrı pencere" ile dışarı alabilirsin.')
        self.rviz_satir = self.satir('rviz', kisa=False)
        kart.ekle(self.rviz_satir)
        self.rviz_yer = QtWidgets.QStackedWidget()
        self.rviz_yer.addWidget(T.BosDurum('RViz kapalı', 'Yukarıdaki anahtarla aç. Açılınca burada görünür.'))
        self.rviz_yer.setMinimumHeight(320)
        kart.ekle(self.rviz_yer)
        self.rviz_kart = kart
        sag.addWidget(kart, 3)
        kart = T.Kart('Kokpit günlüğü', aciklama='Kokpitin yaptığı her şey ve çalıştırdığı komutlar. Aynısını '
                      'terminalden de yapabilirsin. Parça günlükleri: carla/veri/loglar/kokpit_*.log')
        self.gunluk_kutu = QtWidgets.QPlainTextEdit()
        self.gunluk_kutu.setObjectName('gunluk')
        self.gunluk_kutu.setReadOnly(True)
        self.gunluk_kutu.setMaximumBlockCount(2000)
        kart.ekle(self.gunluk_kutu)
        kart.ekle(T.dugme('Günlük klasörünü aç', tik=lambda: ac(M.LOG_DIR)))
        sag.addWidget(kart, 2)
        self.govde.addLayout(sag, 1)
        self.rviz_kap = None
        self._rviz_deneme = 0

    def gunluk_goster(self, m):
        d = QtWidgets.QDialog(self)
        d.setWindowTitle('Günlük · ' + m.baslik)
        d.resize(900, 560)
        l = QtWidgets.QVBoxLayout(d)
        yol_yazi = m.s.log_yolu or 'Bu oturumda henüz açılmadı.'
        if getattr(m, 'goals_s', None) and m.goals_s.log_yolu:
            yol_yazi += '\n' + m.goals_s.log_yolu
        l.addWidget(T.etiket(yol_yazi, 'aciklama', True))
        t = QtWidgets.QPlainTextEdit()
        t.setObjectName('gunluk')
        t.setReadOnly(True)
        metin = m.s.log_sonu(400) or '(boş)'
        if getattr(m, 'goals_s', None) and m.goals_s.log_yolu:
            metin += '\n\n=== geojson_goals ===\n' + (m.goals_s.log_sonu(200) or '(boş)')
        t.setPlainText(metin)
        t.moveCursor(QtGui.QTextCursor.End)
        l.addWidget(t)
        d.show()

    # --- RViz gomme (arkadasin panelindeki yontem: X11 penceresini Qt'ye al)
    def rviz_basladi(self):
        self._rviz_eski = set(self._rviz_pencereleri())
        self._rviz_deneme = 0
        QtCore.QTimer.singleShot(1500, self._rviz_gom)

    @staticmethod
    def _rviz_pencereleri():
        try:
            out = subprocess.run(['xwininfo', '-root', '-tree'], capture_output=True, text=True, timeout=3).stdout
        except Exception:
            return []
        ids = []
        for s in out.splitlines():
            s = s.strip()
            if ' - RViz"' in s or s.split('"')[1:2] == ['RViz']:
                ids.append(int(s.split()[0], 16))
        return ids

    def _rviz_gom(self):
        if not self.k.moduller['rviz'].s.calisiyor():
            return
        yeni = [w for w in self._rviz_pencereleri() if w not in self._rviz_eski]
        if not yeni:
            self._rviz_deneme += 1
            if self._rviz_deneme < 40:
                QtCore.QTimer.singleShot(500, self._rviz_gom)
            else:
                self.k.gunluk('RViz kokpite yerleştirilemedi; ayrı pencerede açık.')
            return
        self._rviz_kaldir()
        pen = QtGui.QWindow.fromWinId(yeni[0])
        self.rviz_kap = QtWidgets.QWidget.createWindowContainer(pen, self)
        self.rviz_yer.addWidget(self.rviz_kap)
        self.rviz_yer.setCurrentWidget(self.rviz_kap)
        self.k.gunluk('RViz kokpitin içine yerleştirildi (Sistem sayfası).')

    def _rviz_kaldir(self):
        if self.rviz_kap is not None:
            self.rviz_yer.removeWidget(self.rviz_kap)
            self.rviz_kap.setParent(None)
            self.rviz_kap.deleteLater()
            self.rviz_kap = None
        self.rviz_yer.setCurrentIndex(0)

    def sim_modu_uygula(self, gz):
        carla_ozel = {
            'serit': "şerit algısı yalnız CARLA'da: osm CARLA haritası, YOLO CARLA görüntüsüyle eğitildi",
        }
        for ad, (w, ay) in self.parca_satirlari.items():
            if ad in ('gz_sim', 'gz_test'):
                w.setVisible(gz)
                ay.setVisible(gz)
            elif ad in ('sim', 'kopru'):
                w.setVisible(not gz)
                ay.setVisible(not gz)
            elif ad in carla_ozel:
                w.setEnabled(not gz)
                w.setToolTip(carla_ozel[ad] if gz else '')
        self.bee_karti.setEnabled(not gz)
        self.bee_karti.setToolTip('yalnız CARLA: Bee1 ek zincirleri CARLA köprüsü içindir.' if gz else '')

    def tazele(self):
        super().tazele()
        if self.rviz_kap is not None and not self.k.moduller['rviz'].s.calisiyor():
            self._rviz_kaldir()


# ====================================================================== 7. Yardim
YARDIM = """
<h2>Kokpit nedir?</h2>
<p>CARLA ve Gazebo simülatörlerinde aracımızı çalıştırmak, sürmek ve verileri izlemek için tek pencere. Terminal
komutu yazmadan her parçayı ayrı ayrı açıp kapatırsın; ne çalıştığını ışıklar gösterir. Üstten "Hangi simülatör?"
seçimiyle CARLA veya Gazebo seçilir (çalışan sim varken seçim kilitlidir).</p>

<h2>En hızlı başlangıç</h2>
<ol>
<li><b>CARLA:</b> <b>Başlarken</b> sayfasında <b>Hepsini sırayla aç</b> (30–60 s) → <b>Sürüş</b>'te <b>Rota + Şerit</b> → <b>Konum ve VSLAM</b>.</li>
<li><b>Gazebo:</b> <b>Başlarken</b>'de Gazebo seç, dünya (<code>senaryo2.world</code> / <code>flat.world</code>)
ve <b>TF'i lokalizasyon yayınlasın</b> (EKF kullanacaksan açık) ayarlarıyla simülatörü aç →
<b>Konum ve VSLAM</b>'de <b>Lokalizasyon (EKF)</b>'i araç <b>Dur</b> modundayken aç ve ~12 s bekle
(<code>senaryo2.world</code>'de <b>Visual SLAM (RTAB-Map)</b>'i de açabilirsin) →
<b>Sürüş</b>'te <b>Klavye</b> veya <b>Test sürüşü (drive_pattern)</b> ile sür; kuşbakışında VSLAM ve yerel/global EKF
hatasını (hizalanmış ve ham) izle, <b>Kayıtlar</b>'da rosbag al.</li>
</ol>
<p><b>Gazebo TF notu:</b> "TF'i lokalizasyon yayınlasın" açıkken EKF kapalıysa TF ağacında
<code>odom → base_link</code> olmaz (RViz'de Fixed Frame hatası verebilir). Simülatör dışarıdan
(terminalden) başlatılmışsa kokpit başlangıçta <b>Harici</b> moda geçer ve <code>/cart</code>'a komut basmaz.</p>

<h2>Işıklar</h2>
<p><b style="color:#1a7f37">● Çalışıyor</b>: program açık <i>ve veri üretiyor</i>.
<b style="color:#9a6700">● Açılıyor</b>: başladı, veri bekliyor.
<b style="color:#cf222e">● Hata</b>: program durdu; Sistem sayfasında "Günlük"e bak.
<b style="color:#2563eb">● Dışarıda açık</b>: terminalden başlatılmış; kokpit kapatamaz.</p>

<h2>Sürüş modları</h2>
<table cellpadding="5">
<tr><td><b>Dur</b></td><td>Araç fren yapar.</td></tr>
<tr><td><b>Klavye</b></td><td>W gaz, S fren, A/D direksiyon, R vites, boşluk el freni.</td></tr>
<tr><td><b>Oyun kumandası</b></td><td>Beemobs kumandası (USB). Yoksa uyarı verir, araç durur.</td></tr>
<tr><td><b>Rota takibi</b></td><td>Araç haritadaki görev noktalarını izler (<code>mergen_planlama</code> + <code>mergen_kontrol</code> Pure Pursuit).
Her iki simde de <code>/odometry/global</code> (EKF) konumunu kullanır — gerçek araçla aynı.</td></tr>
<tr><td><b>Şerit takibi</b></td><td>Görüntü işleme (osm/yolo/cv) <code>/serit/durum</code> yayınlar; <code>yol_takip</code> sürer.
Yalnız CARLA'da çalışır; rota bilmez, kavşakta yönünü seçemez.</td></tr>
<tr><td><b>Rota + Şerit</b></td><td>Rota nereye gidileceğini, şerit şeridin ortasında kalmayı söyler. Şerit emin
değilse ya da rotadan çok ayrışırsa (kavşak) yalnız rota sürer. "Şerit payı" ikisinin oranıdır (yalnız CARLA).</td></tr>
<tr><td><b>Harici</b></td><td>Planlama + kontrol kapatılır; başka bir program sürer (CARLA <code>/arac/komut</code>, Gazebo <code>/cart</code>).</td></tr>
</table>

<h2>Sözlük</h2>
<table cellpadding="5">
<tr><td><b>Köprü</b></td><td>CARLA ile ROS arasında çevirmen: sensör verisini ROS konularına, sürüş komutlarını
araca taşır. Arayüzde "Araç".</td></tr>
<tr><td><b>ROS 2</b></td><td>Robot programlarının birbirine mesaj gönderdiği altyapı. Her parça bir "düğüm".</td></tr>
<tr><td><b>Visual SLAM</b></td><td>Kameradan hem konum hem harita çıkarmak. Biz RTAB-Map kullanıyoruz.</td></tr>
<tr><td><b>EKF</b></td><td>Genişletilmiş Kalman filtresi: teker, IMU ve GPS'i birleştirip tek konum tahmini yapar.</td></tr>
<tr><td><b>Rota</b></td><td>GEOJSON dosyasındaki görev noktaları (yarışmada verilen).</td></tr>
<tr><td><b>Senaryo</b></td><td>Başlangıç noktası + engeller + hava. Senaryo sayfasında düzenlenir.</td></tr>
<tr><td><b>rosbag</b></td><td>ROS mesajlarının kaydı; sonra aynen tekrar oynatılır.</td></tr>
</table>

<h2>Sorun çözme</h2>
<ul>
<li><b>Simülatör açılmıyor / hemen kapanıyor:</b> terminalde <code>nvidia-smi</code>. "Driver/library version
mismatch" yazıyorsa bilgisayarı yeniden başlat (Ubuntu sürücüyü arka planda güncellemiş).</li>
<li><b>Simülatör çöktü:</b> Her şeyi kapat, simülatörü yeniden aç. Uzun koşularda CARLA bazen çöker.</li>
<li><b>Araç açılmıyor:</b> simülatör "Çalışıyor" olmadan açılmaz (harita yüklenirken bağlanmak CARLA'yı çökertir).</li>
<li><b>Şerit takibinde araç duruyor:</b> ya şerit algılama veri göndermiyor (Sürüş sayfasında ışığına bak) ya da
araç başlangıçta bariyere girdi (osm algoritması ilk metrelerde direksiyonu sert kırabiliyor). "Aracı başlangıca al",
sonra <b>Rota + Şerit</b> ile başla.</li>
<li><b>VSLAM "KAYIP":</b> yeterli nokta eşleşmedi (çok hızlı dönüş, boş duvar). Yavaşla; haritalama modunda
bilinen bir yere dönünce kendini bulur.</li>
<li><b>Konular görünmüyor:</b> terminalde <code>ros2 daemon stop; ros2 daemon start</code>.</li>
</ul>
<p style="color:#57606a">Ayrıntı: kokpit/README.md, carla/README.md, docs/ogrenme/vslam-plan.md, docs/ogrenme/harita/.</p>
"""


class YardimSayfasi(Sayfa):
    baslik = 'Yardım'
    alt = 'Kokpitin nasıl kullanılacağı, terimler ve sık karşılaşılan sorunlar.'

    def __init__(self, k):
        super().__init__(k)
        t = QtWidgets.QTextBrowser()
        t.setHtml(YARDIM)
        t.setOpenExternalLinks(True)
        t.setStyleSheet('QTextBrowser { background: white; border: 1px solid %s; border-radius: 10px; padding: 18px; '
                        'font-size: 10.5pt; }' % T.R['cizgi'])
        self.govde.addWidget(t)
