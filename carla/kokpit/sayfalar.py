"""Kokpit sayfalari: Baslarken, Surus, Konum & VSLAM, Kayitlar, Sistem, Yardim (+ ortak bilesenler).

Her sayfa tazele() ile 10 Hz guncellenir (yalniz gorunen sayfa). Bir modul (ornegin Serit algilama)
birden fazla sayfada satir olarak gorunebilir; hepsi ayni modulu gosterir.
"""
import glob
import json
import os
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
     'Konumu simülatörden hatasız alır; kamera ve şerit kullanmaz. Rota, aracın şu anki yerinden başlar.', ()),
    ('serit', 'Şerit takibi', 'Kamera şeridi görür, görüntü işlemeyle sürer.',
     'Arkadaşın görüntü işleme algoritması (osm) ön kamerada şeridi bulur, direksiyonu o önerir.\n'
     'Rota bilmez: kavşakta hangi yöne döneceğini seçemez. Başlangıçta direksiyonu sert kırıp bariyere\n'
     'girebiliyor (denemelerde ~her iki koşudan biri); o zaman "Aracı başlangıca al". "Şerit algılama" açılır.',
     ('serit',)),
    ('hibrit', 'Rota + Şerit', 'Rota yön verir, şerit ince ayar yapar.',
     'İkisi birlikte: direksiyon = şerit payı × şerit önerisi + (1 − pay) × rota önerisi; hız rotadan.\n'
     'Şerit emin değilse (güven düşük), susarsa ya da rotadan çok ayrışırsa (kavşak) yalnız rota sürer.\n'
     '"Şerit algılama" açılır.', ('serit',)),
    ('harici', 'Harici', 'Başka bir yazılım sürer.',
     'Köprü araca komut göndermez; aracı başka bir ROS düğümü (ör. CAN emülatörü, kendi kontrolcün) sürer.', ()),
]
MOD_AD = {m[0]: m[1] for m in SURUS_MODLARI}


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
            self.k.ac(self.m)
        else:
            self.k.kapat(self.m)
        self.tazele()

    def tazele(self):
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
        # ---- 1 simulator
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
        g = QtWidgets.QGridLayout()
        g.setVerticalSpacing(8)
        for i, m in enumerate(k.moduller.values()):
            if isinstance(m, M.Bee1Ek):
                continue
            g.addWidget(T.etiket(m.baslik), i, 0)
            h = T.Hap()
            g.addWidget(h, i, 1, Qt.AlignRight)
            self.ozet[m.ad] = h
        kart.ekle(g)
        kart.ekle(T.dugme('Hepsini Sistem sayfasında yönet →', 'baglanti', tik=lambda: k.sayfa_ac('sistem')))
        sr.addWidget(kart)
        kart = T.Kart('İlk kez mi kullanıyorsun?')
        kart.ekle(T.etiket('1) "Hepsini sırayla aç"a bas ve sarı ışıkların yeşile dönmesini bekle.<br>'
                           '2) "Sürüş" sayfasında <b>Rota + Şerit</b>\'i seç: araç parkuru kendi gider.<br>'
                           '3) "Konum & VSLAM" sayfasında Visual SLAM\'i aç: kameranın gördüğü noktaları ve '
                           'tahmin ettiği yolu izle.<br><br>Her şeyin yanında <b>i</b> düğmesi var: üstüne gel, '
                           'ne olduğunu anlatır. Ayrıntılı anlatım: <b>Yardım</b> sayfası.', 'aciklama', True))
        sr.addWidget(kart)
        sr.addStretch(1)
        self.govde.addWidget(kaydirilir(sag), 2)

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
        for kutu, deger in ((self.hava, s.get('hava')), (self.kalite, a['kalite']), (self.sensor, a['sensorler'])):
            kutu.blockSignals(True)
            kutu.setCurrentIndex(max(0, kutu.findData(deger)))
            kutu.blockSignals(False)
        self.ekransiz.sessiz_ayarla(a['ekransiz'])
        self.host.setText(a['host'])
        self.port.blockSignals(True)
        self.port.setValue(a['port'])
        self.port.blockSignals(False)
        self.rviz_oto.setChecked(a['rviz_otomatik'])

    def tazele(self):
        super().tazele()
        k = self.k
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
        for ad, h in self.ozet.items():
            h.ayarla(k.moduller[ad].durum()[0])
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
            mk.setToolTip('<b>%s</b><br>%s' % (baslik, uzun.replace('\n', '<br>')))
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
        sl.addWidget(kart)
        self._takili_t = None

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
        # ---- ayarlar (moda gore)
        kart = T.Kart('Sürüş ayarları')
        self.ayar_karti = kart
        f = form()
        self.rota = QtWidgets.QComboBox()
        self.rota.addItems(M.rotalar())
        self.rota.setToolTip('carla/ros2_ws/src/demetal_lane/rotalar/*.geojson\n'
                             'ucuncutur: baştan sona sorunsuz (~150 m). birincitur: haritadaki kopuklukta takılır.')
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
        k2 = EkranKutusu('Kuşbakışı', self.kus,
                         'Yukarıdan harita. Gri: yollar · mor: rota · yeşil: aracın gerçek yolu (hatasız) · '
                         'mavi: VSLAM tahmini · turuncu: EKF tahmini. Tahminlerin yeşilden ne kadar ayrıldığı, '
                         'hatasıdır.')
        temizle = T.dugme('İzleri sil', ipucu='Çizilen yolları sıfırlar.', tik=self.kus.sifirla)
        k2.sag.addWidget(temizle)
        ay = QtWidgets.QSplitter(Qt.Horizontal)
        ay.setChildrenCollapsible(False)
        ay.addWidget(b)
        ay.addWidget(k2)
        ay.setSizes([500, 600])
        sag.addWidget(ay, 1)
        self.govde.addLayout(sag, 1)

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
        self.dedektor.blockSignals(True)
        self.dedektor.setCurrentIndex(max(0, self.dedektor.findData(a['dedektor'])))
        self.dedektor.blockSignals(False)
        self.serit_pencere.blockSignals(True)
        self.serit_pencere.setChecked(a['serit_pencere'])
        self.serit_pencere.blockSignals(False)

    def _hiz_etiket(self):
        ms = self.hiz.value() / 10.0
        self.hiz_etiket.setText('%.1f m/s · %.0f km/sa' % (ms, ms * 3.6))

    def tazele(self):
        super().tazele()
        k = self.k
        kopru = k.kopru_acik()
        mod = k.veri.mod if kopru else None
        for ad, mk in self.mod_kartlari.items():
            mk.setEnabled(kopru)
            mk.blockSignals(True)
            mk.setChecked(ad == mod)
            mk.blockSignals(False)
            mk._stil(ad == mod)
        self.sifirla.setEnabled(kopru)
        if not kopru:
            self.mod_uzun.setText('Önce aracı aç ("Başlarken" sayfası, adım 2).')
        elif mod:
            uzun = [m[3] for m in SURUS_MODLARI if m[0] == mod][0]
            self.mod_uzun.setText(uzun.replace('\n', '<br>'))
        hata = (k.veri.surus or {}).get('hata') if kopru else ''
        # takildi mi? otonom modda hedef hiz var ama arac 4 s'dir yerinde (ornek: serit algoritmasi
        # baslangicta direksiyonu sert kirip bariyere girdi, 06.12.2026)
        d = k.veri.surus or {}
        if kopru and mod in ('serit', 'waypoint', 'hibrit') and (d.get('hedef_hiz') or 0) > 0.5 and k.veri.hiz < 0.15:
            self._takili_t = self._takili_t or time.time()
        else:
            self._takili_t = None
        if not hata and self._takili_t and time.time() - self._takili_t > 4:
            hata = ('Araç ilerleyemiyor: bir yere takılmış olabilir (kuşbakışına ve simülatör penceresine bak). '
                    'Kurtarmak için sağ üstteki "Aracı başlangıca al".')
        self.mod_uyari.setText('⚠ ' + hata if hata else '')
        self.mod_uyari.setVisible(bool(hata))
        rotali = mod in ('waypoint', 'hibrit')
        self.pay_l.setVisible(mod == 'hibrit')
        self.pay_w.setVisible(mod == 'hibrit')
        self.rota.setEnabled(True)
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
        l.setSpacing(28)
        self.alan = {}
        for ad, baslik, ipucu in (
                ('hiz', 'HIZ', 'Aracın hızı (simülatörden).'),
                ('mod', 'SÜRÜŞ', 'Seçili sürüş modu.'),
                ('kaynak', 'DİREKSİYONU KİM BELİRLİYOR', 'Bu an direksiyon komutu nereden geliyor.'),
                ('aci', 'DİREKSİYON', 'İstenen teker açısı. + sağa, − sola.'),
                ('guven', 'ŞERİT GÜVENİ', 'Şerit algoritmasının emin olma puanı (0–1). Rota + Şerit modunda '
                                         'eşiğin altına düşerse şerit dikkate alınmaz.'),
                ('rota', 'ROTA', 'Rotanın bitmesine kalan yol ve rotadan yana sapma.')):
            k_ = QtWidgets.QVBoxLayout()
            k_.setSpacing(2)
            b = T.etiket(baslik, 'ust_yazi')
            b.setToolTip(ipucu)
            k_.addWidget(b)
            d = T.etiket('—')
            d.setStyleSheet('font-size: 13pt; font-weight: 600;')
            d.setToolTip(ipucu)
            k_.addWidget(d)
            l.addLayout(k_)
            self.alan[ad] = d
        l.addStretch(1)

    def tazele(self):
        v = self.k.veri
        kopru = self.k.kopru_acik()
        with v.lock:
            d = dict(v.surus) if v.taze('surus') else {}
            wp = dict(v.wp)
            hiz = v.hiz
        A = self.alan
        if not kopru:
            for a in A.values():
                a.setText('—')
            return
        A['hiz'].setText('%.1f km/sa' % (hiz * 3.6))
        A['mod'].setText(MOD_AD.get(v.mod, v.mod or '—'))
        A['kaynak'].setText(d.get('kaynak') or '—')
        A['aci'].setText('%+.1f°' % d['aci'] if 'aci' in d and d.get('kaynak') not in ('duruyor', 'klavye', 'kumanda')
                         else '—')
        g = d.get('serit_guven')
        A['guven'].setText('—' if g is None else '%.2f' % g)
        A['guven'].setStyleSheet('font-size: 13pt; font-weight: 600; color: %s;' % (
            T.R['yazi'] if g is None else T.R['yesil'] if g >= 0.4 else T.R['turuncu']))
        if v.mod in ('waypoint', 'hibrit') and wp:
            A['rota'].setText('TAMAMLANDI' if wp.get('bitti') else '%.0f m kaldı · %+.2f m' % (
                wp.get('kalan_m', 0), wp.get('yanal_hata_m', 0)))
        else:
            A['rota'].setText('—')


# ====================================================================== 3. Konum & VSLAM
class KonumSayfasi(Sayfa):
    baslik = 'Konum ve Visual SLAM'
    alt = 'Araç nerede? Kameradan (VSLAM) ve teker + IMU + GPS\'ten (EKF) iki ayrı tahmin; gerçek konumla karşılaştırılır.'

    def __init__(self, k):
        super().__init__(k)
        sol, sl = sutun()
        kart = T.Kart('Visual SLAM (RTAB-Map)', aciklama='Yalnız ZED stereo kamerayla: gördüğü noktaları kareden kareye '
                      'izleyerek ne kadar ilerlediğini hesaplar ve bir harita çıkarır. GPS, teker, IMU kullanmaz.')
        ayar = QtWidgets.QWidget()
        f = form()
        f.setContentsMargins(0, 4, 0, 0)
        ayar.setLayout(f)
        self.vslam_kutu = QtWidgets.QComboBox()
        self.vslam_kutu.setToolTip('Yeni harita: parkuru gezerek harita çıkar (arşive kaydedilir).\n'
                                   'Kayıtlı harita: o haritayı değiştirmeden "neredeyim?" diye sorar (yarış günü).')
        f.addRow('Ne yapsın?', self.vslam_kutu)
        kart.ekle(self.satir('vslam', ayar, kisa=False))
        kart.ekle(self.satir('rtabmap_viz'))
        sl.addWidget(kart)
        kart = T.Kart('Lokalizasyon (EKF)', aciklama='Bizim asıl lokalizasyon zincirimiz: teker + IMU ile ölü hesap, '
                      'üstüne RTK\'sız GPS ile kaba düzeltme.')
        kart.ekle(self.satir('lokalizasyon', kisa=False))
        u = T.etiket('Araç <b>dururken</b> aç ve ~12 s bekle: jiroskop sapması ve GPS ofseti bu sırada ölçülür. '
                     'Yön için araç 15 m kadar düz gitmeli.', sar=True)
        u.setStyleSheet('background: %s; color: %s; border-radius: 6px; padding: 6px 8px; font-size: 9pt;'
                        % (T.R['sari_acik'], '#6b4a00'))
        kart.ekle(u)
        sl.addWidget(kart)
        kart = T.Kart('Ne kadar doğru?', aciklama='Tahmin ile simülatörün bildiği gerçek konum arasındaki mesafe '
                      '(şu an). Yarışmada tolerans ±1 m.')
        g = QtWidgets.QGridLayout()
        g.setVerticalSpacing(6)
        self.hata = {}
        for i, (ad, baslik, renk) in enumerate((('vslam', 'VSLAM', '#2563eb'), ('ekf', 'EKF', '#d4620a'))):
            g.addWidget(T.etiket('<span style="color:%s">▬</span>  %s' % (renk, baslik)), i, 0)
            d = T.etiket('—')
            d.setStyleSheet('font-size: 13pt; font-weight: 600;')
            g.addWidget(d, i, 1, Qt.AlignRight)
            self.hata[ad] = d
        kart.ekle(g)
        sl.addWidget(kart)
        sl.addStretch(1)
        self.govde.addWidget(kaydirilir(sol, 450))

        sag = QtWidgets.QSplitter(Qt.Horizontal)
        sag.setChildrenCollapsible(False)
        self.vslam_ekran = VslamEkrani(k.veri)
        self.kus = KusbakisiEkrani(k.veri)
        sag.addWidget(EkranKutusu('VSLAM · ZED sol kamera', self.vslam_ekran,
                                  'Yeşil noktalar: önceki karede de bulunup eşleşen noktalar (konumu bunlar belirler). '
                                  'Sarı: eşleşmeyenler. Eşleşen nokta çok azalırsa VSLAM "KAYIP" olur.'))
        kb = EkranKutusu('Kuşbakışı', self.kus, 'Yeşil: gerçek yol · mavi: VSLAM · turuncu: EKF · mor: rota.')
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

    def tazele(self):
        super().tazele()
        v = self.k.veri
        self.vslam_kutu.setEnabled(self.k.moduller['vslam'].durum()[0] == 'kapali')
        for ad, iz in (('vslam', v.vslam), ('ekf', v.ekf)):
            h = iz.hata if v.taze(ad) else None
            d = self.hata[ad]
            d.setText('—  (kapalı)' if h is None else '%.2f m' % h)
            d.setStyleSheet('font-size: 13pt; font-weight: 600; color: %s;' % (
                T.R['soluk'] if h is None else T.R['yesil'] if h < 0.5 else T.R['sari'] if h < 1.0 else T.R['kirmizi']))
        self.vslam_ekran.guncelle()
        self.kus.guncelle()


# ====================================================================== 5. Kayitlar
class KayitSayfasi(Sayfa):
    baslik = 'Kayıtlar'
    alt = 'Bir sürüşü saklayıp sonra aynısıyla tekrar çalışmak için iki tür kayıt var.'

    def __init__(self, k):
        super().__init__(k)
        sol, sl = sutun()
        kart = T.Kart('Sensör kaydı (rosbag)', aciklama='Kameralar, IMU, GPS ve konum tahminleri. Sonra algoritmayı '
                      'simülatörsüz, aynı veriyle tekrar çalıştırırsın (VSLAM denemeleri bununla yapılır). '
                      'Büyüktür: ~7 MB/s, 2 dakika ≈ 1 GB. Arşive yazılır, git\'e girmez.')
        kart.ekle(self.satir('kayit', kisa=False))
        self.bag_liste = self._tablo(['Kayıt', 'Boyut', 'Tarih'])
        kart.ekle(self.bag_liste)
        d = QtWidgets.QHBoxLayout()
        d.addWidget(T.dugme('Klasörü aç', tik=lambda: ac(M.ARSIV_VSLAM)))
        d.addWidget(T.dugme('Listeyi yenile', tik=self.listeleri_doldur))
        d.addStretch(1)
        kart.ekle(d)
        sl.addWidget(kart)
        sl.addStretch(1)
        self.govde.addWidget(kaydirilir(sol), 1)

        sag, sr = sutun()
        kart = T.Kart('Simülatör kaydı (CARLA kaydedici)', aciklama='Dünyadaki her nesnenin hareketi (araç, engeller). '
                      'Sensör verisi içermez; küçüktür. Simülatörde aynı sürüşü tekrar oynatıp izlemek için.')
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
        doldur(self.bag_liste, [p for p in glob.glob(os.path.join(M.ARSIV_VSLAM, 'kayit_*')) if os.path.isdir(p)],
               M.klasor_boyutu)
        doldur(self.carla_liste, glob.glob(os.path.join(KAYITLAR, '*.log')), os.path.getsize)

    def _oynat(self):
        it = self.carla_liste.currentItem()
        y = it.data(0, Qt.UserRole) if it else None
        if not y:
            self.k.durum_mesaji('Önce listeden bir CARLA kaydı seç.')
            return
        self.k.carla_oynat(y)

    def tazele(self):
        super().tazele()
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
        for m in k.moduller.values():
            if isinstance(m, M.Bee1Ek) or m.ad == 'rviz':
                continue
            sat = QtWidgets.QHBoxLayout()
            s = self.satir(m.ad)
            sat.addWidget(s, 1)
            sat.addWidget(T.dugme('Günlük', ipucu='Bu parçanın son çıktısı', tik=lambda _c, m=m: self.gunluk_goster(m)),
                          0, Qt.AlignTop)
            kart.ekle(sat)
            kart.ekle(T.ayrac())
        sl.addWidget(kart)
        kart = T.Kart('Beemobs Bee1 ekleri', aciklama='Arkadaşın panelindeki iki ek zincir. Bu bilgisayarda '
                      '(ROS 2 Humble) henüz çalışmıyor; gerekirse uyarlanır.')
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
        l.addWidget(T.etiket(m.s.log_yolu or 'Bu oturumda henüz açılmadı.', 'aciklama', True))
        t = QtWidgets.QPlainTextEdit()
        t.setObjectName('gunluk')
        t.setReadOnly(True)
        t.setPlainText(m.s.log_sonu(400) or '(boş)')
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

    def tazele(self):
        super().tazele()
        if self.rviz_kap is not None and not self.k.moduller['rviz'].s.calisiyor():
            self._rviz_kaldir()


# ====================================================================== 7. Yardim
YARDIM = """
<h2>Kokpit nedir?</h2>
<p>CARLA simülatöründe aracımızı çalıştırmak, sürmek ve lokalizasyonu izlemek için tek pencere. Terminal
komutu yazmadan her parçayı ayrı ayrı açıp kapatırsın; ne çalıştığını ışıklar gösterir.</p>

<h2>En hızlı başlangıç</h2>
<ol>
<li><b>Başlarken</b> sayfasında <b>Hepsini sırayla aç</b>: simülatör açılır, senaryo (engeller, hava) uygulanır,
araç yola konur. 30–60 s sürer.</li>
<li><b>Sürüş</b> sayfasında bir sürüş modu seç. Hiç bilmiyorsan <b>Rota + Şerit</b>.</li>
<li><b>Konum ve VSLAM</b> sayfasında Visual SLAM'i ve Lokalizasyonu aç (araç dururken), yolları izle.</li>
</ol>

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
<tr><td><b>Rota takibi</b></td><td>Araç haritadaki görev noktalarını izler (Pure Pursuit). Kamera kullanmaz; konumu
simülatörden hatasız alır. Gerçek araçta bu konum lokalizasyondan gelecek.</td></tr>
<tr><td><b>Şerit takibi</b></td><td>Görüntü işleme (osm) şeridi bulur ve direksiyonu önerir. Rota bilmez,
kavşakta yönünü seçemez.</td></tr>
<tr><td><b>Rota + Şerit</b></td><td>Rota nereye gidileceğini, şerit şeridin ortasında kalmayı söyler. Şerit emin
değilse ya da rotadan çok ayrışırsa (kavşak) yalnız rota sürer. "Şerit payı" ikisinin oranıdır.</td></tr>
<tr><td><b>Harici</b></td><td>Köprü araca komut göndermez; başka bir program sürer.</td></tr>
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
<p style="color:#57606a">Ayrıntı: carla/README.md "Kokpit", docs/ogrenme/vslam-plan.md, docs/ogrenme/harita/.</p>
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
