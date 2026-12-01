#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Demetal / Beemobs CARLA kontrol paneli.

  python3 panel/panel.py

  * Simülasyon sunucusunu başlatır / durdurur (sim/sim_baslat.py)
  * ROS2 köprüsünü (calistir.sh -> carla_bridge [+ lane_follow]) seçilen araçla açar / kapatır
  * Gebze haritasını üstten çizer; engel (prop / araç / yaya) yerleştirme, taşıma, döndürme
  * Senaryoları senaryolar/*.json olarak kaydeder / açar, CARLA'ya uygular
  * CARLA kaydedici (recorder) ile koşuyu veri/kayitlar/ altına kaydeder
  * Bee1 seçiliyken köprüyle birlikte lidar engel zinciri (gebze_engel) ve CAN emülatörü (bee1_can_carla)

Harita kısayolları:
  Sol tık (boş yere) : seçili engeli koy          Sol sürükle : engeli taşı
  Sağ tık (engelde)  : sil                        Sağ sürükle : haritayı kaydır
  Tekerlek           : yakınlaştır                Shift+tekerlek / Q-E : seçili engeli döndür
  Del                : seçili engeli sil          B + sol tık : araç başlangıç noktası
"""
import json
import locale
import os
import signal
import subprocess
import sys
import time

from PyQt5 import QtCore, QtGui, QtWidgets
from PyQt5.QtCore import Qt

from ortak import (AYARLAR, ARACLAR, GORSELLER, KAYITLAR, KOK, ONBELLEK, ROTALAR, SENARYOLAR, SIK_ENGELLER,
                   VARSAYILAN_BOYUT, sunucu_durumu, yeni_senaryo)
from carla_baglanti import Carla
from harita import AracOgesi, EngelOgesi, HaritaGorunumu


# ============================================================== ana pencere
class Panel(QtWidgets.QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle('Demetal / Beemobs CARLA Paneli')
        self.resize(1450, 900)
        self.c = Carla()
        self.senaryo = yeni_senaryo()
        self.senaryo_yolu = None
        self.degisti = False
        self.engel_ogeleri = []
        self.ego_ogeleri = {}
        self.boyutlar = self._json_oku(os.path.join(ONBELLEK, 'boyutlar.json'), {})
        self.kopru = None
        self.ekler = {}                      # Bee1 ek zincirleri: ad -> QProcess (calistir.sh engel|can)
        self.sim = None
        self.kayit_acik = False
        for d in (SENARYOLAR, KAYITLAR, ONBELLEK):
            os.makedirs(d, exist_ok=True)
        self._arayuz()
        self._senaryoyu_arayuze()
        QtCore.QTimer.singleShot(200, self.baglan)
        self.zamanlayici = QtCore.QTimer(self)
        self.zamanlayici.timeout.connect(self.canli_guncelle)
        self.zamanlayici.start(500)

    # ------------------------------------------------------------ arayüz
    def _arayuz(self):
        merkez = QtWidgets.QWidget()
        self.setCentralWidget(merkez)
        ana = QtWidgets.QHBoxLayout(merkez)
        sol = QtWidgets.QVBoxLayout()
        sol_w = QtWidgets.QWidget()
        sol_w.setLayout(sol)
        sol_w.setFixedWidth(430)
        ana.addWidget(sol_w)

        # --- bağlantı + simülasyon
        g = QtWidgets.QGroupBox('Simülasyon')
        f = QtWidgets.QGridLayout(g)
        self.host = QtWidgets.QLineEdit('127.0.0.1')
        self.port = QtWidgets.QSpinBox()
        self.port.setRange(1, 65535)
        self.port.setValue(AYARLAR['port'])
        self.kalite = QtWidgets.QComboBox()
        self.kalite.addItems(list(AYARLAR['kalite_on_ayarlari']))
        self.kalite.setCurrentText(AYARLAR['kalite'])
        f.addWidget(QtWidgets.QLabel('Sunucu'), 0, 0)
        f.addWidget(self.host, 0, 1)
        f.addWidget(self.port, 0, 2)
        f.addWidget(QtWidgets.QLabel('Kalite'), 1, 0)
        f.addWidget(self.kalite, 1, 1)
        self.ekransiz = QtWidgets.QCheckBox('Ekransız')
        self.ekransiz.setToolTip('İşaretliyse CARLA penceresi açılmaz (-RenderOffScreen)')
        f.addWidget(self.ekransiz, 1, 2)
        b1 = QtWidgets.QPushButton('Sim başlat')
        b1.clicked.connect(self.sim_baslat)
        b2 = QtWidgets.QPushButton('Sim durdur')
        b2.clicked.connect(self.sim_durdur)
        b3 = QtWidgets.QPushButton('Bağlan')
        b3.clicked.connect(self.baglan)
        f.addWidget(b1, 2, 0)
        f.addWidget(b2, 2, 1)
        f.addWidget(b3, 2, 2)
        self.durum = QtWidgets.QLabel('bağlı değil')
        self.durum.setWordWrap(True)
        f.addWidget(self.durum, 3, 0, 1, 3)
        satir = QtWidgets.QHBoxLayout()
        b = QtWidgets.QPushButton('▶  Hepsini aç')
        b.setToolTip('Sunucu → bağlan → senaryoyu uygula → ROS köprüsü')
        b.setStyleSheet('font-weight: bold; padding: 8px; background: #2a6fd6; color: white')
        b.clicked.connect(self.hepsini_ac)
        satir.addWidget(b)
        b = QtWidgets.QPushButton('■  Hepsini kapat')
        b.setToolTip('Kayıt → ROS köprüsü → engeller → sunucu')
        b.setStyleSheet('font-weight: bold; padding: 8px; background: #c33; color: white')
        b.clicked.connect(self.hepsini_kapat)
        satir.addWidget(b)
        f.addLayout(satir, 4, 0, 1, 3)
        sol.addWidget(g)

        # --- araç + köprü
        g = QtWidgets.QGroupBox('Araç ve ROS2 köprüsü')
        f = QtWidgets.QGridLayout(g)
        self.arac_dugmeleri = {}
        satir = QtWidgets.QHBoxLayout()
        self.arac_grubu = QtWidgets.QButtonGroup(self)
        self.arac_grubu.setExclusive(True)
        for k, (ad, bp) in ARACLAR.items():
            r = QtWidgets.QToolButton()
            r.setText(ad)
            r.setToolTip(bp)
            r.setCheckable(True)
            r.setAutoRaise(True)
            r.setToolButtonStyle(Qt.ToolButtonTextUnderIcon)
            r.setSizePolicy(QtWidgets.QSizePolicy.Expanding, QtWidgets.QSizePolicy.Preferred)
            gorsel = os.path.join(GORSELLER, k + '.png')
            if os.path.exists(gorsel):          # araclar/arac_gorseli.py ile üretilir
                r.setIcon(QtGui.QIcon(gorsel))
                r.setIconSize(QtCore.QSize(160, 100))
            r.setStyleSheet('QToolButton { border: 2px solid transparent; border-radius: 6px; padding: 3px; }'
                            'QToolButton:checked { border-color: #2d8cf0; background: rgba(45,140,240,40); }'
                            'QToolButton:checked { font-weight: bold; }')
            r.toggled.connect(self._arac_secildi)
            self.arac_grubu.addButton(r)
            self.arac_dugmeleri[k] = r
            satir.addWidget(r)
        f.addLayout(satir, 0, 0, 1, 3)
        self.hiz = QtWidgets.QDoubleSpinBox()
        self.hiz.setRange(0.0, 15.0)
        self.hiz.setSingleStep(0.5)
        self.hiz.setSuffix(' m/s')
        self.hiz.valueChanged.connect(lambda v: self._alan('hedef_hiz', v))
        self.serit = QtWidgets.QCheckBox('Şerit takibi (lane_follow)')
        self.serit.setChecked(True)
        self.dedektor = QtWidgets.QComboBox()
        self.dedektor.addItems(['osm', 'yolo', 'cv'])
        self.goster = QtWidgets.QCheckBox('Pencere')
        self.goster.setChecked(True)
        f.addWidget(QtWidgets.QLabel('Hedef hız'), 1, 0)
        f.addWidget(self.hiz, 1, 1, 1, 2)
        f.addWidget(self.serit, 2, 0, 1, 2)
        f.addWidget(self.goster, 2, 2)
        f.addWidget(QtWidgets.QLabel('Dedektör'), 3, 0)
        f.addWidget(self.dedektor, 3, 1, 1, 2)
        self.kontrol = QtWidgets.QComboBox()
        self.kontrol.addItem('Beemobs kumandası (elle)', 'kumanda')
        self.kontrol.addItem('Otonom (şerit takibi sürer)', 'otonom')
        self.kontrol.addItem('Waypoint (yalnız rota takibi)', 'waypoint')
        self.kontrol.addItem('Harici (başka düğüm sürer)', 'harici')
        self.kontrol.setToolTip('Kumanda: START kontak, X/1 ileri, A/2 geri, B/3 el freni indir, Y/4 el freni çek,\n'
                                'sol çubuk direksiyon, sağ çubuk yukarı gaz / aşağı fren, SELECT stop')
        f.addWidget(QtWidgets.QLabel('Kontrol'), 4, 0)
        f.addWidget(self.kontrol, 4, 1)
        self.rviz_ac = QtWidgets.QCheckBox('RViz')
        self.rviz_ac.setChecked(True)
        self.rviz_ac.setToolTip('Köprüyle birlikte RViz\'i aç (sağdaki RViz sekmesi)')
        f.addWidget(self.rviz_ac, 4, 2)
        self.rota = QtWidgets.QComboBox()
        if os.path.isdir(ROTALAR):
            for fn in sorted(os.listdir(ROTALAR)):
                if fn.endswith('.geojson'):
                    self.rota.addItem(fn[:-len('.geojson')])
        self.rota.setToolTip('Waypoint modunda izlenecek rota (rotalar/*.geojson görev noktaları)')
        self.rota_etiket = QtWidgets.QLabel('Rota')
        f.addWidget(self.rota_etiket, 5, 0)
        f.addWidget(self.rota, 5, 1, 1, 2)

        def rota_goster():
            wp = self.kontrol.currentData() == 'waypoint'
            self.rota.setVisible(wp)
            self.rota_etiket.setVisible(wp)
        self.kontrol.currentIndexChanged.connect(rota_goster)
        rota_goster()
        self.kumanda_etiket = QtWidgets.QLabel('')
        self.kumanda_etiket.setStyleSheet('color: #36c')
        self.kumanda_etiket.setWordWrap(True)
        f.addWidget(self.kumanda_etiket, 6, 0, 1, 3)
        # Bee1'e özgü ek zincirler (yalnız Beemobs seçiliyken etkin; köprüyle birlikte açılıp kapanır)
        self.engel_zinciri = QtWidgets.QCheckBox('Lidar engel zinciri')
        self.engel_zinciri.setToolTip('gebze_engel: /velodyne_points -> filtre -> Patchwork++ -> DBSCAN -> /obstacles\n'
                                      '(./calistir.sh engel)')
        self.can_emu = QtWidgets.QCheckBox('CAN emülatörü')
        self.can_emu.setToolTip('bee1_can_carla: /beemobs/* CAN mesajlarıyla aracı sürer (gerçek araç arayüzü).\n'
                                'Açıkken köprü control:=harici ile açılır; komutları otonom yazılım gönderir.\n'
                                '(./calistir.sh can)')
        self.bee1_etiket = QtWidgets.QLabel('Bee1:')
        f.addWidget(self.bee1_etiket, 7, 0)
        f.addWidget(self.engel_zinciri, 7, 1)
        f.addWidget(self.can_emu, 7, 2)
        self.kopru_dugme = QtWidgets.QPushButton('ROS köprüsünü aç')
        self.kopru_dugme.setStyleSheet('font-weight: bold; padding: 6px')
        self.kopru_dugme.clicked.connect(self.kopru_ac_kapa)
        f.addWidget(self.kopru_dugme, 8, 0, 1, 3)
        sol.addWidget(g)

        # --- senaryo
        g = QtWidgets.QGroupBox('Senaryo')
        f = QtWidgets.QGridLayout(g)
        self.ad = QtWidgets.QLineEdit()
        self.ad.textEdited.connect(lambda v: self._alan('ad', v))
        self.aciklama = QtWidgets.QLineEdit()
        self.aciklama.setPlaceholderText('açıklama')
        self.aciklama.textEdited.connect(lambda v: self._alan('aciklama', v))
        self.hava = QtWidgets.QComboBox()
        self.hava.addItems(list(AYARLAR['hava_on_ayarlari']))
        self.hava.currentTextChanged.connect(lambda v: self._alan('hava', v))
        self.bas_etiket = QtWidgets.QLabel()
        f.addWidget(QtWidgets.QLabel('Ad'), 0, 0)
        f.addWidget(self.ad, 0, 1, 1, 3)
        f.addWidget(self.aciklama, 1, 0, 1, 4)
        f.addWidget(QtWidgets.QLabel('Hava'), 2, 0)
        f.addWidget(self.hava, 2, 1, 1, 3)
        f.addWidget(self.bas_etiket, 3, 0, 1, 4)
        for i, (yazi, fn) in enumerate((('Yeni', self.senaryo_yeni), ('Aç…', self.senaryo_ac),
                                        ('Kaydet', self.senaryo_kaydet), ('Farklı…', self.senaryo_farkli))):
            b = QtWidgets.QPushButton(yazi)
            b.clicked.connect(fn)
            f.addWidget(b, 4, i)
        self.son_senaryolar = QtWidgets.QComboBox()
        self.son_senaryolar.activated[str].connect(lambda ad: self.senaryo_yukle(os.path.join(SENARYOLAR, ad)))
        f.addWidget(QtWidgets.QLabel('Kayıtlı'), 5, 0)
        f.addWidget(self.son_senaryolar, 5, 1, 1, 3)
        b = QtWidgets.QPushButton('CARLA\'ya uygula')
        b.clicked.connect(self.senaryo_uygula)
        b.setStyleSheet('font-weight: bold; padding: 6px')
        f.addWidget(b, 6, 0, 1, 2)
        b = QtWidgets.QPushButton('Engelleri kaldır')
        b.clicked.connect(self.engelleri_kaldir)
        f.addWidget(b, 6, 2, 1, 2)
        b = QtWidgets.QPushButton('Uygula + köprü')
        b.clicked.connect(self.hepsini_baslat)
        f.addWidget(b, 7, 0, 1, 2)
        self.kayit_dugme = QtWidgets.QPushButton('● Kaydı başlat')
        self.kayit_dugme.clicked.connect(self.kayit_ac_kapa)
        f.addWidget(self.kayit_dugme, 7, 2, 1, 2)
        sol.addWidget(g)
        self._senaryo_listesi()

        # --- engeller
        g = QtWidgets.QGroupBox('Engeller')
        f = QtWidgets.QVBoxLayout(g)
        self.engel_tipi = QtWidgets.QComboBox()
        self.engel_tipi.setEditable(True)
        self.engel_tipi.addItems(SIK_ENGELLER)
        self.engel_tipi.lineEdit().setPlaceholderText('blueprint ara (ör. cone, vehicle., walker.)')
        f.addWidget(self.engel_tipi)
        self.hizala = QtWidgets.QCheckBox('Yeni engeli şerit yönüne hizala')
        self.hizala.setChecked(True)
        f.addWidget(self.hizala)
        self.engel_listesi = QtWidgets.QListWidget()
        self.engel_listesi.itemSelectionChanged.connect(self._listeden_sec)
        f.addWidget(self.engel_listesi)
        sol.addWidget(g, 1)

        # --- sağ: harita + log
        sag = QtWidgets.QSplitter(Qt.Vertical)
        self.harita = HaritaGorunumu(self)
        self.harita.tiklandi.connect(self.harita_tiklandi)
        self.harita.fare.connect(lambda x, y: self.konum.setText('x=%.2f  y=%.2f' % (x, y)))
        self.sekmeler = QtWidgets.QTabWidget()
        self.sekmeler.addTab(self.harita, 'Harita / senaryo')
        rv = QtWidgets.QWidget()
        self.rviz_duzen = QtWidgets.QVBoxLayout(rv)
        self.rviz_duzen.setContentsMargins(0, 0, 0, 0)
        ust = QtWidgets.QHBoxLayout()
        b = QtWidgets.QPushButton('RViz aç')
        b.clicked.connect(self.rviz_baslat)
        ust.addWidget(b)
        b = QtWidgets.QPushButton('RViz kapat')
        b.clicked.connect(self.rviz_kapat)
        ust.addWidget(b)
        self.rviz_durum = QtWidgets.QLabel('RViz kapalı')
        ust.addWidget(self.rviz_durum, 1)
        self.rviz_duzen.addLayout(ust)
        self.rviz_yer = QtWidgets.QLabel('RViz burada gömülü açılır (köprü açıkken TF/harita/kamera görünür).')
        self.rviz_yer.setAlignment(Qt.AlignCenter)
        self.rviz_duzen.addWidget(self.rviz_yer, 1)
        self.sekmeler.addTab(rv, 'RViz')
        sag.addWidget(self.sekmeler)
        self.log = QtWidgets.QPlainTextEdit()
        self.log.setReadOnly(True)
        self.log.setMaximumBlockCount(3000)
        self.log.setFont(QtGui.QFontDatabase.systemFont(QtGui.QFontDatabase.FixedFont))
        sag.addWidget(self.log)
        sag.setSizes([680, 200])
        ana.addWidget(sag, 1)

        self.konum = QtWidgets.QLabel()
        self.statusBar().addPermanentWidget(self.konum)
        self.statusBar().showMessage('Sol tık: engel koy · B+sol tık: başlangıç · sağ tık: sil · '
                                     'sağ sürükle: kaydır · Shift+tekerlek / Q-E: döndür')
        self.baslangic_ogesi = AracOgesi(QtGui.QColor(40, 220, 80))
        self.baslangic_ogesi.setToolTip('Araç başlangıç noktası (B + sol tık ile değiştir)')
        self.harita.scene().addItem(self.baslangic_ogesi)

    def yaz(self, s):
        self.log.appendPlainText(time.strftime('%H:%M:%S ') + s.rstrip())
        if 'KUMANDA modu' in s:
            self.kumanda_etiket.setText('🎮 kumanda bağlı — START: kontak · X/1 ileri · A/2 geri · '
                                        'B/3 el freni indir · sağ çubuk gaz/fren · sol çubuk direksiyon')
        elif '[kumanda]' in s:
            self.kumanda_etiket.setText('🎮 ' + s.split('[kumanda]')[-1].strip())
        elif 'kumanda hatası' in s:
            self.kumanda_etiket.setText('⚠ ' + s.split(']: ')[-1].strip())

    @staticmethod
    def _json_oku(yol, varsayilan):
        try:
            return json.load(open(yol, encoding='utf-8'))
        except Exception:
            return varsayilan

    # ------------------------------------------------------------ bağlantı / harita
    def baglan(self):
        # Köprü senkron moddayken YENİ bir istemcinin bağlanması sunucuyu kilitliyor (2001 akış portu
        # kabul edilmiyor, köprünün world.tick()'i zaman aşımına düşüyor). Panel bağlantısını köprüden
        # ÖNCE kurar ve korur; köprü açıkken yeniden bağlanmaz.
        if self.kopru is not None:
            if self.c.bagli:
                return
            self.yaz('köprü açıkken CARLA\'ya yeni bağlantı açılmaz (senkron modda sunucuyu kilitler); '
                     'önce köprüyü kapatın')
            return
        try:
            ad = self.c.baglan(self.host.text(), self.port.value())
        except Exception as e:
            self.c.world = None
            self.durum.setText('bağlı değil: %s' % str(e).split(',')[0])
            self.durum.setStyleSheet('color: #c33')
            self._harita_ciz(None)
            return
        self.durum.setText('bağlı · %s · %s' % (ad, sunucu_durumu() or 'uzak sunucu'))
        self.durum.setStyleSheet('color: #2a2')
        self.yaz('CARLA bağlı, harita %s' % ad)
        try:
            bps = self.c.blueprintler()
            mevcut = self.engel_tipi.currentText()
            self.engel_tipi.clear()
            self.engel_tipi.addItems([b for b in SIK_ENGELLER if b in bps] + [b for b in bps if b not in SIK_ENGELLER])
            self.engel_tipi.setCurrentText(mevcut)
            tam = QtWidgets.QCompleter(bps, self)
            tam.setFilterMode(Qt.MatchContains)
            tam.setCaseSensitivity(Qt.CaseInsensitive)
            self.engel_tipi.setCompleter(tam)
        except Exception as e:
            self.yaz('blueprint listesi alınamadı: %s' % e)
        self._harita_ciz(ad)

    def _harita_ciz(self, harita_adi):
        """Harita çizimi: bağlıysa CARLA'dan (ve önbelleğe yaz), değilse önbellekten."""
        kisa = (harita_adi or self.senaryo.get('harita', 'gebze')).split('/')[-1]
        yol = os.path.join(ONBELLEK, 'harita_%s.json' % kisa)
        parcalar = None
        if harita_adi and self.c.bagli:
            try:
                parcalar = self.c.harita_geometrisi()
                json.dump(parcalar, open(yol, 'w'))
            except Exception as e:
                self.yaz('harita geometrisi alınamadı: %s' % e)
        if parcalar is None:
            parcalar = self._json_oku(yol, None)
            if parcalar is None:
                self.yaz('harita önbelleği yok (%s); bir kez sunucuya bağlanınca oluşur' % kisa)
                return
            self.yaz('harita önbellekten çizildi (%s)' % kisa)
        sahne = self.harita.scene()
        for o in getattr(self, 'yol_ogeleri', []):
            sahne.removeItem(o)
        self.yol_ogeleri = []
        renk = {'Driving': QtGui.QColor(60, 60, 60), 'Sidewalk': QtGui.QColor(150, 150, 140),
                'Parking': QtGui.QColor(90, 90, 110), 'Shoulder': QtGui.QColor(110, 100, 90),
                'Biking': QtGui.QColor(140, 60, 60)}
        grup = QtWidgets.QGraphicsItemGroup()
        orta = QtGui.QPen(QtGui.QColor(230, 230, 120, 110), 0)
        for x1, y1, x2, y2, gen, tip in parcalar:
            k = QtGui.QPen(renk.get(tip, QtGui.QColor(80, 80, 80)), gen, Qt.SolidLine, Qt.FlatCap)
            l = QtWidgets.QGraphicsLineItem(x1, y1, x2, y2)
            l.setPen(k)
            l.setZValue(1 if tip == 'Driving' else 0)
            grup.addToGroup(l)
            if tip == 'Driving':
                m = QtWidgets.QGraphicsLineItem(x1, y1, x2, y2)
                m.setPen(orta)
                m.setZValue(2)
                grup.addToGroup(m)
        sahne.addItem(grup)
        self.yol_ogeleri.append(grup)
        # rota görev noktaları (geojson)
        noktalar = {}
        if os.path.isdir(ROTALAR):
            for fn in sorted(os.listdir(ROTALAR)):
                try:
                    for ft in json.load(open(os.path.join(ROTALAR, fn)))['features']:
                        p = ft['properties']
                        if p.get('name') != 'datum':
                            noktalar[p['name']] = (float(p['local_x']), -float(p['local_y']))
                except Exception:
                    pass
        for ad, (x, y) in noktalar.items():
            d = QtWidgets.QGraphicsEllipseItem(x - 0.8, y - 0.8, 1.6, 1.6)
            d.setBrush(QtGui.QColor(255, 255, 255, 160))
            d.setPen(QtGui.QPen(QtGui.QColor(0, 0, 0), 0))
            d.setZValue(5)
            t = QtWidgets.QGraphicsSimpleTextItem(ad)
            t.setBrush(QtGui.QColor(255, 255, 255))
            t.setFlag(t.ItemIgnoresTransformations)
            t.setPos(x + 1, y + 1)
            t.setZValue(5)
            for o in (d, t):
                sahne.addItem(o)
                self.yol_ogeleri.append(o)
        r = grup.boundingRect().adjusted(-10, -10, 10, 10)
        sahne.setSceneRect(r.adjusted(-200, -200, 200, 200))
        self.harita.resetTransform()
        self.harita.fitInView(r, Qt.KeepAspectRatio)

    # ------------------------------------------------------------ senaryo modeli
    def _alan(self, k, v):
        if self.senaryo.get(k) != v:
            self.senaryo[k] = v
            self._kirli()

    def _kirli(self, d=True):
        self.degisti = d
        ad = os.path.basename(self.senaryo_yolu) if self.senaryo_yolu else '(kaydedilmedi)'
        self.setWindowTitle('Demetal / Beemobs CARLA Paneli — %s%s' % (ad, ' *' if d else ''))

    def _arac_secildi(self):
        for k, r in self.arac_dugmeleri.items():
            if r.isChecked():
                self._alan('arac', k)
        self._bee1_secenekleri()

    def _bee1_secenekleri(self):
        bee1 = self.senaryo.get('arac') == 'beemobs'
        for w in (self.bee1_etiket, self.engel_zinciri, self.can_emu):
            w.setEnabled(bee1)

    def _senaryoyu_arayuze(self):
        s = self.senaryo
        self.ad.setText(s.get('ad', ''))
        self.aciklama.setText(s.get('aciklama', ''))
        self.hava.blockSignals(True)
        self.hava.setCurrentText(s.get('hava', AYARLAR['hava']))
        self.hava.blockSignals(False)
        self.hiz.blockSignals(True)
        self.hiz.setValue(float(s.get('hedef_hiz', 3.0)))
        self.hiz.blockSignals(False)
        r = self.arac_dugmeleri.get(s.get('arac', 'demetal'), self.arac_dugmeleri['demetal'])
        for d in self.arac_dugmeleri.values():
            d.blockSignals(True)
        r.setChecked(True)
        for d in self.arac_dugmeleri.values():
            d.blockSignals(False)
        for o in self.engel_ogeleri:
            self.harita.scene().removeItem(o)
        self.engel_ogeleri = []
        for e in s.get('engeller', []):
            self._engel_ogesi_ekle(e)
        self._baslangic_guncelle()
        self._liste_guncelle()
        self._bee1_secenekleri()
        self._kirli(False)

    def _baslangic_guncelle(self):
        x, y, yaw = self.senaryo['baslangic']
        self.baslangic_ogesi.setPos(x, y)
        self.baslangic_ogesi.setRotation(yaw)
        self.bas_etiket.setText('Başlangıç: x=%.2f y=%.2f yaw=%.0f°  (B+tık)' % (x, y, yaw))

    def _boyut(self, tip):
        b = self.boyutlar.get(tip) or VARSAYILAN_BOYUT.get(tip.split('.')[0], (0.6, 0.6))
        return [max(0.3, b[0]), max(0.3, b[1])]      # çok ince prop'lar da tıklanabilsin

    def _engel_ogesi_ekle(self, e):
        o = EngelOgesi(self, e, self._boyut(e['tip']))
        self.harita.scene().addItem(o)
        self.engel_ogeleri.append(o)
        return o

    def _liste_guncelle(self):
        self.engel_listesi.blockSignals(True)
        self.engel_listesi.clear()
        for i, o in enumerate(self.engel_ogeleri):
            e = o.veri
            self.engel_listesi.addItem('%2d  %s  (%.1f, %.1f) %.0f°' % (
                i + 1, e['tip'].replace('static.prop.', ''), e['x'], e['y'], e.get('yaw', 0)))
            if o.isSelected():
                self.engel_listesi.item(i).setSelected(True)
        self.engel_listesi.blockSignals(False)

    def _listeden_sec(self):
        secili = {self.engel_listesi.row(i) for i in self.engel_listesi.selectedItems()}
        for i, o in enumerate(self.engel_ogeleri):
            o.setSelected(i in secili)
        if len(secili) == 1:
            self.harita.centerOn(self.engel_ogeleri[secili.pop()])

    def engel_degisti(self, oge):
        self._kirli()
        self._liste_guncelle()

    def engel_sil(self, oge):
        self.harita.scene().removeItem(oge)
        self.engel_ogeleri.remove(oge)
        self.senaryo['engeller'].remove(oge.veri)
        self._kirli()
        self._liste_guncelle()

    def secili_dondur(self, derece):
        for o in self.harita.scene().selectedItems():
            if isinstance(o, EngelOgesi):
                o.dondur(derece)

    def harita_tiklandi(self, x, y, baslangic):
        yaw = self.c.serit_yaw(x, y) if self.c.bagli else None
        if baslangic:
            # köprü x,y'ye 1.5 m içindeki ve yaw'a uyan şeridi arar -> şerit merkezine oturt
            n = self.c.serit_noktasi(x, y) if self.c.bagli else None
            if n:
                x, y, yaw = n
            else:
                yaw = self.senaryo['baslangic'][2]
            self.senaryo['baslangic'] = [round(x, 2), round(y, 2), round(yaw, 1)]
            self._baslangic_guncelle()
            self._kirli()
            return
        tip = self.engel_tipi.currentText().strip()
        if not tip.startswith(('static.', 'vehicle.', 'walker.')):
            self.yaz('geçersiz engel tipi: %r' % tip)
            return
        e = {'tip': tip, 'x': round(x, 2), 'y': round(y, 2),
             'yaw': round(yaw, 1) if (yaw is not None and self.hizala.isChecked()) else 0.0}
        self.senaryo['engeller'].append(e)
        o = self._engel_ogesi_ekle(e)
        o.setSelected(True)
        self._kirli()
        self._liste_guncelle()

    # ------------------------------------------------------------ dosya işlemleri
    def _senaryo_listesi(self):
        self.son_senaryolar.clear()
        self.son_senaryolar.addItems(sorted(f for f in os.listdir(SENARYOLAR) if f.endswith('.json')))
        if self.senaryo_yolu:
            self.son_senaryolar.setCurrentText(os.path.basename(self.senaryo_yolu))

    def _kaybetme_onayi(self):
        if not self.degisti:
            return True
        c = QtWidgets.QMessageBox.question(self, 'Kaydedilmemiş değişiklik',
                                           'Senaryodaki değişiklikler kaydedilsin mi?',
                                           QtWidgets.QMessageBox.Save | QtWidgets.QMessageBox.Discard |
                                           QtWidgets.QMessageBox.Cancel)
        if c == QtWidgets.QMessageBox.Save:
            return self.senaryo_kaydet()
        return c == QtWidgets.QMessageBox.Discard

    def senaryo_yeni(self):
        if not self._kaybetme_onayi():
            return
        self.senaryo, self.senaryo_yolu = yeni_senaryo(), None
        self._senaryoyu_arayuze()

    def senaryo_ac(self):
        if not self._kaybetme_onayi():
            return
        yol, _ = QtWidgets.QFileDialog.getOpenFileName(self, 'Senaryo aç', SENARYOLAR, 'Senaryo (*.json)')
        if yol:
            self.senaryo_yukle(yol, onay=False)

    def senaryo_yukle(self, yol, onay=True):
        if onay and not self._kaybetme_onayi():
            self._senaryo_listesi()
            return
        try:
            s = yeni_senaryo()
            s.update(json.load(open(yol, encoding='utf-8')))
        except Exception as e:
            QtWidgets.QMessageBox.warning(self, 'Açılamadı', str(e))
            return
        self.senaryo, self.senaryo_yolu = s, yol
        self._senaryoyu_arayuze()
        self._senaryo_listesi()
        self.yaz('senaryo açıldı: %s (%d engel)' % (yol, len(s['engeller'])))

    def senaryo_kaydet(self):
        if not self.senaryo_yolu:
            return self.senaryo_farkli()
        self.senaryo['kayit_zamani'] = time.strftime('%Y-%m-%d %H:%M:%S')
        with open(self.senaryo_yolu, 'w', encoding='utf-8') as f:
            json.dump(self.senaryo, f, ensure_ascii=False, indent=2)
        self._kirli(False)
        self._senaryo_listesi()
        self.yaz('kaydedildi: %s' % self.senaryo_yolu)
        return True

    def senaryo_farkli(self):
        oneri = os.path.join(SENARYOLAR, (self.senaryo.get('ad') or 'senaryo').replace(' ', '_') + '.json')
        yol, _ = QtWidgets.QFileDialog.getSaveFileName(self, 'Senaryoyu kaydet', oneri, 'Senaryo (*.json)')
        if not yol:
            return False
        if not yol.endswith('.json'):
            yol += '.json'
        self.senaryo_yolu = yol
        return self.senaryo_kaydet()

    # ------------------------------------------------------------ CARLA'ya uygulama
    def _bagli_mi(self):
        if not self.c.bagli:
            self.baglan()
        if not self.c.bagli:
            QtWidgets.QMessageBox.warning(self, 'Bağlantı yok', 'CARLA sunucusuna bağlanılamadı.' + (
                '\n\nKöprü açıkken yeni bağlantı açılmıyor (senkron modda sunucuyu kilitler). '
                'Köprüyü kapatıp tekrar deneyin.' if self.kopru is not None else ''))
            return False
        return True

    def engelleri_kaldir(self):
        if not self._bagli_mi():
            return
        try:
            self.yaz('%d engel kaldırıldı' % self.c.engelleri_temizle())
        except Exception as e:
            self.yaz('engeller kaldırılamadı: %s' % e)

    def senaryo_uygula(self):
        if not self._bagli_mi():
            return False
        try:
            self.c.engelleri_temizle()
            sonuc = self.c.engelleri_olustur(self.senaryo['engeller'], self.boyutlar)
            self.c.hava_uygula(self.senaryo['hava'])
        except Exception as e:
            self.yaz('uygulanamadı: %s' % e)
            return False
        hatali = [(e, h) for e, h in sonuc if h]
        for e, h in hatali:
            self.yaz('  ! %s (%.1f, %.1f): %s' % (e['tip'], e['x'], e['y'], h))
        self.yaz('senaryo uygulandı: %d/%d engel, hava %s' % (len(sonuc) - len(hatali), len(sonuc), self.senaryo['hava']))
        json.dump(self.boyutlar, open(os.path.join(ONBELLEK, 'boyutlar.json'), 'w'), indent=1)
        for o in list(self.engel_ogeleri):           # gerçek boyutlarla yeniden çiz
            if list(self._boyut(o.veri['tip'])) != [o.rect().width(), o.rect().height()]:
                secili = o.isSelected()
                self.harita.scene().removeItem(o)
                i = self.engel_ogeleri.index(o)
                yeni = EngelOgesi(self, o.veri, self._boyut(o.veri['tip']))
                self.harita.scene().addItem(yeni)
                yeni.setSelected(secili)
                self.engel_ogeleri[i] = yeni
        return True

    def hepsini_baslat(self):
        if self.kopru is not None:
            self.yaz('köprü zaten açık; önce kapatın')
            return
        if self.senaryo_uygula():
            self.kopru_ac()

    # ------------------------------------------------------------ süreçler
    def _surec(self, ad, program, argumanlar, bitince=None):
        p = QtCore.QProcess(self)
        p.setProcessChannelMode(QtCore.QProcess.MergedChannels)
        p.setWorkingDirectory(KOK)
        env = QtCore.QProcessEnvironment.systemEnvironment()
        env.insert('PYTHONUNBUFFERED', '1')
        p.setProcessEnvironment(env)
        p.readyReadStandardOutput.connect(
            lambda: [self.yaz('[%s] %s' % (ad, l)) for l in
                     bytes(p.readAllStandardOutput()).decode('utf-8', 'replace').splitlines() if l.strip()])
        p.finished.connect(lambda kod, _d: (self.yaz('[%s] bitti (kod %s)' % (ad, kod)), bitince and bitince(kod)))
        p.start(program, argumanlar)
        return p

    def sim_baslat(self, hazir=None):
        """Sunucuyu başlatır; hazır olunca bağlanır ve varsa hazir() çağrılır.
        Zaten bir sunucu çalışıyorsa yeniden başlatmak için onay ister."""
        if self.sim is not None:
            self.yaz('sim başlatıcı zaten çalışıyor, bekleyin…')
            return
        mevcut = sunucu_durumu()
        if mevcut:
            c = QtWidgets.QMessageBox.question(
                self, 'Sunucu zaten çalışıyor',
                'Zaten çalışan bir CARLA sunucusu var (%s).\n\nKapatılıp seçili ayarlarla '
                '(%s, %s) yeniden başlatılsın mı?\n"Hayır" derseniz mevcut sunucu kullanılır.' % (
                    mevcut, self.kalite.currentText(), 'ekransız' if self.ekransiz.isChecked() else 'pencereli'),
                QtWidgets.QMessageBox.Yes | QtWidgets.QMessageBox.No | QtWidgets.QMessageBox.Cancel)
            if c == QtWidgets.QMessageBox.Cancel:
                return
            if c == QtWidgets.QMessageBox.No:
                self.baglan()
                if hazir and self.c.bagli:
                    hazir()
                return
            self.sim_durdur(sonra=lambda: self.sim_baslat(hazir))
            return
        arg = [os.path.join(KOK, 'sim', 'sim_baslat.py'), '--kalite', self.kalite.currentText(),
               '--port', str(self.port.value()), '--hava', self.senaryo['hava']]
        if self.ekransiz.isChecked():
            arg.append('--ekransiz')
        self.yaz('simülasyon başlatılıyor (kalite %s, %s)… ilk açılış 1-2 dk sürebilir' % (
            self.kalite.currentText(), 'ekransız' if self.ekransiz.isChecked() else 'pencereli'))
        self.durum.setText('sunucu açılıyor…')
        self.durum.setStyleSheet('color: #c80')

        def bitti(kod):
            self.sim = None
            if kod == 0:
                self.baglan()
                if hazir and self.c.bagli:
                    hazir()
            else:
                self.durum.setText('sunucu açılamadı (log\'a bakın)')
                self.durum.setStyleSheet('color: #c33')
        self.sim = self._surec('sim', sys.executable, arg, bitti)

    def sim_durdur(self, sonra=None):
        if self.kopru is not None:
            self.kopru_kapat()
        if self.kayit_acik:
            self.kayit_ac_kapa()
        self.c.world = None
        self.durum.setText('sunucu kapatılıyor…')
        self.durum.setStyleSheet('color: #c80')
        t0 = time.time()

        def bekle():   # süreç tamamen bitmeden yeni sunucu başlatılamaz (port / pgrep)
            if sunucu_durumu() and time.time() - t0 < 30:
                QtCore.QTimer.singleShot(500, bekle)
                return
            self.durum.setText('bağlı değil · sunucu kapalı')
            self.durum.setStyleSheet('color: #c33')
            self.yaz('sunucu kapandı' if not sunucu_durumu() else 'sunucu 30 sn içinde kapanmadı!')
            if sonra and not sunucu_durumu():
                QtCore.QTimer.singleShot(1000, sonra)
        self._surec('sim', sys.executable, [os.path.join(KOK, 'sim', 'sim_baslat.py'), '--durdur'],
                    lambda kod: bekle())

    def hepsini_kapat(self):
        """Kayıt, ROS köprüsü (aracı siler, senkron modu geri alır), engeller ve yerel sunucu."""
        self.yaz('— hepsi kapatılıyor —')
        if self.kayit_acik:
            self.kayit_ac_kapa()
        self.rviz_kapat()
        if self.kopru is not None:
            self.kopru_kapat()
        if self.sim is not None:              # açılmakta olan sunucu başlatıcısını da durdur
            self.sim.kill()
            self.sim.waitForFinished(2000)
        if self.c.bagli:
            try:
                self.yaz('%d engel kaldırıldı' % self.c.engelleri_temizle())
            except Exception:
                pass
        if sunucu_durumu():
            self.sim_durdur()
        else:
            self.c.world = None
            self.durum.setText('bağlı değil · sunucu kapalı')
            self.durum.setStyleSheet('color: #c33')

    def hepsini_ac(self):
        """Sunucu (gerekirse) -> bağlan -> senaryoyu uygula -> ROS köprüsü."""
        if self.kopru is not None:
            self.yaz('köprü zaten açık')
            return
        uzak = self.host.text() not in ('127.0.0.1', 'localhost')
        if uzak:
            self.baglan()
            if self.c.bagli:
                self.hepsini_baslat()
        else:   # yerel: sunucu yoksa açar, varsa "yeniden başlat / mevcut olanı kullan" sorar
            self.sim_baslat(hazir=self.hepsini_baslat)

    def kopru_ac_kapa(self):
        if self.kopru is None:
            self.kopru_ac()
        else:
            self.kopru_kapat()

    def kopru_ac(self):
        s = self.senaryo
        bp = ARACLAR[s['arac']][1]
        args = ['host:=' + self.host.text(), 'port:=%d' % self.port.value(), 'vehicle:=' + bp,
                'spawn:=%s,%s,%s' % tuple(s['baslangic']), 'target_speed:=%.2f' % float(s['hedef_hiz']),
                'lane:=' + ('true' if self.serit.isChecked() else 'false'),
                'detector:=' + self.dedektor.currentText(), 'show:=' + ('true' if self.goster.isChecked() else 'false'),
                'control:=' + self._kontrol()]
        if self._kontrol() == 'waypoint':
            args += ['rota:=' + self.rota.currentText()]
        self.yaz('ROS köprüsü: calistir.sh ' + ' '.join(args))

        def bitti(kod):
            self.kopru = None
            self._ekleri_kapat()
            self.kopru_dugme.setText('ROS köprüsünü aç')
            self.kopru_dugme.setStyleSheet('font-weight: bold; padding: 6px')
        self.kopru = self._surec('ros', 'bash', [os.path.join(KOK, 'calistir.sh')] + args, bitti)
        self.kumanda_etiket.setText({'kumanda': '🎮 kumanda: START ile kontağı açın',
                                     'waypoint': '📍 waypoint: araç %s rotasını izliyor' % self.rota.currentText(),
                                     'harici': 'harici: köprü araca komut basmıyor'}.get(
            self._kontrol(), 'otonom: şerit takibi aracı sürüyor'))
        if self._bee1_ek('can'):
            self.kumanda_etiket.setText('CAN emülatörü: araç /beemobs/* CAN komutlarıyla sürülür (köprü control:=harici)')
        # köprü aracı oluşturup sensörleri taktıktan sonra; ikisi aynı anda açılınca (30.11 denemesi) düğümler
        # yayın yapmadan kalabildi -> aralıklı aç
        for ad, ms in (('engel', 5000), ('can', 9000)):
            if self._bee1_ek(ad):
                QtCore.QTimer.singleShot(ms, lambda ad=ad: self._ek_ac(ad))
        if self.rviz_ac.isChecked() and getattr(self, 'rviz', None) is None:
            QtCore.QTimer.singleShot(3000, self.rviz_baslat)
        self.kopru_dugme.setText('ROS köprüsünü kapat  (%s)' % ARACLAR[s['arac']][0])
        self.kopru_dugme.setStyleSheet('font-weight: bold; padding: 6px; background: #2a7; color: white')

    def _bee1_ek(self, ad):
        if self.senaryo.get('arac') != 'beemobs':
            return False
        return (self.engel_zinciri if ad == 'engel' else self.can_emu).isChecked()

    def _kontrol(self):
        return 'harici' if self._bee1_ek('can') else self.kontrol.currentData()

    def _ek_ac(self, ad):
        if self.kopru is None or ad in self.ekler:
            return
        self.yaz('Bee1 %s: calistir.sh %s' % ({'engel': 'lidar engel zinciri', 'can': 'CAN emülatörü'}[ad], ad))
        self.ekler[ad] = self._surec(ad, 'bash', [os.path.join(KOK, 'calistir.sh'), ad],
                                     lambda kod, ad=ad: self.ekler.pop(ad, None))

    def _ekleri_kapat(self):
        for ad, p in list(self.ekler.items()):
            try:
                os.kill(int(p.processId()), signal.SIGINT)
            except (OSError, ValueError):
                pass
            if not p.waitForFinished(5000):
                p.kill()
                p.waitForFinished(2000)
            self.ekler.pop(ad, None)

    def kopru_kapat(self):
        p = self.kopru
        if p is None:
            return
        self._ekleri_kapat()           # CAN köprüsü araca komut basmayı köprüden önce bıraksın
        self.yaz('ROS köprüsü kapatılıyor…')
        # ros2 launch SIGINT ile düğümleri düzgün kapatır (köprü senkron modu geri alır, aracı siler)
        os.kill(int(p.processId()), signal.SIGINT)
        if not p.waitForFinished(8000):
            p.terminate()
            if not p.waitForFinished(3000):
                p.kill()

    # ------------------------------------------------------------ RViz (gömülü)
    def rviz_baslat(self):
        if getattr(self, 'rviz', None) is not None:
            self.sekmeler.setCurrentIndex(1)
            return
        self.yaz('RViz açılıyor…')
        self.rviz_durum.setText('RViz açılıyor…')

        def bitti(kod):
            self.rviz = None
            self._rviz_kabi_kaldir()
            self.rviz_durum.setText('RViz kapalı')
        self._eski_rviz = set(self._rviz_pencereleri())     # kapanmakta olan eski RViz'leri gömme
        self.rviz = self._surec('rviz', 'bash', [os.path.join(KOK, 'calistir.sh'), 'rviz'], bitti)
        self._rviz_deneme = 0
        QtCore.QTimer.singleShot(1500, self._rviz_gom)

    def _rviz_pencere(self):
        yeni = [w for w in self._rviz_pencereleri() if w not in getattr(self, '_eski_rviz', set())]
        return yeni[0] if yeni else None

    def _rviz_pencereleri(self):
        """Başlığı '... - RViz' olan X11 pencere kimlikleri."""
        out = []
        try:
            # pencere yöneticisi istemciyi bir çerçeveye sarar -> tüm ağaçta ara; başlık "<config> - RViz"
            out = subprocess.run(['xwininfo', '-root', '-tree'], capture_output=True, text=True, timeout=3).stdout
        except Exception:
            return []
        ids = []
        for satir in out.splitlines():
            satir = satir.strip()
            if ' - RViz"' in satir or satir.split('"')[1:2] == ['RViz']:
                ids.append(int(satir.split()[0], 16))
        return ids

    def _rviz_gom(self):
        if getattr(self, 'rviz', None) is None:
            return
        wid = self._rviz_pencere()
        if wid is None:
            self._rviz_deneme += 1
            if self._rviz_deneme < 40:
                QtCore.QTimer.singleShot(500, self._rviz_gom)
            else:
                self.rviz_durum.setText('RViz ayrı pencerede (gömülemedi)')
            return
        self._rviz_kabi_kaldir()
        self.rviz_pencere = QtGui.QWindow.fromWinId(wid)
        self.rviz_kap = QtWidgets.QWidget.createWindowContainer(self.rviz_pencere, self)
        self.rviz_yer.hide()
        self.rviz_duzen.addWidget(self.rviz_kap, 1)
        self.rviz_durum.setText('RViz açık (gömülü)')
        self.sekmeler.setCurrentIndex(1)
        self.yaz('RViz panele gömüldü')

    def _rviz_kabi_kaldir(self):
        kap = getattr(self, 'rviz_kap', None)
        if kap is not None:
            self.rviz_duzen.removeWidget(kap)
            kap.setParent(None)
            kap.deleteLater()
            self.rviz_kap = None
        self.rviz_yer.show()

    def rviz_kapat(self):
        p = getattr(self, 'rviz', None)
        if p is None:
            return
        os.kill(int(p.processId()), signal.SIGINT)
        if not p.waitForFinished(4000):
            p.kill()
            p.waitForFinished(2000)

    def kayit_ac_kapa(self):
        if not self._bagli_mi():
            return
        try:
            if not self.kayit_acik:
                yol = os.path.join(KAYITLAR, '%s_%s.log' % ((self.senaryo.get('ad') or 'senaryo').replace(' ', '_'),
                                                            time.strftime('%Y%m%d_%H%M%S')))
                self.c.client.start_recorder(yol, True)
                if self.senaryo_yolu:
                    json.dump(self.senaryo, open(yol[:-4] + '_senaryo.json', 'w', encoding='utf-8'),
                              ensure_ascii=False, indent=2)
                self.kayit_acik = True
                self.kayit_dugme.setText('■ Kaydı durdur')
                self.kayit_dugme.setStyleSheet('background: #c33; color: white')
                self.yaz('CARLA kaydı: %s' % yol)
            else:
                self.c.client.stop_recorder()
                self.kayit_acik = False
                self.kayit_dugme.setText('● Kaydı başlat')
                self.kayit_dugme.setStyleSheet('')
                self.yaz('kayıt durduruldu (oynatma: client.replay_file(yol, 0, 0, 0))')
        except Exception as e:
            self.yaz('kayıt hatası: %s' % e)

    # ------------------------------------------------------------ canlı ego
    def canli_guncelle(self):
        if not self.c.bagli:
            return
        try:
            egolar = self.c.ego()
        except Exception:
            return
        gorulen = set()
        for tip, x, y, yaw, aid in egolar:
            gorulen.add(aid)
            o = self.ego_ogeleri.get(aid)
            if o is None:
                o = AracOgesi(QtGui.QColor(255, 60, 60))
                o.setToolTip('%s (id %d)' % (tip, aid))
                self.harita.scene().addItem(o)
                self.ego_ogeleri[aid] = o
            o.setPos(x, y)
            o.setRotation(yaw)
        for aid in list(self.ego_ogeleri):
            if aid not in gorulen:
                self.harita.scene().removeItem(self.ego_ogeleri.pop(aid))

    def closeEvent(self, e):
        if not self._kaybetme_onayi():
            e.ignore()
            return
        if self.kayit_acik:
            try:
                self.c.client.stop_recorder()
            except Exception:
                pass
        if self.kopru is not None:
            self.kopru_kapat()
        self.rviz_kapat()
        e.accept()


def main():
    signal.signal(signal.SIGINT, signal.SIG_DFL)
    app = QtWidgets.QApplication(sys.argv)
    # QApplication sistem yerel ayarını (tr_TR: ondalık virgül) yükler; libcarla OpenDRIVE'ı
    # strtod ile ayrıştırdığı için sayılar bozulur ("s <= road->GetLength()") -> C'ye sabitle
    locale.setlocale(locale.LC_NUMERIC, 'C')
    p = Panel()
    p.show()
    sys.exit(app.exec_())


if __name__ == '__main__':
    main()
