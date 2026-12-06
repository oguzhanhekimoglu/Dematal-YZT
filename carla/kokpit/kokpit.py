#!/usr/bin/env python3
"""Demetal-YZT CARLA kokpiti (06.12.2026).

Uc soruyu birbirinden ayirir:
  1) Ne CALISIYOR?   simulator, arac, serit algilama, VSLAM, lokalizasyon, kayit  -> soldaki satirlar
  2) Kim SURUYOR?    Dur / Klavye / Rota (waypoint) / Serit takibi                -> istedigin an degisir
  3) Ne GORUYORUM?   serit, VSLAM, kusbakisi ekranlari (+ istege bagli RTAB-Map, RViz pencereleri)

Her satirdaki isik: gri kapali · sari basliyor/bekliyor · yesil calisiyor (VERI geliyor) · kirmizi hata.
Uzerine gelince ne oldugu ve hangi komutu calistirdigi yazar. Alttaki gunluk, kokpitin calistirdigi
her komutu gosterir: ayni seyi terminalden de yapabilirsin.

Calistirma: carla/kokpit.sh
"""
import os
import signal
import sys
import time

from PyQt5 import QtCore, QtGui, QtWidgets

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import moduller as M  # noqa: E402
from ekranlar import KusbakisiEkrani, SeritEkrani, VslamEkrani  # noqa: E402
from ros_veri import RosIs, Veri  # noqa: E402

ISIK = {'kapali': '#4a5059', 'basliyor': '#d29922', 'kapaniyor': '#d29922', 'calisiyor': '#3fb950',
        'uyari': '#f0883e', 'hata': '#f85149', 'disaridan': '#58a6ff'}

STIL = """
QWidget { background: #15171a; color: #e6e6e6; font-size: 10pt; }
QScrollArea, #sol { background: #1b1e22; border: none; }
QLabel#bolum { color: #8b949e; font-size: 8.5pt; font-weight: bold; letter-spacing: 1px; padding-top: 10px; }
QLabel#kisa { color: #8b949e; font-size: 8.5pt; }
QLabel#baslik { font-weight: bold; }
QFrame#satir { background: #22262b; border-radius: 6px; }
QFrame#satir:hover { background: #282d33; }
QPushButton { background: #2d333b; border: 1px solid #3a414a; border-radius: 5px; padding: 4px 10px; }
QPushButton:hover { background: #363d46; }
QPushButton:disabled { color: #59606a; background: #22262b; border-color: #2a2f35; }
QPushButton#ac { background: #238636; border-color: #2ea043; font-weight: bold; }
QPushButton#ac:hover { background: #2ea043; }
QPushButton#kapat { background: #3a2326; border-color: #6e2b30; color: #ffb1ac; }
QPushButton#mod { padding: 8px 4px; font-weight: bold; text-align: center; }
QPushButton#mod:checked { background: #1f6feb; border-color: #58a6ff; color: white; }
QPushButton#tehlike { background: #3a2326; border-color: #6e2b30; color: #ffb1ac; padding: 7px; }
QComboBox { background: #2d333b; border: 1px solid #3a414a; border-radius: 4px; padding: 2px 6px; }
QComboBox QAbstractItemView { background: #22262b; selection-background-color: #1f6feb; }
QPlainTextEdit { background: #0d1117; color: #9da7b3; border: none; font-family: monospace; font-size: 8.5pt; }
QFrame#ekran { background: #1f2226; border-radius: 6px; }
QLabel#ekranbaslik { font-weight: bold; color: #c9d1d9; padding: 2px 4px; }
QLabel#durum { background: #0d1117; padding: 4px 8px; border-radius: 4px; }
QProgressBar { background: #0d1117; border: none; border-radius: 3px; height: 8px; text-align: center; }
QToolTip { background: #0d1117; color: #e6e6e6; border: 1px solid #3a414a; padding: 6px; }
"""

MODLAR = [
    ('dur', 'Dur', 'Araç el freninde bekler.'),
    ('klavye', 'Klavye', 'Sen sürersin: W gaz · S fren · A/D direksiyon · R geri vites · Boşluk el freni.\n'
                         'Kokpit penceresi seçili (odakta) olmalı.'),
    ('waypoint', 'Rota', 'Araç seçili GEOJSON rotasını kendisi izler (Pure Pursuit + hız PID).\n'
                         'Rota aracın şu anki konumundan planlanır.'),
    ('serit', 'Şerit takibi', 'Araç şerit algılamanın önerdiği direksiyonla gider.\n'
                              '"Şerit algılama" modülü açık olmalı.'),
]


class Satir(QtWidgets.QFrame):
    """Bir modul: isik + baslik + ac/kapat + kisa aciklama."""

    def __init__(self, modul, kokpit, ek=None):
        super().__init__()
        self.m = modul
        self.k = kokpit
        self.setObjectName('satir')
        self.setToolTip('<b>%s</b><br>%s' % (modul.baslik, modul.uzun.replace('\n', '<br>')))
        lay = QtWidgets.QGridLayout(self)
        lay.setContentsMargins(10, 7, 8, 7)
        lay.setHorizontalSpacing(8)
        lay.setVerticalSpacing(2)
        self.isik = QtWidgets.QLabel('●')
        self.isik.setFixedWidth(14)
        lay.addWidget(self.isik, 0, 0)
        b = QtWidgets.QLabel(modul.baslik)
        b.setObjectName('baslik')
        lay.addWidget(b, 0, 1)
        self.dugme = QtWidgets.QPushButton('Aç')
        self.dugme.setFixedWidth(70)
        self.dugme.clicked.connect(self.tikla)
        lay.addWidget(self.dugme, 0, 2)
        self.kisa = QtWidgets.QLabel(modul.kisa)
        self.kisa.setObjectName('kisa')
        self.kisa.setWordWrap(True)
        lay.addWidget(self.kisa, 1, 1, 1, 2)
        self.not_ = QtWidgets.QLabel('')
        self.not_.setObjectName('kisa')
        self.not_.setWordWrap(True)
        self.not_.hide()
        lay.addWidget(self.not_, 2, 1, 1, 2)
        if ek is not None:
            lay.addWidget(ek, 3, 1, 1, 2)
        lay.setColumnStretch(1, 1)

    def tikla(self):
        d = self.m.durum()[0]
        if d in ('calisiyor', 'basliyor', 'uyari'):
            self.k.kapat(self.m)
        else:
            self.k.ac(self.m)

    def tazele(self):
        d, aciklama = self.m.durum()
        self.isik.setStyleSheet('color: %s; font-size: 14pt;' % ISIK[d])
        hazir, neden = self.m.hazir_mi()
        if d in ('calisiyor', 'basliyor', 'uyari'):
            self.dugme.setText('Kapat')
            self.dugme.setObjectName('kapat')
            self.dugme.setEnabled(True)
            self.dugme.setToolTip('')
        elif d == 'kapaniyor':
            self.dugme.setText('…')
            self.dugme.setEnabled(False)
        elif d == 'disaridan':
            self.dugme.setText('Dışarıda')
            self.dugme.setObjectName('')
            self.dugme.setEnabled(False)
            self.dugme.setToolTip('Kokpit dışında (terminalden) başlatılmış; oradan kapat.')
        else:
            self.dugme.setText('Aç')
            self.dugme.setObjectName('ac' if hazir else '')
            self.dugme.setEnabled(hazir)
            self.dugme.setToolTip(neden)
        self.dugme.style().unpolish(self.dugme)
        self.dugme.style().polish(self.dugme)
        metin = aciklama or ('' if hazir or d != 'kapali' else neden)
        self.not_.setText(metin)
        self.not_.setStyleSheet('color: %s;' % (ISIK[d] if d in ('hata', 'uyari', 'basliyor', 'disaridan')
                                                else '#8b949e'))
        self.not_.setVisible(bool(metin))


class EkranCercevesi(QtWidgets.QFrame):
    def __init__(self, ekran, baslik):
        super().__init__()
        self.setObjectName('ekran')
        lay = QtWidgets.QVBoxLayout(self)
        lay.setContentsMargins(6, 4, 6, 6)
        lay.setSpacing(3)
        ust = QtWidgets.QHBoxLayout()
        b = QtWidgets.QLabel(baslik)
        b.setObjectName('ekranbaslik')
        ust.addWidget(b)
        ust.addStretch(1)
        self.ust = ust
        lay.addLayout(ust)
        lay.addWidget(ekran, 1)


class Kokpit(QtWidgets.QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle('Demetal-YZT Kokpit')
        self.veri = Veri()
        self.ros = RosIs(self.veri)
        self.moduller = {}
        for sinif in M.SIRA:
            m = sinif(self)
            self.moduller[m.ad] = m
        self.tuslar = set()
        self.geri_vites = False
        self.istenen_mod = None
        self.yon = 0.0
        self._arayuz()
        self.resize(1600, 950)
        t = QtCore.QTimer(self)
        t.timeout.connect(self.tazele)
        t.start(100)
        t2 = QtCore.QTimer(self)
        t2.timeout.connect(self.klavye_dongusu)
        t2.start(50)
        QtWidgets.QApplication.instance().installEventFilter(self)
        self.gunluk('Kokpit açıldı. Sırayla: 1) CARLA simülatörü → 2) Araç + sensörler → sürüş modu ve modüller.')

    # ================================================================== arayuz
    def _arayuz(self):
        ana = QtWidgets.QSplitter()
        self.setCentralWidget(ana)

        # ---------------- sol: kontrol sutunu
        sol = QtWidgets.QWidget()
        sol.setObjectName('sol')
        sl = QtWidgets.QVBoxLayout(sol)
        sl.setContentsMargins(10, 4, 10, 10)
        sl.setSpacing(6)

        def bolum(metin):
            l = QtWidgets.QLabel(metin.upper())
            l.setObjectName('bolum')
            sl.addWidget(l)

        self.satirlar = []

        bolum('1 · Simülasyon')
        self.hava_kutu = QtWidgets.QComboBox()
        import json
        try:
            ay = json.load(open(os.path.join(M.CARLA, 'sim', 'ayarlar.json')))
            havalar, varsayilan = list(ay['hava_on_ayarlari']), ay['hava']
        except Exception:
            havalar, varsayilan = ['gebze_sabah'], 'gebze_sabah'
        self.hava_kutu.addItems(havalar)
        self.hava_kutu.setCurrentText(varsayilan)
        self.hava_kutu.setToolTip('Hava / gün saati. Simülatör açılırken uygulanır.\n'
                                  'VSLAM ışık testi için: haritayı sabah çıkar, öğle/akşam konum bul.')
        hk = QtWidgets.QWidget()
        hl = QtWidgets.QHBoxLayout(hk)
        hl.setContentsMargins(0, 2, 0, 0)
        hl.addWidget(QtWidgets.QLabel('Hava:'))
        hl.addWidget(self.hava_kutu, 1)
        self._satir('sim', sl, hk)

        bolum('2 · Araç')
        self._satir('kopru', sl)
        b = QtWidgets.QPushButton('⟲  Aracı başlangıca al')
        b.setToolTip('Aracı ilk konumuna ışınlar, sürüşü DUR yapar. Kuşbakışındaki izleri de siler.')
        b.clicked.connect(self.arac_sifirla)
        self.sifirla_dugme = b
        sl.addWidget(b)

        bolum('3 · Kim sürüyor?')
        mk = QtWidgets.QWidget()
        ml = QtWidgets.QGridLayout(mk)
        ml.setContentsMargins(0, 0, 0, 0)
        ml.setSpacing(5)
        self.mod_dugmeleri = {}
        grup = QtWidgets.QButtonGroup(self)
        for i, (ad, etiket, aciklama) in enumerate(MODLAR):
            d = QtWidgets.QPushButton(etiket)
            d.setObjectName('mod')
            d.setCheckable(True)
            d.setToolTip(aciklama)
            d.clicked.connect(lambda _c, a=ad: self.mod_sec(a))
            grup.addButton(d)
            ml.addWidget(d, i // 2, i % 2)
            self.mod_dugmeleri[ad] = d
        sl.addWidget(mk)
        self.mod_bilgi = QtWidgets.QLabel('')
        self.mod_bilgi.setObjectName('kisa')
        self.mod_bilgi.setWordWrap(True)
        sl.addWidget(self.mod_bilgi)
        # rota secimi + klavye gostergesi
        rk = QtWidgets.QWidget()
        rl = QtWidgets.QHBoxLayout(rk)
        rl.setContentsMargins(0, 0, 0, 0)
        rl.addWidget(QtWidgets.QLabel('Rota:'))
        self.rota_kutu = QtWidgets.QComboBox()
        self.rota_kutu.addItems(M.rotalar())
        if 'ucuncutur' in M.rotalar():
            self.rota_kutu.setCurrentText('ucuncutur')
        self.rota_kutu.setToolTip('carla/ros2_ws/src/demetal_lane/rotalar/*.geojson\n'
                                  'ucuncutur: baştan sona sorunsuz (150 m). birincitur: haritadaki kopuklukta takılır.')
        self.rota_kutu.currentTextChanged.connect(self._rota_degisti)
        rl.addWidget(self.rota_kutu, 1)
        sl.addWidget(rk)
        self.klavye_kutu = QtWidgets.QWidget()
        kl = QtWidgets.QGridLayout(self.klavye_kutu)
        kl.setContentsMargins(0, 0, 0, 0)
        self.cubuk = {}
        for i, (ad, renk) in enumerate((('gaz', '#3fb950'), ('fren', '#f85149'), ('direksiyon', '#58a6ff'))):
            kl.addWidget(QtWidgets.QLabel(ad), i, 0)
            c = QtWidgets.QProgressBar()
            c.setRange(-100 if ad == 'direksiyon' else 0, 100)
            c.setTextVisible(False)
            c.setStyleSheet('QProgressBar::chunk { background: %s; border-radius: 3px; }' % renk)
            kl.addWidget(c, i, 1)
            self.cubuk[ad] = c
        self.vites_etiket = QtWidgets.QLabel('')
        kl.addWidget(self.vites_etiket, 3, 0, 1, 2)
        sl.addWidget(self.klavye_kutu)
        self.klavye_kutu.hide()

        bolum('4 · Çalışan parçalar')
        # VSLAM: mod secimi
        vk = QtWidgets.QWidget()
        vl = QtWidgets.QHBoxLayout(vk)
        vl.setContentsMargins(0, 2, 0, 0)
        self.vslam_kutu = QtWidgets.QComboBox()
        self.vslam_kutu.setToolTip('Yeni harita: parkuru gezerek harita çıkar.\n'
                                   'Kayıtlı harita: o haritada "neredeyim?" (yarış günü modu).')
        self._haritalari_doldur()
        vl.addWidget(self.vslam_kutu, 1)
        for ad in ('serit',):
            self._satir(ad, sl)
        self._satir('vslam', sl, vk)
        for ad in ('lokalizasyon', 'kayit'):
            self._satir(ad, sl)

        bolum('5 · Ek pencereler (isteğe bağlı)')
        for ad in ('rtabmap_viz', 'rviz'):
            self._satir(ad, sl)

        sl.addStretch(1)
        b = QtWidgets.QPushButton('■  Hepsini kapat')
        b.setObjectName('tehlike')
        b.setToolTip('Bütün modülleri ve CARLA\'yı kapatır.')
        b.clicked.connect(lambda: self.hepsini_kapat(sim_de=True))
        sl.addWidget(b)

        kaydir = QtWidgets.QScrollArea()
        kaydir.setWidget(sol)
        kaydir.setWidgetResizable(True)
        kaydir.setHorizontalScrollBarPolicy(QtCore.Qt.ScrollBarAlwaysOff)
        kaydir.setMinimumWidth(380)
        kaydir.setMaximumWidth(470)
        ana.addWidget(kaydir)

        # ---------------- sag: ekranlar
        sag = QtWidgets.QWidget()
        rl = QtWidgets.QVBoxLayout(sag)
        rl.setContentsMargins(8, 8, 8, 8)
        rl.setSpacing(8)
        self.serit_ekran = SeritEkrani(self.veri)
        self.vslam_ekran = VslamEkrani(self.veri)
        self.kus_ekran = KusbakisiEkrani(self.veri)
        ust = QtWidgets.QSplitter(QtCore.Qt.Horizontal)
        self.e_serit = EkranCercevesi(self.serit_ekran, 'Şerit algılama (ön kamera)')
        self.e_vslam = EkranCercevesi(self.vslam_ekran, 'Visual SLAM (ZED sol göz)')
        ust.addWidget(self.e_serit)
        ust.addWidget(self.e_vslam)
        self.e_kus = EkranCercevesi(self.kus_ekran, 'Kuşbakışı: rota · gerçek · VSLAM · EKF')
        b = QtWidgets.QPushButton('İzleri sil')
        b.setToolTip('Çizilen yolları ve hizalamaları sıfırlar.')
        b.clicked.connect(self.kus_ekran.sifirla)
        self.e_kus.ust.addWidget(b)
        dikey = QtWidgets.QSplitter(QtCore.Qt.Vertical)
        dikey.addWidget(ust)
        dikey.addWidget(self.e_kus)
        dikey.setSizes([420, 480])
        rl.addWidget(dikey, 1)
        # ekran gizle/goster
        gl = QtWidgets.QHBoxLayout()
        gl.addWidget(QtWidgets.QLabel('Ekranlar:'))
        for etiket, cerceve in (('Şerit', self.e_serit), ('VSLAM', self.e_vslam), ('Kuşbakışı', self.e_kus)):
            c = QtWidgets.QCheckBox(etiket)
            c.setChecked(True)
            c.toggled.connect(cerceve.setVisible)
            gl.addWidget(c)
        gl.addStretch(1)
        self.durum_cubugu = QtWidgets.QLabel('')
        self.durum_cubugu.setObjectName('durum')
        gl.addWidget(self.durum_cubugu)
        rl.addLayout(gl)
        self.gunluk_kutu = QtWidgets.QPlainTextEdit()
        self.gunluk_kutu.setReadOnly(True)
        self.gunluk_kutu.setMaximumBlockCount(400)
        self.gunluk_kutu.setFixedHeight(110)
        self.gunluk_kutu.setToolTip('Kokpitin yaptığı her şey ve çalıştırdığı komutlar. Modül günlükleri: carla/veri/loglar/kokpit_*.log')
        rl.addWidget(self.gunluk_kutu)
        ana.addWidget(sag)
        ana.setStretchFactor(1, 1)

    def _satir(self, ad, lay, ek=None):
        s = Satir(self.moduller[ad], self, ek)
        self.satirlar.append(s)
        lay.addWidget(s)

    def _haritalari_doldur(self):
        self.vslam_kutu.blockSignals(True)
        self.vslam_kutu.clear()
        self.vslam_kutu.addItem('Yeni harita çıkar', None)
        for h in M.haritalar():
            self.vslam_kutu.addItem('Konum bul: ' + os.path.basename(h), h)
        self.vslam_kutu.blockSignals(False)

    # ================================================================== kokpit -> moduller
    def hava(self):
        return self.hava_kutu.currentText()

    def rota(self):
        return self.rota_kutu.currentText()

    def vslam_harita(self):
        return self.vslam_kutu.currentData()

    def vslam_basladi(self, db, konum_bul):
        with self.veri.lock:
            self.veri.vslam.sifirla()
            self.veri.hizalama_dosyasi = db + '.hizalama.json'
            self.veri.hizalama_yukle = konum_bul
            self.veri.son_eslesme = None
            self.veri.eslesme_sayisi = 0
        self.vslam_ekran.harita_modu = konum_bul

    def gunluk(self, metin):
        self.gunluk_kutu.appendPlainText(time.strftime('[%H:%M:%S] ') + metin)

    def ac(self, m):
        hazir, neden = m.hazir_mi()
        if not hazir:
            self.gunluk('%s açılamadı: %s' % (m.baslik, neden))
            return
        if m.ad == 'lokalizasyon' and self.veri.hiz > 0.2:
            self.gunluk('UYARI: araç hareket ederken lokalizasyon açıldı; IMU sapması ve GPS kalibrasyonu '
                        'araç dururken ölçülür. Doğrusu: Dur modu → aç → ~10 s bekle → sür.')
        try:
            komut = m.ac()
        except Exception as e:
            self.gunluk('%s açılamadı: %s' % (m.baslik, e))
            return
        self.gunluk('%s başlatılıyor:\n    $ %s' % (m.baslik, komut))

    def kapat(self, m):
        # once ona bagli olanlari kapat
        for b in self.moduller.values():
            if m.ad in b.bagimli and b.durum()[0] in ('calisiyor', 'basliyor', 'uyari'):
                self.kapat(b)
        m.kapat()
        self.gunluk('%s kapatılıyor.' % m.baslik)
        if m.ad == 'vslam':
            QtCore.QTimer.singleShot(3000, self._haritalari_doldur)
        if m.ad == 'kayit' and m.klasor:
            self.gunluk('    kayıt: %s' % m.klasor)

    def hepsini_kapat(self, sim_de=False):
        for ad in reversed(list(self.moduller)):
            m = self.moduller[ad]
            if ad == 'sim':
                continue
            if m.s.calisiyor():
                m.kapat()
        if sim_de and M.port_acik():
            QtCore.QTimer.singleShot(4000, self.moduller['sim'].kapat)
            self.gunluk('Her şey kapatılıyor (CARLA 4 s sonra).')

    # ================================================================== surus
    def mod_sec(self, ad):
        if not self.veri.taze('kopru'):
            self.gunluk('Önce "Araç + sensörler"i aç.')
            return
        istek = 'waypoint:' + self.rota() if ad == 'waypoint' else ad
        if ad == 'serit' and self.moduller['serit'].durum()[0] not in ('calisiyor', 'disaridan'):
            self.gunluk('UYARI: şerit algılama kapalı; araç komut alamayıp fren yapacak. Önce "Şerit algılama"yı aç.')
        self.istenen_mod = ad
        self.ros.dugum.mod_iste(istek)
        self.gunluk('Sürüş modu isteği: %s' % istek)
        self.tuslar.clear()

    def _rota_degisti(self, _r):
        if self.veri.mod == 'waypoint':
            self.mod_sec('waypoint')

    def arac_sifirla(self):
        self.ros.dugum.sifirla()
        self.kus_ekran.sifirla()
        self.gunluk('Araç başlangıca alındı (mod DUR).')

    def eventFilter(self, nesne, e):
        if e.type() in (QtCore.QEvent.KeyPress, QtCore.QEvent.KeyRelease) and self.veri.mod == 'klavye' \
                and self.isActiveWindow() and not isinstance(QtWidgets.QApplication.focusWidget(),
                                                             (QtWidgets.QComboBox, QtWidgets.QLineEdit)):
            if e.isAutoRepeat():
                return True
            k = e.key()
            if e.type() == QtCore.QEvent.KeyPress:
                if k == QtCore.Qt.Key_R:
                    self.geri_vites = not self.geri_vites
                else:
                    self.tuslar.add(k)
            else:
                self.tuslar.discard(k)
            return True
        return super().eventFilter(nesne, e)

    def klavye_dongusu(self):
        if self.veri.mod != 'klavye':
            self.tuslar.clear()
            return
        if not self.isActiveWindow():
            self.tuslar.clear()
        T = self.tuslar
        Q = QtCore.Qt
        gaz = 0.55 if (Q.Key_W in T or Q.Key_Up in T) else 0.0
        fren = 1.0 if (Q.Key_S in T or Q.Key_Down in T) else 0.0
        hedef = (-0.75 if (Q.Key_A in T or Q.Key_Left in T) else 0.0) + \
                (0.75 if (Q.Key_D in T or Q.Key_Right in T) else 0.0)
        self.yon += max(-0.1, min(0.1, hedef - self.yon))      # direksiyonu yumusak cevir
        el = 1.0 if Q.Key_Space in T else 0.0
        self.ros.dugum.klavye_gonder(gaz, fren, self.yon, 1.0 if self.geri_vites else 0.0, el)
        self.cubuk['gaz'].setValue(int(gaz * 100))
        self.cubuk['fren'].setValue(int(fren * 100))
        self.cubuk['direksiyon'].setValue(int(self.yon * 100))
        self.vites_etiket.setText('vites: %s%s' % ('GERİ' if self.geri_vites else 'İLERİ',
                                                   '   · EL FRENİ' if el else ''))

    # ================================================================== periyodik
    def tazele(self):
        for s in self.satirlar:
            s.m.s.bekcilik()
            if hasattr(s.m, 'durdurucu'):
                s.m.durdurucu.bekcilik()
            onceki = getattr(s, '_onceki', None)
            s.tazele()
            d = s.m.durum()[0]
            if d != onceki:
                s._onceki = d
                if d == 'hata':
                    self.gunluk('HATA: %s durdu. Günlüğün sonu (%s):\n%s' % (
                        s.m.baslik, s.m.s.log_yolu, s.m.s.log_sonu(8)))
                elif d == 'calisiyor' and onceki in ('basliyor', None, 'kapali'):
                    self.gunluk('%s hazır.' % s.m.baslik)
        kopru = self.veri.taze('kopru')
        mod = self.veri.mod if kopru else None
        for ad, d in self.mod_dugmeleri.items():
            d.setEnabled(kopru)
            d.setChecked(ad == mod)
        self.sifirla_dugme.setEnabled(kopru)
        if mod:
            aciklama = dict((a, c) for a, _, c in MODLAR)[mod]
            self.mod_bilgi.setText(aciklama)
        else:
            self.mod_bilgi.setText('Araç açık değil.' if not kopru else '')
        self.klavye_kutu.setVisible(mod == 'klavye')
        self.serit_ekran.guncelle()
        self.vslam_ekran.guncelle()
        self.kus_ekran.guncelle()
        # durum cubugu
        parca = []
        if kopru:
            parca.append('<b>%.1f km/h</b>' % (self.veri.hiz * 3.6))
            parca.append('mod: <b>%s</b>' % {'dur': 'DUR', 'klavye': 'KLAVYE', 'waypoint': 'ROTA',
                                             'serit': 'ŞERİT'}.get(mod, mod or '?'))
        if self.veri.taze('vslam'):
            parca.append('VSLAM %.0f Hz' % self.veri.vo_hz)
        k = self.moduller['kayit']
        if k.s.calisiyor() and k.klasor:
            parca.append('<span style="color:#f85149">● kayıt %.0f MB</span>' % (M.klasor_boyutu(k.klasor) / 1e6))
        self.durum_cubugu.setText(' · '.join(parca) or 'hazır değil')

    def closeEvent(self, e):
        calisan = [m for m in self.moduller.values() if m.s.calisiyor()] or M.port_acik()
        if calisan:
            c = QtWidgets.QMessageBox.question(
                self, 'Kokpiti kapat', 'Açık parçalar var. Hepsini (CARLA dahil) kapatayım mı?\n\n'
                'Evet: her şeyi kapat · Hayır: açık bırak, sadece kokpiti kapat',
                QtWidgets.QMessageBox.Yes | QtWidgets.QMessageBox.No | QtWidgets.QMessageBox.Cancel)
            if c == QtWidgets.QMessageBox.Cancel:
                e.ignore()
                return
            if c == QtWidgets.QMessageBox.Yes:
                self.hepsini_kapat(sim_de=False)
                bitis = time.time() + 14
                while any(m.s.calisiyor() for m in self.moduller.values()) and time.time() < bitis:
                    for m in self.moduller.values():
                        m.s.bekcilik()
                    QtWidgets.QApplication.processEvents()
                    time.sleep(0.1)
                if M.port_acik():
                    self.moduller['sim'].kapat()
        self.ros.kapat()
        e.accept()


def main():
    signal.signal(signal.SIGINT, signal.SIG_DFL)
    uyg = QtWidgets.QApplication(sys.argv)
    uyg.setStyle('Fusion')
    uyg.setStyleSheet(STIL)
    k = Kokpit()
    k.show()
    sys.exit(uyg.exec_())


if __name__ == '__main__':
    main()
