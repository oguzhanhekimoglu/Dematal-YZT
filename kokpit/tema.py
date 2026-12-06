"""Kokpitin gorunus dili: acik tema renkleri, stil sayfasi ve ortak bilesenler.

Bilesenler: Kart (numarali, katlanabilir bolum), Hap (durum: nokta + yazi), Anahtar (ac/kapa),
BilgiDugmesi (i: ne oldugunu anlatan baloncuk), BosDurum (ekran bosken ne yapilacagini soyleyen alan).
"""
from PyQt5 import QtCore, QtGui, QtWidgets

R = {
    'zemin': '#f4f6f8', 'kart': '#ffffff', 'cizgi': '#e1e5ea', 'cizgi2': '#d0d7de',
    'yazi': '#1f2328', 'ikincil': '#57606a', 'soluk': '#8c959f',
    'mavi': '#2563eb', 'mavi_acik': '#e8f0fe', 'mavi_koyu': '#1d4ed8',
    'yesil': '#1a7f37', 'yesil_acik': '#dafbe1', 'sari': '#9a6700', 'sari_acik': '#fff8c5',
    'kirmizi': '#cf222e', 'kirmizi_acik': '#ffebe9', 'turuncu': '#bc4c00', 'turuncu_acik': '#fff1e5',
    'gri_acik': '#eaeef2', 'video': '#1b1f24',
}

# durum -> (renk, acik renk, yazi)
DURUM = {
    'kapali': (R['soluk'], R['gri_acik'], 'Kapalı'),
    'basliyor': (R['sari'], R['sari_acik'], 'Açılıyor'),
    'kapaniyor': (R['sari'], R['sari_acik'], 'Kapanıyor'),
    'calisiyor': (R['yesil'], R['yesil_acik'], 'Çalışıyor'),
    'uyari': (R['turuncu'], R['turuncu_acik'], 'Uyarı'),
    'hata': (R['kirmizi'], R['kirmizi_acik'], 'Hata'),
    'disaridan': (R['mavi'], R['mavi_acik'], 'Dışarıda açık'),
    'yok': (R['soluk'], R['gri_acik'], 'Desteklenmiyor'),
}

STIL = """
* { font-family: "Ubuntu", "Noto Sans", "DejaVu Sans"; }
QMainWindow, QWidget#sayfa, QScrollArea, QScrollArea > QWidget > QWidget { background: %(zemin)s; color: %(yazi)s; }
QWidget { color: %(yazi)s; font-size: 10pt; }
QLabel:disabled, QCheckBox:disabled, QComboBox:disabled, QLineEdit:disabled, QSpinBox:disabled { color: #9aa2ab; }
QFrame#kart:disabled { background: #f6f8fa; border-color: %(cizgi)s; }
QToolTip { background: #ffffff; color: %(yazi)s; border: 1px solid %(cizgi2)s; padding: 8px; border-radius: 6px; }

/* ust serit */
QFrame#ust { background: #ffffff; border-bottom: 1px solid %(cizgi)s; }
QLabel#marka { font-size: 13pt; font-weight: 700; }
QLabel#marka_alt { color: %(ikincil)s; font-size: 9pt; }

/* sol gezinme */
QFrame#gezinme { background: #ffffff; border-right: 1px solid %(cizgi)s; }
QPushButton#gez { text-align: left; padding: 10px 14px; border: none; border-radius: 8px; color: %(ikincil)s;
                  font-size: 10.5pt; background: transparent; }
QPushButton#gez:hover { background: %(gri_acik)s; color: %(yazi)s; }
QPushButton#gez:checked { background: %(mavi_acik)s; color: %(mavi_koyu)s; font-weight: 600; }

/* kartlar */
QFrame#kart { background: %(kart)s; border: 1px solid %(cizgi)s; border-radius: 10px; }
QLabel#kart_baslik { font-size: 11pt; font-weight: 600; }
QLabel#kart_no { background: %(mavi)s; color: white; border-radius: 11px; font-weight: 700; font-size: 9pt; }
QLabel#kart_no[bitti="true"] { background: %(yesil)s; }
QLabel#aciklama { color: %(ikincil)s; font-size: 9pt; }
QLabel#ust_yazi { color: %(soluk)s; font-size: 8.5pt; font-weight: 700; letter-spacing: 0.5px; }
QLabel#deger { font-weight: 600; }
QFrame#ayrac { background: %(cizgi)s; max-height: 1px; min-height: 1px; border: none; }

/* dugmeler */
QPushButton { background: #ffffff; border: 1px solid %(cizgi2)s; border-radius: 7px; padding: 6px 12px; }
QPushButton:hover { background: %(zemin)s; border-color: #afb8c1; }
QPushButton:pressed { background: %(gri_acik)s; }
QPushButton:disabled { color: #a0a8b0; background: #f6f8fa; border-color: %(cizgi)s; }
QPushButton#birincil { background: %(mavi)s; border-color: %(mavi)s; color: white; font-weight: 600; }
QPushButton#birincil:hover { background: %(mavi_koyu)s; }
QPushButton#birincil:disabled { background: #a8c0f5; border-color: #a8c0f5; color: #f0f4ff; }
QPushButton#tehlike { color: %(kirmizi)s; border-color: #f5c2c0; }
QPushButton#tehlike:hover { background: %(kirmizi_acik)s; }
QPushButton#baglanti { border: none; color: %(mavi)s; padding: 2px 0; background: transparent; text-align: left; }
QPushButton#baglanti:hover { text-decoration: underline; }
QPushButton#mod { padding: 10px 6px; font-weight: 600; border-radius: 8px; }
QPushButton#mod:checked { background: %(mavi)s; border-color: %(mavi)s; color: white; }
QPushButton#mod_dur { padding: 10px 6px; font-weight: 600; border-radius: 8px; }
QPushButton#mod_dur:checked { background: %(yazi)s; border-color: %(yazi)s; color: white; }
QToolButton#arac { border: 2px solid %(cizgi)s; border-radius: 10px; padding: 6px; background: #ffffff; font-weight: 600; }
QToolButton#arac:hover { border-color: #afb8c1; }
QToolButton#arac:checked { border-color: %(mavi)s; background: %(mavi_acik)s; }
QToolButton#bilgi { border: 1px solid %(cizgi2)s; border-radius: 9px; color: %(ikincil)s; font-weight: 700;
                    font-size: 8.5pt; background: #ffffff; padding: 0; }
QToolButton#bilgi:hover { background: %(mavi_acik)s; color: %(mavi)s; border-color: %(mavi)s; }

/* girdiler */
QComboBox, QLineEdit, QSpinBox, QDoubleSpinBox { background: #ffffff; border: 1px solid %(cizgi2)s; border-radius: 6px;
    padding: 4px 8px; min-height: 20px; }
QComboBox:focus, QLineEdit:focus, QSpinBox:focus, QDoubleSpinBox:focus { border-color: %(mavi)s; }
QComboBox QAbstractItemView { background: #ffffff; border: 1px solid %(cizgi2)s; selection-background-color: %(mavi_acik)s;
    selection-color: %(yazi)s; }
QCheckBox { spacing: 6px; }
QSlider::groove:horizontal { height: 4px; background: %(cizgi)s; border-radius: 2px; }
QSlider::sub-page:horizontal { background: %(mavi)s; border-radius: 2px; }
QSlider::handle:horizontal { background: #ffffff; border: 2px solid %(mavi)s; width: 14px; height: 14px; margin: -6px 0;
    border-radius: 8px; }
QProgressBar { background: %(gri_acik)s; border: none; border-radius: 4px; max-height: 8px; }
QListWidget, QTreeWidget, QTableWidget { background: #ffffff; border: 1px solid %(cizgi)s; border-radius: 8px;
    alternate-background-color: #f8fafc; }
QListWidget::item:selected, QTreeWidget::item:selected, QTableWidget::item:selected { background: %(mavi_acik)s;
    color: %(yazi)s; }
QHeaderView::section { background: #f6f8fa; border: none; border-bottom: 1px solid %(cizgi)s; padding: 6px;
    font-weight: 600; color: %(ikincil)s; }
QPlainTextEdit#gunluk { background: #ffffff; border: 1px solid %(cizgi)s; border-radius: 8px;
    font-family: "Ubuntu Mono", "DejaVu Sans Mono", monospace; font-size: 9.5pt; color: #24292f; }
QScrollBar:vertical { background: transparent; width: 10px; margin: 2px; }
QScrollBar::handle:vertical { background: #c9d1d9; border-radius: 4px; min-height: 30px; }
QScrollBar::add-line, QScrollBar::sub-line { height: 0; width: 0; }
QScrollBar:horizontal { background: transparent; height: 10px; margin: 2px; }
QScrollBar::handle:horizontal { background: #c9d1d9; border-radius: 4px; min-width: 30px; }
QSplitter::handle { background: transparent; }
QStatusBar { background: #ffffff; border-top: 1px solid %(cizgi)s; color: %(ikincil)s; }
QTabWidget::pane { border: none; }
QTabBar::tab { background: transparent; padding: 7px 14px; color: %(ikincil)s; border: none;
    border-bottom: 2px solid transparent; }
QTabBar::tab:selected { color: %(mavi_koyu)s; border-bottom-color: %(mavi)s; font-weight: 600; }
QMessageBox { background: #ffffff; }
""" % R


def golge(w, bulanik=18, y=2, alfa=22):
    e = QtWidgets.QGraphicsDropShadowEffect(w)
    e.setBlurRadius(bulanik)
    e.setOffset(0, y)
    e.setColor(QtGui.QColor(31, 35, 40, alfa))
    w.setGraphicsEffect(e)


def etiket(metin, ad=None, sar=False):
    l = QtWidgets.QLabel(metin)
    if ad:
        l.setObjectName(ad)
    l.setWordWrap(sar)
    return l


def ayrac():
    f = QtWidgets.QFrame()
    f.setObjectName('ayrac')
    return f


def dugme(metin, ad=None, ipucu=None, tik=None):
    b = QtWidgets.QPushButton(metin)
    if ad:
        b.setObjectName(ad)
    if ipucu:
        b.setToolTip(ipucu)
    if tik:
        b.clicked.connect(tik)
    b.setCursor(QtCore.Qt.PointingHandCursor)
    return b


def yenile_stil(w):
    w.style().unpolish(w)
    w.style().polish(w)


class Hap(QtWidgets.QLabel):
    """Durum hapi: renkli nokta + yazi."""

    def __init__(self, durum='kapali', yazi=None):
        super().__init__()
        self.ayarla(durum, yazi)

    def ayarla(self, durum, yazi=None):
        renk, acik, varsayilan = DURUM.get(durum, DURUM['kapali'])
        self.setText('<span style="color:%s">●</span>&nbsp;%s' % (renk, yazi or varsayilan))
        self.setStyleSheet('QLabel { background: %s; color: %s; border-radius: 10px; padding: 2px 9px; '
                           'font-size: 9pt; font-weight: 600; }' % (acik, R['yazi']))


class BilgiDugmesi(QtWidgets.QToolButton):
    """'i' dugmesi: ustune gelince ya da tiklayinca aciklama baloncugu."""

    def __init__(self, baslik, metin):
        super().__init__()
        self.setObjectName('bilgi')
        self.setText('i')
        self.setFixedSize(18, 18)
        self.setCursor(QtCore.Qt.WhatsThisCursor)
        self.html = '<div style="max-width:380px"><b>%s</b><br><br>%s</div>' % (baslik, metin.replace('\n', '<br>'))
        self.setToolTip(self.html)
        self.clicked.connect(lambda: QtWidgets.QToolTip.showText(QtGui.QCursor.pos(), self.html, self))


class Anahtar(QtWidgets.QAbstractButton):
    """iOS benzeri ac/kapa anahtari."""

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setCheckable(True)
        self.setCursor(QtCore.Qt.PointingHandCursor)
        self.setFixedSize(38, 22)
        self._konum = 0.0
        self._anim = QtCore.QPropertyAnimation(self, b'konum', self)
        self._anim.setDuration(140)
        self.toggled.connect(self._kay)
        self.bekliyor = False

    def _kay(self, acik):
        self._anim.stop()
        self._anim.setEndValue(1.0 if acik else 0.0)
        self._anim.start()

    def konum_al(self):
        return self._konum

    def konum_ver(self, v):
        self._konum = v
        self.update()

    konum = QtCore.pyqtProperty(float, konum_al, konum_ver)

    def sessiz_ayarla(self, acik):
        if acik != self.isChecked():
            self.blockSignals(True)
            self.setChecked(acik)
            self.blockSignals(False)
            self._konum = 1.0 if acik else 0.0
            self.update()

    def paintEvent(self, _e):
        p = QtGui.QPainter(self)
        p.setRenderHint(QtGui.QPainter.Antialiasing)
        k = self._konum
        a = QtGui.QColor(R['cizgi2'])
        b = QtGui.QColor(R['sari'] if self.bekliyor else R['mavi'])
        renk = QtGui.QColor(int(a.red() + (b.red() - a.red()) * k), int(a.green() + (b.green() - a.green()) * k),
                            int(a.blue() + (b.blue() - a.blue()) * k))
        if not self.isEnabled():
            renk = QtGui.QColor('#e6e9ed')
        p.setPen(QtCore.Qt.NoPen)
        p.setBrush(renk)
        p.drawRoundedRect(QtCore.QRectF(0, 0, 38, 22), 11, 11)
        p.setBrush(QtGui.QColor('white'))
        p.drawEllipse(QtCore.QRectF(3 + 16 * k, 3, 16, 16))


class Kart(QtWidgets.QFrame):
    """Baslikli kart. no verilirse numarali adim; katlanabilir=True ise baslige tiklayinca govde gizlenir."""

    def __init__(self, baslik, no=None, aciklama=None, katlanabilir=False):
        super().__init__()
        self.setObjectName('kart')
        golge(self)
        d = QtWidgets.QVBoxLayout(self)
        d.setContentsMargins(16, 14, 16, 14)
        d.setSpacing(10)
        ust = QtWidgets.QHBoxLayout()
        ust.setSpacing(10)
        self.no = None
        if no is not None:
            self.no = etiket(str(no), 'kart_no')
            self.no.setFixedSize(22, 22)
            self.no.setAlignment(QtCore.Qt.AlignCenter)
            ust.addWidget(self.no)
        self.baslik = etiket(baslik, 'kart_baslik')
        ust.addWidget(self.baslik)
        ust.addStretch(1)
        self.sag = QtWidgets.QHBoxLayout()
        self.sag.setSpacing(6)
        ust.addLayout(self.sag)
        self.ok = None
        if katlanabilir:
            self.ok = QtWidgets.QToolButton()
            self.ok.setArrowType(QtCore.Qt.DownArrow)
            self.ok.setAutoRaise(True)
            self.ok.clicked.connect(self.katla)
            ust.addWidget(self.ok)
        d.addLayout(ust)
        if aciklama:
            d.addWidget(etiket(aciklama, 'aciklama', True))
        self.govde = QtWidgets.QWidget()
        self.govde_d = QtWidgets.QVBoxLayout(self.govde)
        self.govde_d.setContentsMargins(0, 0, 0, 0)
        self.govde_d.setSpacing(8)
        d.addWidget(self.govde)

    def ekle(self, w):
        if isinstance(w, QtWidgets.QLayout):
            self.govde_d.addLayout(w)
        else:
            self.govde_d.addWidget(w)
        return w

    def katla(self):
        g = not self.govde.isVisible()
        self.govde.setVisible(g)
        self.ok.setArrowType(QtCore.Qt.DownArrow if g else QtCore.Qt.RightArrow)

    def bitti(self, b):
        """Numarali adim tamamlandiysa numara yerine yesil tik."""
        if self.no is None or self.no.property('bitti') == b:
            return
        if self.no.property('n') is None:
            self.no.setProperty('n', self.no.text())
        self.no.setProperty('bitti', b)
        self.no.setText('✓' if b else self.no.property('n'))
        yenile_stil(self.no)


class Katlanir(QtWidgets.QWidget):
    """'Ayarlar ▸' gibi acilip kapanan alt bolum."""

    def __init__(self, baslik, acik=False):
        super().__init__()
        d = QtWidgets.QVBoxLayout(self)
        d.setContentsMargins(0, 0, 0, 0)
        d.setSpacing(6)
        self.dugme = QtWidgets.QToolButton()
        self.dugme.setText(baslik)
        self.dugme.setToolButtonStyle(QtCore.Qt.ToolButtonTextBesideIcon)
        self.dugme.setAutoRaise(True)
        self.dugme.setCheckable(True)
        self.dugme.setChecked(acik)
        self.dugme.setStyleSheet('QToolButton { border: none; color: %s; font-weight: 600; padding: 2px 0; }' % R['ikincil'])
        self.dugme.setArrowType(QtCore.Qt.DownArrow if acik else QtCore.Qt.RightArrow)
        self.dugme.toggled.connect(self._degis)
        self.dugme.setCursor(QtCore.Qt.PointingHandCursor)
        d.addWidget(self.dugme)
        self.icerik = QtWidgets.QWidget()
        self.form = QtWidgets.QFormLayout(self.icerik)
        self.form.setContentsMargins(4, 0, 0, 0)
        self.form.setLabelAlignment(QtCore.Qt.AlignLeft)
        self.form.setHorizontalSpacing(10)
        self.form.setVerticalSpacing(6)
        self.icerik.setVisible(acik)
        d.addWidget(self.icerik)

    def _degis(self, a):
        self.icerik.setVisible(a)
        self.dugme.setArrowType(QtCore.Qt.DownArrow if a else QtCore.Qt.RightArrow)


class BosDurum(QtWidgets.QWidget):
    """Ekran bosken: baslik + aciklama + (istege bagli) eylem dugmesi."""

    def __init__(self, baslik, aciklama, dugme_yazi=None, tik=None, koyu=False):
        super().__init__()
        d = QtWidgets.QVBoxLayout(self)
        d.addStretch(1)
        renk = '#c9d1d9' if koyu else R['ikincil']
        b = etiket(baslik)
        b.setAlignment(QtCore.Qt.AlignCenter)
        b.setStyleSheet('font-size: 12pt; font-weight: 600; color: %s;' % ('#e6edf3' if koyu else R['yazi']))
        d.addWidget(b)
        a = etiket(aciklama, sar=True)
        a.setAlignment(QtCore.Qt.AlignCenter)
        a.setStyleSheet('color: %s; font-size: 9.5pt;' % renk)
        d.addWidget(a)
        self.dugme = None
        if dugme_yazi:
            self.dugme = dugme(dugme_yazi, 'birincil', tik=tik)
            s = QtWidgets.QHBoxLayout()
            s.addStretch(1)
            s.addWidget(self.dugme)
            s.addStretch(1)
            d.addSpacing(6)
            d.addLayout(s)
        d.addStretch(1)
