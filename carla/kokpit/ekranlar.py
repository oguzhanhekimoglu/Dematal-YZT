"""Kokpit ekranlari: serit goruntusu, VSLAM (kamera + noktalar + durum), kusbakisi harita."""
import math
import time

import cv2
import numpy as np
from PyQt5 import QtCore, QtGui, QtWidgets

RENK = {
    'zemin': QtGui.QColor('#15171a'), 'panel': QtGui.QColor('#1f2226'), 'yazi': QtGui.QColor('#e6e6e6'),
    'soluk': QtGui.QColor('#8b949e'), 'izgara': QtGui.QColor('#262a30'),
    'rota': QtGui.QColor('#6e7681'), 'gercek': QtGui.QColor('#3fb950'), 'vslam': QtGui.QColor('#4f8cff'),
    'ekf': QtGui.QColor('#f0883e'), 'kirmizi': QtGui.QColor('#f85149'), 'sari': QtGui.QColor('#d29922'),
}


def np_qimage(a):
    """gri ya da BGR numpy -> QImage (kopya)."""
    if a.ndim == 2:
        h, w = a.shape
        return QtGui.QImage(a.data, w, h, a.strides[0], QtGui.QImage.Format_Grayscale8).copy()
    h, w, _ = a.shape
    rgb = cv2.cvtColor(a, cv2.COLOR_BGR2RGB)
    return QtGui.QImage(rgb.data, w, h, rgb.strides[0], QtGui.QImage.Format_RGB888).copy()


class Ekran(QtWidgets.QWidget):
    """Baslikli, bos iken ipucu gosteren temel ekran."""

    def __init__(self, baslik, ipucu):
        super().__init__()
        self.baslik = baslik
        self.ipucu = ipucu
        self.setMinimumSize(280, 180)

    def bos_ciz(self, p, metin=None):
        p.setPen(RENK['soluk'])
        f = p.font()
        f.setPointSize(11)
        p.setFont(f)
        p.drawText(self.rect().adjusted(20, 20, -20, -20), QtCore.Qt.AlignCenter | QtCore.Qt.TextWordWrap,
                   metin or self.ipucu)

    def resim_alani(self, iw, ih):
        r = self.rect()
        o = min(r.width() / iw, r.height() / ih)
        w, h = iw * o, ih * o
        return QtCore.QRectF((r.width() - w) / 2, (r.height() - h) / 2, w, h), o


def rozet(p, x, y, metin, renk, buyuk=False):
    f = p.font()
    f.setPointSize(13 if buyuk else 9)
    f.setBold(True)
    p.setFont(f)
    fm = QtGui.QFontMetrics(f)
    w, h = fm.horizontalAdvance(metin) + 16, fm.height() + 6
    p.setPen(QtCore.Qt.NoPen)
    p.setBrush(renk)
    p.drawRoundedRect(QtCore.QRectF(x, y, w, h), 5, 5)
    p.setPen(QtGui.QColor('#0d1117') if renk.lightness() > 120 else QtGui.QColor('white'))
    p.drawText(QtCore.QRectF(x, y, w, h), QtCore.Qt.AlignCenter, metin)
    return w


def yazi_kutusu(p, x, y, satirlar):
    f = p.font()
    f.setPointSize(9)
    f.setBold(False)
    p.setFont(f)
    fm = QtGui.QFontMetrics(f)
    w = max(fm.horizontalAdvance(s) for s, _ in satirlar) + 14
    h = fm.height() * len(satirlar) + 8
    p.setPen(QtCore.Qt.NoPen)
    p.setBrush(QtGui.QColor(0, 0, 0, 170))
    p.drawRoundedRect(QtCore.QRectF(x, y, w, h), 4, 4)
    for i, (s, renk) in enumerate(satirlar):
        p.setPen(renk)
        p.drawText(QtCore.QPointF(x + 7, y + 4 + fm.ascent() + i * fm.height()), s)


# ------------------------------------------------------------------------------- serit
class SeritEkrani(Ekran):
    def __init__(self, veri):
        super().__init__('Şerit algılama', 'Şerit algılama kapalı.\nSoldan "Şerit algılama"yı aç.')
        self.v = veri
        self.resim = None
        self._son_jpg = None

    def guncelle(self):
        with self.v.lock:
            jpg = self.v.serit_jpg
            taze = self.v.taze('serit')
        if not taze:
            if self.resim is not None:
                self.resim = None
                self.update()
            return
        if jpg is not self._son_jpg:
            self._son_jpg = jpg
            a = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_COLOR)
            if a is not None:
                self.resim = np_qimage(a)
                self.update()

    def paintEvent(self, _e):
        p = QtGui.QPainter(self)
        p.fillRect(self.rect(), RENK['zemin'])
        if self.resim is None:
            self.bos_ciz(p)
            return
        alan, _ = self.resim_alani(self.resim.width(), self.resim.height())
        p.drawImage(alan, self.resim)


# ------------------------------------------------------------------------------- VSLAM
class VslamEkrani(Ekran):
    def __init__(self, veri):
        super().__init__('Visual SLAM', 'Visual SLAM kapalı.\nSoldan "Visual SLAM"i aç.\n\n'
                                        'Burada ZED sol kamerası, takip edilen noktalar\n'
                                        '(yeşil: eşleşti, sarı: eşleşmedi) ve durum görünecek.')
        self.v = veri
        self.resim = None
        self.oi = None
        self.harita_modu = False

    def guncelle(self):
        with self.v.lock:
            oi = self.v.odom_info
            taze = self.v.taze('vslam')
            kamera = self.v.taze('kamera')
            sol = list(self.v.sol)
            self.hz = self.v.vo_hz
            self.son_eslesme = self.v.son_eslesme
            self.eslesme_sayisi = self.v.eslesme_sayisi
        self.aktif = taze
        self.oi = oi if taze else None
        if not taze or not sol:
            self.resim = None
            self.update()
            return
        # noktalar hangi kareden cikarildiysa onu goster (zaman eslestirme)
        hedef = oi['t'] if oi else sol[-1][0]
        t, g = min(sol, key=lambda s: abs(s[0] - hedef))
        self.resim = np_qimage(g)
        self.kare_t = t
        self.update()

    def paintEvent(self, _e):
        p = QtGui.QPainter(self)
        p.setRenderHint(QtGui.QPainter.Antialiasing)
        p.fillRect(self.rect(), RENK['zemin'])
        if self.resim is None:
            self.bos_ciz(p)
            return
        alan, o = self.resim_alani(self.resim.width(), self.resim.height())
        p.drawImage(alan, self.resim)
        oi = self.oi
        if oi:
            for x, y, inl in oi['noktalar']:
                p.setPen(QtCore.Qt.NoPen)
                p.setBrush(RENK['gercek'] if inl else RENK['sari'])
                r = 3.0 if inl else 2.0
                p.drawEllipse(QtCore.QPointF(alan.x() + x * o, alan.y() + y * o), r, r)
        x0, y0 = alan.x() + 8, alan.y() + 8
        if oi is None:
            rozet(p, x0, y0, 'BEKLENİYOR', RENK['sari'], True)
            return
        if oi['kayip']:
            rozet(p, x0, y0, '● KAYIP', RENK['kirmizi'], True)
        else:
            rozet(p, x0, y0, '● İZLİYOR', RENK['gercek'], True)
        mod = 'Haritada konum bul' if self.harita_modu else 'Yeni harita çıkarılıyor'
        satir = [
            (mod, RENK['yazi']),
            ('eşleşen nokta %d / %d özellik' % (oi['inlier'], oi['ozellik']), RENK['yazi']),
            ('%.1f Hz · %.0f ms/kare' % (self.hz, oi['sure_ms']), RENK['soluk']),
            ('yerel harita %d nokta' % oi['yerel_harita'], RENK['soluk']),
        ]
        if self.son_eslesme:
            satir.append(('son %s %.0f s önce (%d)' % ('eşleşme' if self.harita_modu else 'döngü kapatma',
                                                     time.time() - self.son_eslesme, self.eslesme_sayisi),
                          RENK['gercek']))
        else:
            satir.append(('henüz %s yok' % ('harita eşleşmesi' if self.harita_modu else 'döngü kapatma'),
                          RENK['soluk']))
        yazi_kutusu(p, x0, y0 + 34, satir)


# ------------------------------------------------------------------------------- kusbakisi
class KusbakisiEkrani(Ekran):
    def __init__(self, veri):
        super().__init__('Kuşbakışı', 'Araç bekleniyor.\nSoldan "CARLA" ve "Araç + sensörler"i aç.')
        self.v = veri
        self.olcek = 4.0          # px / m
        self.merkez = None        # dunya (x, y)
        self.takip = True
        self.surukle = None
        self.setMouseTracking(True)

    def sifirla(self):
        with self.v.lock:
            self.v.gt.clear()
            self.v.vslam.sifirla()
            self.v.ekf.sifirla()
        self.update()

    def guncelle(self):
        self.update()

    # --- dunya <-> ekran
    def ekrana(self, x, y):
        cx, cy = self.merkez
        return QtCore.QPointF(self.width() / 2 + (x - cx) * self.olcek, self.height() / 2 - (y - cy) * self.olcek)

    def wheelEvent(self, e):
        k = 1.2 if e.angleDelta().y() > 0 else 1 / 1.2
        self.olcek = max(0.3, min(60.0, self.olcek * k))
        self.update()

    def mousePressEvent(self, e):
        self.surukle = (e.pos(), self.merkez)
        self.takip = False

    def mouseMoveEvent(self, e):
        if self.surukle and e.buttons() and self.surukle[1] is not None:
            d = e.pos() - self.surukle[0]
            mx, my = self.surukle[1]
            self.merkez = (mx - d.x() / self.olcek, my + d.y() / self.olcek)
            self.update()

    def mouseReleaseEvent(self, _e):
        self.surukle = None

    def mouseDoubleClickEvent(self, _e):
        self.takip = True
        self.update()

    def _cizgi(self, p, noktalar, renk, kalinlik):
        if len(noktalar) < 2:
            return
        adim = max(1, len(noktalar) // 4000)
        yol = QtGui.QPainterPath(self.ekrana(*noktalar[0]))
        for q in noktalar[adim::adim]:
            yol.lineTo(self.ekrana(*q))
        yol.lineTo(self.ekrana(*noktalar[-1]))
        kalem = QtGui.QPen(renk, kalinlik)
        kalem.setCapStyle(QtCore.Qt.RoundCap)
        kalem.setJoinStyle(QtCore.Qt.RoundJoin)
        p.setPen(kalem)
        p.setBrush(QtCore.Qt.NoBrush)
        p.drawPath(yol)

    def paintEvent(self, _e):
        p = QtGui.QPainter(self)
        p.setRenderHint(QtGui.QPainter.Antialiasing)
        p.fillRect(self.rect(), RENK['zemin'])
        with self.v.lock:
            gt = [(a[1], a[2]) for a in self.v.gt]
            arac = self.v.gt[-1] if self.v.gt else None
            rota = None if self.v.rota is None else self.v.rota.copy()
            vs = list(self.v.vslam.noktalar)
            vs_hata, vs_son = self.v.vslam.hata, self.v.vslam.son
            ek = list(self.v.ekf.noktalar)
            ek_hata, ek_son, ek_kaynak = self.v.ekf.hata, self.v.ekf.son, self.v.ekf_kaynak
            wp = dict(self.v.wp)
        if arac is None and rota is None:
            self.bos_ciz(p)
            return
        if self.takip or self.merkez is None:
            self.merkez = (arac[1], arac[2]) if arac else tuple(rota[0])
        # izgara (10 m)
        p.setPen(QtGui.QPen(RENK['izgara'], 1))
        adim = 10.0 if self.olcek > 2 else 50.0
        cx, cy = self.merkez
        yw, yh = self.width() / self.olcek / 2, self.height() / self.olcek / 2
        x = math.floor((cx - yw) / adim) * adim
        while x < cx + yw:
            a, b = self.ekrana(x, cy - yh), self.ekrana(x, cy + yh)
            p.drawLine(a, b)
            x += adim
        y = math.floor((cy - yh) / adim) * adim
        while y < cy + yh:
            a, b = self.ekrana(cx - yw, y), self.ekrana(cx + yw, y)
            p.drawLine(a, b)
            y += adim
        if rota is not None:
            self._cizgi(p, [tuple(q) for q in rota], RENK['rota'], max(3.0, 2.2 * self.olcek * 0.6))
        self._cizgi(p, ek, RENK['ekf'], 2.0)
        self._cizgi(p, vs, RENK['vslam'], 2.0)
        self._cizgi(p, gt, RENK['gercek'], 2.0)
        for son, renk in ((ek_son, RENK['ekf']), (vs_son, RENK['vslam'])):
            if son:
                p.setPen(QtCore.Qt.NoPen)
                p.setBrush(renk)
                p.drawEllipse(self.ekrana(son[1], son[2]), 4, 4)
        if arac:
            self._arac(p, arac[1], arac[2], arac[3])
        # lejant + canli hata
        satir = [('— rota', RENK['rota']), ('— gerçek konum (CARLA)', RENK['gercek'])]
        satir.append(('— VSLAM' + ('   hata %.2f m' % vs_hata if vs_hata is not None else '   (kapalı)'),
                      RENK['vslam']))
        satir.append(('— EKF %s' % (ek_kaynak or '') + ('   hata %.2f m' % ek_hata if ek_hata is not None
                                                        else '   (kapalı)'), RENK['ekf']))
        if wp:
            satir.append(('rota: kalan %.0f m · yanal %+.2f m%s' % (
                wp.get('kalan_m', 0), wp.get('yanal_hata_m', 0), ' · BİTTİ' if wp.get('bitti') else ''),
                RENK['yazi']))
        yazi_kutusu(p, 8, 8, satir)
        # olcek cubugu
        m = 10.0 if self.olcek > 2 else 50.0
        x0, y0 = 14, self.height() - 16
        p.setPen(QtGui.QPen(RENK['yazi'], 2))
        p.drawLine(QtCore.QPointF(x0, y0), QtCore.QPointF(x0 + m * self.olcek, y0))
        p.drawText(QtCore.QPointF(x0, y0 - 5), '%.0f m' % m)
        p.setPen(RENK['soluk'])
        f = p.font()
        f.setPointSize(8)
        p.setFont(f)
        p.drawText(self.rect().adjusted(0, 0, -8, -6), QtCore.Qt.AlignRight | QtCore.Qt.AlignBottom,
                   'tekerlek: yakınlaş · sürükle: kaydır · çift tık: araca dön' +
                   ('' if self.takip else '  (takip kapalı)'))

    def _arac(self, p, x, y, th):
        c, s = math.cos(th), math.sin(th)
        boy, en = 2.1, 1.2
        kose = [(boy, 0), (-0.3, en / 2), (-0.3, -en / 2)]
        poly = QtGui.QPolygonF([self.ekrana(x + c * a - s * b, y + s * a + c * b) for a, b in kose])
        p.setPen(QtGui.QPen(QtGui.QColor('white'), 1.5))
        p.setBrush(RENK['gercek'])
        if self.olcek < 3:      # uzaktayken de gorunsun
            p.drawEllipse(self.ekrana(x, y), 6, 6)
        else:
            p.drawPolygon(poly)
