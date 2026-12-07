"""Kokpit ekranlari: serit goruntusu, VSLAM (kamera + noktalar + durum), kusbakisi harita."""
import json
import math
import os
import time

import cv2
import numpy as np
from PyQt5 import QtCore, QtGui, QtWidgets

# kamera ekranlari koyu (goruntu one ciksin), kusbakisi acik tema
RENK = {
    'zemin': QtGui.QColor('#1b1f24'), 'yazi': QtGui.QColor('#f0f3f6'), 'soluk': QtGui.QColor('#9da7b3'),
    'gercek': QtGui.QColor('#2da44e'), 'kirmizi': QtGui.QColor('#e5534b'), 'sari': QtGui.QColor('#d4a72c'),
}
ACIK = {
    'zemin': QtGui.QColor('#f7f9fb'), 'izgara': QtGui.QColor('#e9edf1'), 'yol': QtGui.QColor('#dde2e8'),
    'yol_orta': QtGui.QColor('#ffffff'), 'yazi': QtGui.QColor('#1f2328'), 'soluk': QtGui.QColor('#6e7781'),
    'rota': QtGui.QColor(130, 80, 223, 90), 'gercek': QtGui.QColor('#1a7f37'), 'vslam': QtGui.QColor('#2563eb'),
    'gz_vslam': QtGui.QColor('#7c3aed'), 'ekf': QtGui.QColor('#d4620a'),
    'kutu': QtGui.QColor(255, 255, 255, 235), 'cerceve': QtGui.QColor('#d0d7de'),
}
YOL_ONBELLEGI = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'onbellek', 'harita_gebze.json')


def yol_parcalari():
    """Arkadasin panelinin onbellegi: CARLA serit parcalari [x1,y1,x2,y2,genislik,tip] (CARLA cercevesi).
    ROS cercevesine: y -> -y (CARLA sol el, ROS sag el)."""
    try:
        with open(YOL_ONBELLEGI) as f:
            return [(a, -b, c, -d, g) for a, b, c, d, g, _t in json.load(f)]
    except (OSError, ValueError):
        return []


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


def yazi_kutusu(p, x, y, satirlar, acik=False):
    f = p.font()
    f.setPointSize(9)
    f.setBold(False)
    p.setFont(f)
    fm = QtGui.QFontMetrics(f)
    w = max(fm.horizontalAdvance(s) for s, _ in satirlar) + 18
    h = fm.height() * len(satirlar) + 10
    if acik:
        p.setPen(QtGui.QPen(ACIK['cerceve'], 1))
        p.setBrush(ACIK['kutu'])
        p.drawRoundedRect(QtCore.QRectF(x, y, w, h), 8, 8)
    else:
        p.setPen(QtCore.Qt.NoPen)
        p.setBrush(QtGui.QColor(0, 0, 0, 170))
        p.drawRoundedRect(QtCore.QRectF(x, y, w, h), 6, 6)
    for i, (s, renk) in enumerate(satirlar):
        p.setPen(renk)
        p.drawText(QtCore.QPointF(x + 9, y + 5 + fm.ascent() + i * fm.height()), s)


# ------------------------------------------------------------------------------- serit
class SeritEkrani(Ekran):
    def __init__(self, veri):
        super().__init__('Şerit algılama', 'Şerit algılama kapalı.\nSoldaki "Şerit algılama" anahtarıyla aç\nya da "Şerit" / "Rota + Şerit" sürüşünü seç.')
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
        if self.v.sim_turu == 'gazebo':
            self.bos_ciz(
                p,
                "Şerit algılama\n\nŞerit algısı yalnız CARLA'da: osm CARLA haritası, YOLO CARLA görüntüsüyle eğitildi.",
            )
            return
        if self.resim is None:
            self.bos_ciz(p)
            return
        alan, _ = self.resim_alani(self.resim.width(), self.resim.height())
        p.drawImage(alan, self.resim)


# ------------------------------------------------------------------------------- VSLAM
class VslamEkrani(Ekran):
    def __init__(self, veri):
        super().__init__('Visual SLAM', 'Visual SLAM kapalı.\nSoldaki "Visual SLAM" anahtarıyla aç.\n\n'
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
        super().__init__('Kuşbakışı', 'Araç henüz yok.\n"Başlarken" sayfasından simülatörü ve aracı aç.')
        self.yollar = yol_parcalari()
        self.v = veri
        self.olcek = 4.0          # px / m
        self.merkez = None        # dunya (x, y)
        self.takip = True
        self.surukle = None
        self.setMouseTracking(True)

    def sifirla(self):
        with self.v.lock:
            self.v.gt.clear()
            self.v.gz_gt.clear()
            self.v.vslam.sifirla()
            self.v.ekf.sifirla()
            self.v.gz_ekf_sifirla()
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

    def _izgara_ciz(self, p, cx, cy, yw, yh):
        p.setPen(QtGui.QPen(ACIK['izgara'], 1))
        adim = 10.0 if self.olcek > 2 else 50.0
        x = math.floor((cx - yw) / adim) * adim
        while x < cx + yw:
            p.drawLine(self.ekrana(x, cy - yh), self.ekrana(x, cy + yh))
            x += adim
        y = math.floor((cy - yh) / adim) * adim
        while y < cy + yh:
            p.drawLine(self.ekrana(cx - yw, y), self.ekrana(cx + yw, y))
            y += adim

    def _olcek_ciz(self, p):
        m = 10.0 if self.olcek > 2 else 50.0
        x0, y0 = 16, self.height() - 18
        p.setPen(QtGui.QPen(ACIK['yazi'], 2))
        p.drawLine(QtCore.QPointF(x0, y0), QtCore.QPointF(x0 + m * self.olcek, y0))
        f = p.font()
        f.setPointSize(8)
        p.setFont(f)
        p.drawText(QtCore.QPointF(x0, y0 - 5), '%.0f m' % m)
        p.setPen(ACIK['soluk'])
        p.drawText(self.rect().adjusted(0, 0, -10, -8), QtCore.Qt.AlignRight | QtCore.Qt.AlignBottom,
                   'fare tekerleği: yakınlaş · sürükle: kaydır · çift tık: araca dön' +
                   ('' if self.takip else '   (araç takibi kapalı)'))

    @staticmethod
    def _plan_hizala(plan_map, A):
        if plan_map is None or A is None or len(plan_map) < 2:
            return None
        c, s = math.cos(A[2]), math.sin(A[2])
        x = A[0] + c * plan_map[:, 0] - s * plan_map[:, 1]
        y = A[1] + s * plan_map[:, 0] + c * plan_map[:, 1]
        return list(zip(x.tolist(), y.tolist()))

    def paintEvent(self, _e):
        p = QtGui.QPainter(self)
        p.setRenderHint(QtGui.QPainter.Antialiasing)
        p.fillRect(self.rect(), ACIK['zemin'])
        if self.v.sim_turu == 'gazebo':
            with self.v.lock:
                gt = [(a[1], a[2]) for a in self.v.gz_gt]
                arac = self.v.gz_gt[-1] if self.v.gz_gt else None
                yerel = list(self.v.gz_ekf_yerel.noktalar)
                yerel_hata, yerel_son = self.v.gz_ekf_yerel.hata, self.v.gz_ekf_yerel.son
                glob = list(self.v.gz_ekf_global.noktalar)
                glob_hata, glob_son = self.v.gz_ekf_global.hata, self.v.gz_ekf_global.son
                glob_A = self.v.gz_ekf_global.A
                glob_ham_hata = self.v.gz_ekf_global_ham_hata
                glob_hizali = self.v.gz_ekf_global_hizali
                plan_map = None if self.v.plan_map is None else self.v.plan_map.copy()
                kd = dict(self.v.kontrol) if self.v.taze('kontrol') else {}
                vs = list(self.v.vslam.noktalar)
                vs_hata, vs_son = self.v.vslam.hata, self.v.vslam.son
                yerel_acik = self.v.taze('gz_ekf_yerel')
                glob_acik = self.v.taze('gz_ekf_global')
                vs_acik = self.v.taze('vslam')
            if arac is None:
                self.bos_ciz_acik(p, 'Araç henüz yok.\n"Başlarken" sayfasından Gazebo simülatörünü aç.')
                return
            if self.takip or self.merkez is None:
                self.merkez = (arac[1], arac[2])
            cx, cy = self.merkez
            yw, yh = self.width() / self.olcek / 2, self.height() / self.olcek / 2
            self._izgara_ciz(p, cx, cy, yw, yh)
            if glob_hizali and plan_map is not None:
                gz_rota = self._plan_hizala(plan_map, glob_A)
                if gz_rota:
                    self._cizgi(p, gz_rota, ACIK['rota'], max(4.0, 1.6 * self.olcek))
            self._cizgi(p, yerel, ACIK['vslam'], 2.2)
            self._cizgi(p, glob, ACIK['ekf'], 2.2)
            self._cizgi(p, vs, ACIK['gz_vslam'], 2.2)
            self._cizgi(p, gt, ACIK['gercek'], 2.2)
            for son, renk, acik_mi in ((yerel_son, ACIK['vslam'], yerel_acik),
                                       (glob_son, ACIK['ekf'], glob_acik),
                                       (vs_son, ACIK['gz_vslam'], vs_acik)):
                if son and acik_mi:
                    p.setPen(QtGui.QPen(QtGui.QColor('white'), 1.5))
                    p.setBrush(renk)
                    p.drawEllipse(self.ekrana(son[1], son[2]), 5, 5)
            self._arac(p, arac[1], arac[2], arac[3])
            ham_yazi = '%.2f m' % glob_ham_hata if glob_ham_hata is not None else '—'
            if glob_acik:
                if glob_hizali and glob_hata is not None:
                    glob_yazi = 'hizalanmış %.2f m · ham %s' % (glob_hata, ham_yazi)
                else:
                    glob_yazi = 'ham %s (datum/hizalama bekleniyor)' % ham_yazi
            else:
                glob_yazi = '(kapalı)'
            satir = [
                ('▬  gerçek konum (Gazebo · world)', ACIK['gercek']),
                ('x = %.2f m · y = %.2f m · yön = %+.1f°' % (arac[1], arac[2], math.degrees(arac[3])), ACIK['yazi']),
                ('▬  VSLAM (stereo VO)   %s' % (
                    'hata %.2f m' % vs_hata if vs_acik and vs_hata is not None else '(kapalı)'),
                 ACIK['gz_vslam']),
                ('▬  Yerel EKF (teker+IMU)   %s' % (
                    'hata %.2f m' % yerel_hata if yerel_acik and yerel_hata is not None else '(kapalı)'),
                 ACIK['vslam']),
                ('▬  Global EKF (GPS)   %s' % glob_yazi, ACIK['ekf']),
            ]
            if kd:
                satir.append(('rota: kalan %.1f m · hedef %.1f m/s%s' % (
                    kd.get('kalan_m', 0), kd.get('hedef_hiz', 0), ' · TAMAMLANDI' if kd.get('bitti') else ''),
                    ACIK['yazi']))
            yazi_kutusu(p, 10, 10, satir, acik=True)
            self._olcek_ciz(p)
            return
        with self.v.lock:
            gt = [(a[1], a[2]) for a in self.v.gt]
            arac = self.v.gt[-1] if self.v.gt else None
            rota = None if self.v.rota is None else self.v.rota.copy()
            plan_map = None if self.v.plan_map is None else self.v.plan_map.copy()
            vs = list(self.v.vslam.noktalar)
            vs_hata, vs_son = self.v.vslam.hata, self.v.vslam.son
            ek = list(self.v.ekf.noktalar)
            ek_hata, ek_son, ek_kaynak, ek_A = self.v.ekf.hata, self.v.ekf.son, self.v.ekf_kaynak, self.v.ekf.A
            kd = dict(self.v.kontrol) if self.v.taze('kontrol') else {}
            karar = dict(self.v.karar) if self.v.taze('karar', sn=5.0) else {}
            park_yerleri = list(self.v.park_yerleri)
            vslam_acik, ekf_acik = self.v.taze('vslam'), self.v.taze('ekf')
        if arac is None and rota is None:
            self.bos_ciz_acik(p)
            return
        if self.takip or self.merkez is None:
            self.merkez = (arac[1], arac[2]) if arac else tuple(rota[0])
        cx, cy = self.merkez
        yw, yh = self.width() / self.olcek / 2, self.height() / self.olcek / 2
        self._izgara_ciz(p, cx, cy, yw, yh)
        # yollar (CARLA haritasi)
        for renk, kalinlik_k in ((ACIK['yol'], 1.0), (ACIK['yol_orta'], 0.0)):
            for x1, y1, x2, y2, g in self.yollar:
                if abs(x1 - cx) > yw + 5 or abs(y1 - cy) > yh + 5:
                    continue
                k = QtGui.QPen(renk, g * self.olcek if kalinlik_k else max(1.0, 0.12 * self.olcek))
                k.setCapStyle(QtCore.Qt.FlatCap if kalinlik_k else QtCore.Qt.RoundCap)
                p.setPen(k)
                p.drawLine(self.ekrana(x1, y1), self.ekrana(x2, y2))
        if park_yerleri:
            secili_id = karar.get('park_yeri')
            dolu_idler = {int(x) for x in (karar.get('park_dolu_yerler') or []) if x is not None}
            self._park_yerleri_ciz(p, park_yerleri, secili_id, dolu_idler, cx, cy, yw, yh)
        if rota is not None:
            self._cizgi(p, [tuple(q) for q in rota], ACIK['rota'], max(4.0, 1.6 * self.olcek))
        elif plan_map is not None:
            hizali_rota = self._plan_hizala(plan_map, ek_A) if ek_kaynak == 'global' else None
            if hizali_rota:
                self._cizgi(p, hizali_rota, ACIK['rota'], max(4.0, 1.6 * self.olcek))
        self._cizgi(p, ek, ACIK['ekf'], 2.2)
        self._cizgi(p, vs, ACIK['vslam'], 2.2)
        self._cizgi(p, gt, ACIK['gercek'], 2.2)
        for son, renk in ((ek_son, ACIK['ekf']), (vs_son, ACIK['vslam'])):
            if son:
                p.setPen(QtGui.QPen(QtGui.QColor('white'), 1.5))
                p.setBrush(renk)
                p.drawEllipse(self.ekrana(son[1], son[2]), 5, 5)
        if arac:
            self._arac(p, arac[1], arac[2], arac[3])
        # lejant + canli hata
        satir = [('▬  planlanan rota', QtGui.QColor(130, 80, 223)), ('▬  gerçek konum (CARLA, hatasız)', ACIK['gercek'])]
        satir.append(('▬  VSLAM tahmini' + ('   hata %.2f m' % vs_hata if vs_hata is not None and vslam_acik
                                            else '   (kapalı)'), ACIK['vslam']))
        satir.append(('▬  EKF tahmini %s' % ({'global': '(teker+IMU+GPS)', 'yerel': '(teker+IMU)'}.get(ek_kaynak, ''))
                      + ('   hata %.2f m' % ek_hata if ek_hata is not None and ekf_acik else '   (kapalı)'), ACIK['ekf']))
        if kd and kd.get('surus_kaynagi') in ('rota', 'hibrit'):
            satir.append(('rota: kalan %.1f m · yanal %+.2f m%s' % (
                kd.get('kalan_m', 0), kd.get('yanal_hata_m', 0), ' · TAMAMLANDI' if kd.get('bitti') else ''),
                ACIK['yazi']))
        yazi_kutusu(p, 10, 10, satir, acik=True)
        self._olcek_ciz(p)

    def bos_ciz_acik(self, p, metin=None):
        p.setPen(ACIK['soluk'])
        f = p.font()
        f.setPointSize(11)
        p.setFont(f)
        p.drawText(self.rect().adjusted(20, 20, -20, -20), QtCore.Qt.AlignCenter | QtCore.Qt.TextWordWrap,
                   metin or self.ipucu)

    def _park_yerleri_ciz(self, p, yerler, secili_id, dolu_idler, cx, cy, yw, yh):
        """Kusbakisinda park yerlerini cizer (yesil: park, kirmizi: park_yasak, gri: dolu, kalin: secili)."""
        f = p.font()
        f.setPointSize(8)
        f.setBold(True)
        p.setFont(f)
        for yer in yerler:
            yid = yer.get('id')
            merkez = yer.get('merkez') or {}
            mx, my = float(merkez.get('x', 0.0)), float(merkez.get('y', 0.0))
            if abs(mx - cx) > yw + 10.0 or abs(my - cy) > yh + 10.0:
                continue
            koseler = yer.get('koseler') or []
            if len(koseler) < 4:
                continue
            dolu = yid is not None and int(yid) in dolu_idler
            yasak = str(yer.get('levha', 'park')) == 'park_yasak'
            secili = secili_id is not None and yid is not None and int(secili_id) == int(yid)
            if dolu:
                kenar = QtGui.QColor('#6e7781')
                dolgu = QtGui.QColor(110, 119, 129, 65)
            elif yasak:
                kenar = QtGui.QColor('#cf222e')
                dolgu = QtGui.QColor(207, 34, 46, 55)
            else:
                kenar = QtGui.QColor('#1a7f37')
                dolgu = QtGui.QColor(26, 127, 55, 55)
            poly = QtGui.QPolygonF([self.ekrana(float(kx), float(ky)) for kx, ky in koseler])
            p.setPen(QtGui.QPen(kenar, 3.5 if secili else 1.6))
            p.setBrush(dolgu)
            p.drawPolygon(poly)
            p.setPen(kenar)
            etiket = 'P%s' % yid if not yasak else 'P%s✕' % yid
            p.drawText(self.ekrana(mx, my) + QtCore.QPointF(-8, 4), etiket)

    def _arac(self, p, x, y, th):
        """Arac oku; uzaktayken de gorunsun diye en az ~9 px."""
        c, s = math.cos(th), math.sin(th)
        boy, en = max(2.1, 12 / self.olcek), max(1.2, 8 / self.olcek)
        kose = [(boy, 0), (-0.3 * boy / 2.1, en / 2), (-0.3 * boy / 2.1, -en / 2)]
        poly = QtGui.QPolygonF([self.ekrana(x + c * a - s * b, y + s * a + c * b) for a, b in kose])
        p.setPen(QtGui.QPen(QtGui.QColor('white'), 1.5))
        p.setBrush(ACIK['gercek'])
        p.drawPolygon(poly)
