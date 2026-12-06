"""Senaryo sayfasi: harita uzerinde baslangic noktasi + engeller, hava, kaydet/ac, CARLA'ya uygula.

Arkadasin panelinin senaryo duzenleyicisi. Harita gorunumu, engel ogeleri ve CARLA cagrilari onun
dosyalari (harita.py, carla_baglanti.py, ortak.py; 06.12.2026'da carla/panel'den buraya tasindi, panel
kaldirildi). Senaryo dosya bicimi ayni: carla/senaryolar/*.json.

Koordinatlar CARLA cercevesindedir (sol el, y asagi = Qt sahnesiyle ayni). Kusbakisi ise ROS
cercevesinde (y yukari): donusum x_ros = x, y_ros = -y, yaw_ros = -yaw.
"""
import json
import math
import os
import time

from PyQt5 import QtCore, QtGui, QtWidgets
from PyQt5.QtCore import Qt

from harita import AracOgesi, EngelOgesi, HaritaGorunumu  # arkadasin panelinden
from ortak import ONBELLEK, ROTALAR, SENARYOLAR, SIK_ENGELLER, VARSAYILAN_BOYUT, geojson_carla_noktalari, yeni_senaryo
import tema as T

ENGEL_ADLARI = {
    'static.prop.sm_engel_duba': 'Duba (yarışma)', 'static.prop.sm_duba': 'Duba',
    'static.prop.trafficcone01': 'Trafik konisi', 'static.prop.constructioncone': 'İnşaat konisi',
    'static.prop.streetbarrier': 'Yol bariyeri', 'static.prop.sm_engel_subariyeri_kirmizi': 'Su bariyeri (kırmızı)',
    'static.prop.sm_engel_subariyeri_beyaz': 'Su bariyeri (beyaz)', 'static.prop.warningconstruction': 'Çalışma levhası',
    'static.prop.trafficwarning': 'Uyarı levhası', 'static.prop.barrel': 'Varil', 'static.prop.box01': 'Kutu',
    'static.prop.ironplank': 'Demir plaka',
}


def engel_adi(tip):
    if tip in ENGEL_ADLARI:
        return ENGEL_ADLARI[tip]
    if tip.startswith('vehicle.'):
        return 'Araç: ' + tip.split('.', 1)[1]
    if tip.startswith('walker.'):
        return 'Yaya: ' + tip.split('.')[-1]
    return tip.replace('static.prop.', '')


class SenaryoSayfasi(QtWidgets.QWidget):
    def __init__(self, kokpit):
        super().__init__()
        self.k = kokpit
        self.engel_ogeleri = []
        self.ego_ogesi = None
        self.yol_ogeleri = []
        try:
            self.boyutlar = json.load(open(os.path.join(ONBELLEK, 'boyutlar.json')))
        except (OSError, ValueError):
            self.boyutlar = {}
        self._arayuz()
        self.haritayi_ciz()
        self.arayuze_yukle()

    @property
    def s(self):
        return self.k.senaryo

    # ================================================================== arayuz
    def _arayuz(self):
        ana = QtWidgets.QHBoxLayout(self)
        ana.setContentsMargins(0, 0, 0, 0)
        ana.setSpacing(16)

        sol = QtWidgets.QWidget()
        sol.setObjectName('sayfa')
        sl = QtWidgets.QVBoxLayout(sol)
        sl.setContentsMargins(0, 0, 6, 0)
        sl.setSpacing(14)

        # --- dosya
        kart = T.Kart('Senaryo dosyası', aciklama='Senaryo = aracın başlangıç noktası + yoldaki engeller + hava. '
                      'Kaydedip sonra aynı durumu tekrar kurabilirsin.')
        f = QtWidgets.QFormLayout()
        f.setVerticalSpacing(8)
        self.ad = QtWidgets.QLineEdit()
        self.ad.textEdited.connect(lambda v: self.alan('ad', v))
        self.aciklama = QtWidgets.QLineEdit()
        self.aciklama.setPlaceholderText('ör. iki duba, sol şerit kapalı')
        self.aciklama.textEdited.connect(lambda v: self.alan('aciklama', v))
        self.kayitli = QtWidgets.QComboBox()
        self.kayitli.activated[str].connect(self._kayitli_secildi)
        f.addRow('Ad', self.ad)
        f.addRow('Açıklama', self.aciklama)
        f.addRow('Kayıtlılar', self.kayitli)
        kart.ekle(f)
        d = QtWidgets.QHBoxLayout()
        for yazi, fn, ipucu in (('Yeni', self.yeni, 'Boş senaryo (engelsiz, varsayılan başlangıç)'),
                                ('Aç…', self.ac, 'Dosyadan aç'), ('Kaydet', self.kaydet, 'Aynı dosyaya kaydet'),
                                ('Farklı kaydet…', self.farkli, 'Yeni bir dosyaya kaydet')):
            d.addWidget(T.dugme(yazi, ipucu=ipucu, tik=fn))
        kart.ekle(d)
        self.kirli_etiket = T.etiket('', 'aciklama')
        kart.ekle(self.kirli_etiket)
        sl.addWidget(kart)

        # --- baslangic
        kart = T.Kart('Başlangıç noktası', aciklama='Araç "Araç" açılırken buraya konur. '
                      'Değiştirmek için aşağıdaki düğmeye bas, sonra haritada yola tıkla: nokta şeridin ortasına '
                      've şeridin yönüne oturur.')
        self.bas_etiket = T.etiket('', 'deger')
        kart.ekle(self.bas_etiket)
        self.bas_dugme = T.dugme('⌖  Haritada başlangıç seç', tik=lambda: self.mod_sec('baslangic'))
        self.bas_dugme.setCheckable(True)
        kart.ekle(self.bas_dugme)
        sl.addWidget(kart)

        # --- engeller
        kart = T.Kart('Engeller', aciklama='Tür seç, "Engel koy" açıkken haritaya tıkla. Engeli sürükleyerek taşı, '
                      'Q / E ile döndür, sağ tıkla sil.')
        self.engel_tipi = QtWidgets.QComboBox()
        self.engel_tipi.setEditable(True)
        for b in SIK_ENGELLER:
            self.engel_tipi.addItem(engel_adi(b), b)
        self.engel_tipi.lineEdit().setPlaceholderText('ara: cone, barrier, vehicle., walker.')
        self.engel_tipi.setToolTip('Sık kullanılanlar başta. CARLA\'ya bağlıyken tüm nesneler listelenir '
                                   '(araç: vehicle.*, yaya: walker.*); yazarak arayabilirsin.')
        kart.ekle(self.engel_tipi)
        self.engel_dugme = T.dugme('＋  Engel koy (haritaya tıkla)', tik=lambda: self.mod_sec('engel'))
        self.engel_dugme.setCheckable(True)
        kart.ekle(self.engel_dugme)
        self.hizala = QtWidgets.QCheckBox('Yeni engeli şeridin yönüne çevir')
        self.hizala.setChecked(True)
        self.hizala.setToolTip('CARLA\'ya bağlıyken, tıklanan yerdeki şeridin yönü alınır.')
        kart.ekle(self.hizala)
        self.liste = QtWidgets.QListWidget()
        self.liste.setSelectionMode(QtWidgets.QAbstractItemView.ExtendedSelection)
        self.liste.itemSelectionChanged.connect(self._listeden_sec)
        self.liste.setMinimumHeight(120)
        kart.ekle(self.liste)
        d = QtWidgets.QHBoxLayout()
        d.addWidget(T.dugme('Seçiliyi sil', tik=self.secileni_sil))
        d.addWidget(T.dugme('↺ 15°', ipucu='Seçiliyi sola döndür (Q)', tik=lambda: self.secili_dondur(-15)))
        d.addWidget(T.dugme('↻ 15°', ipucu='Seçiliyi sağa döndür (E)', tik=lambda: self.secili_dondur(15)))
        d.addWidget(T.dugme('Tümünü sil', 'tehlike', tik=self.tumunu_sil))
        kart.ekle(d)
        sl.addWidget(kart)

        # --- uygula
        kart = T.Kart('Simülatöre uygula', aciklama='Engeller ve hava, simülatöre uygulanınca gerçekten oluşur. '
                      '"Hepsini sırayla aç" bunu kendisi yapar.')
        self.baglanti_etiket = T.etiket('', 'aciklama', True)
        kart.ekle(self.baglanti_etiket)
        d = QtWidgets.QHBoxLayout()
        self.uygula_dugme = T.dugme('Engelleri ve havayı uygula', 'birincil', tik=self.uygula)
        d.addWidget(self.uygula_dugme)
        self.kaldir_dugme = T.dugme('Engelleri kaldır', tik=self.kaldir)
        d.addWidget(self.kaldir_dugme)
        kart.ekle(d)
        sl.addWidget(kart)
        sl.addStretch(1)

        kaydir = QtWidgets.QScrollArea()
        kaydir.setWidget(sol)
        kaydir.setWidgetResizable(True)
        kaydir.setFrameShape(QtWidgets.QFrame.NoFrame)
        kaydir.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        kaydir.setFixedWidth(400)
        ana.addWidget(kaydir)

        # --- harita
        kart = T.Kart('Harita (Gebze, Bilişim Vadisi parkuru)')
        self.mod_etiket = T.Hap('kapali', 'Gezinme')
        kart.sag.addWidget(self.mod_etiket)
        b = T.dugme('Haritayı CARLA\'dan yenile', ipucu='Yol geometrisini simülatörden yeniden okur (bağlı olmalı).',
                    tik=lambda: self.haritayi_ciz(carladan=True))
        kart.sag.addWidget(b)
        self.harita = HaritaGorunumu(self)
        self.harita.setBackgroundBrush(QtGui.QColor('#eef3ea'))
        self.harita.setFrameShape(QtWidgets.QFrame.NoFrame)
        self.harita.tiklandi.connect(self.tiklandi)
        self.harita.fare.connect(lambda x, y: self.konum.setText('fare: x = %.1f m   y = %.1f m' % (x, y)))
        kart.ekle(self.harita)
        alt = QtWidgets.QHBoxLayout()
        lejant = T.etiket('<span style="color:#1a7f37">▶</span> başlangıç &nbsp; '
                          '<span style="color:#cf222e">▶</span> araç (canlı) &nbsp; '
                          '<span style="color:#ff8c00">■</span> engel &nbsp; '
                          '<span style="color:#3c8cff">■</span> araç engel &nbsp; '
                          '○ rota görev noktası', 'aciklama')
        alt.addWidget(lejant)
        alt.addStretch(1)
        self.konum = T.etiket('', 'aciklama')
        alt.addWidget(self.konum)
        kart.ekle(alt)
        kart.ekle(T.etiket('Fare tekerleği: yakınlaş · sağ tuşla sürükle: kaydır · Shift + tekerlek: seçili engeli '
                           'döndür · Delete: seçiliyi sil', 'aciklama'))
        ana.addWidget(kart, 1)

        self.bas_ogesi = AracOgesi(QtGui.QColor('#2da44e'))
        self.bas_ogesi.setToolTip('Başlangıç noktası')
        self.harita.scene().addItem(self.bas_ogesi)
        self.mod = 'gez'

    # ================================================================== harita
    def haritayi_ciz(self, carladan=False):
        yol = os.path.join(ONBELLEK, 'harita_%s.json' % self.s.get('harita', 'gebze').split('/')[-1])
        parcalar = None
        if carladan:
            if not self.k.carla_hazir(soru=True):
                return
            try:
                parcalar = self.k.c.harita_geometrisi()
                json.dump(parcalar, open(yol, 'w'))
                self.k.gunluk('Harita geometrisi CARLA\'dan okundu (%d parça).' % len(parcalar))
            except Exception as e:
                self.k.gunluk('Harita okunamadı: %s' % e)
                return
        if parcalar is None:
            try:
                parcalar = json.load(open(yol))
            except (OSError, ValueError):
                self.k.gunluk('Harita önbelleği yok (%s); simülatöre bağlanınca "Haritayı yenile".' % yol)
                return
        sahne = self.harita.scene()
        for o in self.yol_ogeleri:
            sahne.removeItem(o)
        self.yol_ogeleri = []
        grup = QtWidgets.QGraphicsItemGroup()
        orta = QtGui.QPen(QtGui.QColor(255, 255, 255, 200), 0.15)
        for x1, y1, x2, y2, gen, tip in parcalar:
            l = QtWidgets.QGraphicsLineItem(x1, y1, x2, y2)
            l.setPen(QtGui.QPen(QtGui.QColor('#c4cbd3' if tip == 'Driving' else '#dfe3e7'), gen, Qt.SolidLine,
                                Qt.FlatCap))
            l.setZValue(1)
            grup.addToGroup(l)
            m = QtWidgets.QGraphicsLineItem(x1, y1, x2, y2)
            m.setPen(orta)
            m.setZValue(2)
            grup.addToGroup(m)
        sahne.addItem(grup)
        self.yol_ogeleri.append(grup)
        for ad, (x, y) in self._gorev_noktalari(self.k.ayar.get('rota')).items():
            d = QtWidgets.QGraphicsEllipseItem(x - 0.9, y - 0.9, 1.8, 1.8)
            d.setBrush(QtGui.QColor('white'))
            d.setPen(QtGui.QPen(QtGui.QColor('#8250df'), 0.25))
            d.setZValue(5)
            t = QtWidgets.QGraphicsSimpleTextItem(ad)
            t.setBrush(QtGui.QColor('#57606a'))
            t.setFlag(t.ItemIgnoresTransformations)
            t.setPos(x + 1, y + 1)
            t.setZValue(5)
            for o in (d, t):
                sahne.addItem(o)
                self.yol_ogeleri.append(o)
        r = grup.boundingRect().adjusted(-10, -10, 10, 10)
        sahne.setSceneRect(r.adjusted(-200, -200, 200, 200))
        self.harita.resetTransform()
        QtCore.QTimer.singleShot(0, lambda: self.harita.fitInView(r, Qt.KeepAspectRatio))

    @classmethod
    def _gorev_noktalari(cls, aktif_rota=None):
        noktalar = {}
        try:
            dosyalar = sorted(f for f in os.listdir(ROTALAR) if f.endswith('.geojson'))
        except OSError:
            return noktalar
        if aktif_rota and (aktif_rota + '.geojson') in dosyalar:
            dosyalar = [aktif_rota + '.geojson']
        for fn in dosyalar:
            try:
                noktalar.update(geojson_carla_noktalari(os.path.join(ROTALAR, fn)))
            except Exception:
                pass
        return noktalar

    # ================================================================== senaryo -> arayuz
    def arayuze_yukle(self):
        s = self.s
        self.ad.setText(s.get('ad', ''))
        self.aciklama.setText(s.get('aciklama', ''))
        for o in self.engel_ogeleri:
            self.harita.scene().removeItem(o)
        self.engel_ogeleri = []
        for e in s.get('engeller', []):
            self._engel_ogesi_ekle(e)
        self._baslangic_guncelle()
        self._liste_guncelle()
        self._kayitli_listesi()
        self.kirli(False)

    def alan(self, k, v):
        if self.s.get(k) != v:
            self.s[k] = v
            self.kirli()

    def kirli(self, d=True):
        self.k.senaryo_kirli = d
        ad = os.path.basename(self.k.senaryo_yolu) if self.k.senaryo_yolu else 'kaydedilmedi'
        self.kirli_etiket.setText('Dosya: %s%s' % (ad, '  ·  <b style="color:#9a6700">kaydedilmemiş değişiklik</b>'
                                                   if d else ''))
        self.k.senaryo_degisti()

    def _baslangic_guncelle(self):
        x, y, yaw = self.s['baslangic']
        self.bas_ogesi.setPos(x, y)
        self.bas_ogesi.setRotation(yaw)
        self.bas_etiket.setText('x = %.1f m,  y = %.1f m,  yön = %.0f°' % (x, y, yaw))

    def _boyut(self, tip):
        b = self.boyutlar.get(tip) or VARSAYILAN_BOYUT.get(tip.split('.')[0], (0.6, 0.6))
        return [max(0.3, b[0]), max(0.3, b[1])]

    def _engel_ogesi_ekle(self, e):
        o = EngelOgesi(self, e, self._boyut(e['tip']))
        o.setToolTip(engel_adi(e['tip']) + '\n' + e['tip'])
        self.harita.scene().addItem(o)
        self.engel_ogeleri.append(o)
        return o

    def _liste_guncelle(self):
        self.liste.blockSignals(True)
        self.liste.clear()
        for i, o in enumerate(self.engel_ogeleri):
            e = o.veri
            self.liste.addItem('%d.  %s   (%.1f, %.1f)  %.0f°' % (i + 1, engel_adi(e['tip']), e['x'], e['y'],
                                                                e.get('yaw', 0)))
            if o.isSelected():
                self.liste.item(i).setSelected(True)
        if not self.engel_ogeleri:
            it = QtWidgets.QListWidgetItem('Engel yok. Haritaya tıklayarak ekle.')
            it.setFlags(Qt.NoItemFlags)
            self.liste.addItem(it)
        self.liste.blockSignals(False)

    def _listeden_sec(self):
        secili = {self.liste.row(i) for i in self.liste.selectedItems()}
        for i, o in enumerate(self.engel_ogeleri):
            o.setSelected(i in secili)
        if len(secili) == 1:
            i = secili.pop()
            if i < len(self.engel_ogeleri):
                self.harita.centerOn(self.engel_ogeleri[i])

    # --- HaritaGorunumu / EngelOgesi geri cagirimlari (arkadasin arayuzu)
    def engel_degisti(self, _oge):
        self.kirli()
        self._liste_guncelle()

    def engel_sil(self, oge):
        self.harita.scene().removeItem(oge)
        self.engel_ogeleri.remove(oge)
        self.s['engeller'].remove(oge.veri)
        self.kirli()
        self._liste_guncelle()

    def secili_dondur(self, derece):
        for o in self.harita.scene().selectedItems():
            if isinstance(o, EngelOgesi):
                o.dondur(derece)

    def secileni_sil(self):
        for o in list(self.harita.scene().selectedItems()):
            if isinstance(o, EngelOgesi):
                self.engel_sil(o)

    def tumunu_sil(self):
        if not self.engel_ogeleri:
            return
        if QtWidgets.QMessageBox.question(self, 'Engelleri sil', '%d engelin hepsi senaryodan silinsin mi?\n'
                                          '(Simülatördekiler için ayrıca "Engelleri kaldır".)'
                                          % len(self.engel_ogeleri)) != QtWidgets.QMessageBox.Yes:
            return
        for o in list(self.engel_ogeleri):
            self.engel_sil(o)

    # ================================================================== tiklama modlari
    def mod_sec(self, mod):
        if self.mod == mod:
            mod = 'gez'
        self.mod = mod
        self.bas_dugme.setChecked(mod == 'baslangic')
        self.engel_dugme.setChecked(mod == 'engel')
        self.mod_etiket.ayarla(*{'gez': ('kapali', 'Gezinme'), 'engel': ('disaridan', 'Tıkla: engel koy'),
                                 'baslangic': ('calisiyor', 'Tıkla: başlangıç')}[mod])
        self.harita.setCursor(Qt.ArrowCursor if mod == 'gez' else Qt.CrossCursor)

    def tiklandi(self, x, y, b_tusu):
        c = self.k.c if self.k.c.bagli and not self.k.kopru_acik() else None
        if b_tusu or self.mod == 'baslangic':
            n = c.serit_noktasi(x, y) if c else None
            if n:
                x, y, yaw = n
            else:
                yaw = self.s['baslangic'][2]
                if c is None:
                    self.k.durum_mesaji('Simülatöre bağlı değil: başlangıç şeride oturtulmadı, yön aynı kaldı.')
            self.s['baslangic'] = [round(x, 2), round(y, 2), round(yaw, 1)]
            self._baslangic_guncelle()
            self.kirli()
            self.mod_sec('gez')
            return
        if self.mod != 'engel':
            return
        metin = self.engel_tipi.currentText().strip()
        i = self.engel_tipi.findText(metin)
        tip = self.engel_tipi.itemData(i) if i >= 0 else metin     # listeden ad ya da elle blueprint
        if not tip or not tip.startswith(('static.', 'vehicle.', 'walker.')):
            self.k.durum_mesaji('Geçersiz engel türü: %r (static.* / vehicle.* / walker.* olmalı)' % tip)
            return
        yaw = c.serit_yaw(x, y) if c else None
        e = {'tip': tip, 'x': round(x, 2), 'y': round(y, 2),
             'yaw': round(yaw, 1) if (yaw is not None and self.hizala.isChecked()) else 0.0}
        self.s['engeller'].append(e)
        self.harita.scene().clearSelection()
        self._engel_ogesi_ekle(e).setSelected(True)
        self.kirli()
        self._liste_guncelle()

    # ================================================================== dosya
    def _kayitli_listesi(self):
        self.kayitli.blockSignals(True)
        self.kayitli.clear()
        os.makedirs(SENARYOLAR, exist_ok=True)
        dosyalar = sorted(f for f in os.listdir(SENARYOLAR) if f.endswith('.json'))
        if not dosyalar:
            self.kayitli.addItem('(henüz kayıtlı senaryo yok)')
            self.kayitli.setEnabled(False)
        else:
            self.kayitli.setEnabled(True)
            self.kayitli.addItem('— seç —')
            self.kayitli.addItems(dosyalar)
            if self.k.senaryo_yolu:
                self.kayitli.setCurrentText(os.path.basename(self.k.senaryo_yolu))
        self.kayitli.blockSignals(False)

    def _kayitli_secildi(self, ad):
        if ad.endswith('.json'):
            self.yukle(os.path.join(SENARYOLAR, ad))

    def kaybetme_onayi(self):
        if not self.k.senaryo_kirli:
            return True
        c = QtWidgets.QMessageBox.question(self, 'Kaydedilmemiş değişiklik', 'Senaryodaki değişiklikler kaydedilsin mi?',
                                           QtWidgets.QMessageBox.Save | QtWidgets.QMessageBox.Discard |
                                           QtWidgets.QMessageBox.Cancel)
        if c == QtWidgets.QMessageBox.Save:
            return self.kaydet()
        return c == QtWidgets.QMessageBox.Discard

    def yeni(self):
        if not self.kaybetme_onayi():
            return
        arac, hava = self.s.get('arac'), self.s.get('hava')
        self.k.senaryo, self.k.senaryo_yolu = yeni_senaryo(), None
        self.k.senaryo.update({'arac': arac, 'hava': hava})
        self.arayuze_yukle()

    def ac(self):
        if not self.kaybetme_onayi():
            return
        yol, _ = QtWidgets.QFileDialog.getOpenFileName(self, 'Senaryo aç', SENARYOLAR, 'Senaryo (*.json)')
        if yol:
            self.yukle(yol, onay=False)

    def yukle(self, yol, onay=True):
        if onay and not self.kaybetme_onayi():
            self._kayitli_listesi()
            return False
        try:
            s = yeni_senaryo()
            s.update(json.load(open(yol, encoding='utf-8')))
        except Exception as e:
            QtWidgets.QMessageBox.warning(self, 'Açılamadı', str(e))
            return False
        self.k.senaryo, self.k.senaryo_yolu = s, yol
        self.arayuze_yukle()
        self.k.gunluk('Senaryo açıldı: %s (%d engel)' % (os.path.basename(yol), len(s['engeller'])))
        return True

    def kaydet(self):
        if not self.k.senaryo_yolu:
            return self.farkli()
        self.s['kayit_zamani'] = time.strftime('%Y-%m-%d %H:%M:%S')
        with open(self.k.senaryo_yolu, 'w', encoding='utf-8') as f:
            json.dump(self.s, f, ensure_ascii=False, indent=2)
        self.kirli(False)
        self._kayitli_listesi()
        self.k.gunluk('Senaryo kaydedildi: %s' % self.k.senaryo_yolu)
        return True

    def farkli(self):
        oneri = os.path.join(SENARYOLAR, (self.s.get('ad') or 'senaryo').replace(' ', '_') + '.json')
        yol, _ = QtWidgets.QFileDialog.getSaveFileName(self, 'Senaryoyu kaydet', oneri, 'Senaryo (*.json)')
        if not yol:
            return False
        if not yol.endswith('.json'):
            yol += '.json'
        self.k.senaryo_yolu = yol
        return self.kaydet()

    # ================================================================== CARLA
    def uygula(self, sessiz=False):
        if not self.k.carla_hazir(soru=not sessiz):
            return False
        c = self.k.c
        try:
            silinen = c.engelleri_temizle()
            sonuc = c.engelleri_olustur(self.s['engeller'], self.boyutlar)
            c.hava_uygula(self.s['hava'])
        except Exception as e:
            self.k.gunluk('Senaryo uygulanamadı: %s' % e)
            return False
        hatali = [(e, h) for e, h in sonuc if h]
        for e, h in hatali:
            self.k.gunluk('  ! %s (%.1f, %.1f) konamadı: %s' % (engel_adi(e['tip']), e['x'], e['y'], h))
        self.k.gunluk('Senaryo simülatöre uygulandı: %d/%d engel (önceki %d silindi), hava %s.' % (
            len(sonuc) - len(hatali), len(sonuc), silinen, self.s['hava']))
        try:
            json.dump(self.boyutlar, open(os.path.join(ONBELLEK, 'boyutlar.json'), 'w'), indent=1)
        except OSError:
            pass
        for o in list(self.engel_ogeleri):          # gercek boyutlarla yeniden ciz
            if list(self._boyut(o.veri['tip'])) != [o.rect().width(), o.rect().height()]:
                i = self.engel_ogeleri.index(o)
                self.harita.scene().removeItem(o)
                self.engel_ogeleri[i] = EngelOgesi(self, o.veri, self._boyut(o.veri['tip']))
                self.harita.scene().addItem(self.engel_ogeleri[i])
        return True

    def kaldir(self):
        if not self.k.carla_hazir(soru=True):
            return
        try:
            self.k.gunluk('Simülatörden %d engel kaldırıldı.' % self.k.c.engelleri_temizle())
        except Exception as e:
            self.k.gunluk('Engeller kaldırılamadı: %s' % e)

    def blueprintleri_yukle(self):
        """CARLA'ya baglaninca: tum nesne turleri + arama."""
        try:
            bps = self.k.c.blueprintler()
        except Exception as e:
            self.k.gunluk('Nesne listesi alınamadı: %s' % e)
            return
        mevcut = self.engel_tipi.currentData()
        self.engel_tipi.clear()
        for b in [b for b in SIK_ENGELLER if b in bps] + [b for b in bps if b not in SIK_ENGELLER]:
            self.engel_tipi.addItem(engel_adi(b), b)
        i = self.engel_tipi.findData(mevcut)
        self.engel_tipi.setCurrentIndex(max(0, i))
        tam = QtWidgets.QCompleter([engel_adi(b) for b in bps], self)
        tam.setFilterMode(Qt.MatchContains)
        tam.setCaseSensitivity(Qt.CaseInsensitive)
        self.engel_tipi.setCompleter(tam)

    # ================================================================== periyodik
    def tazele(self):
        if self.k.sim_turu == 'gazebo':
            return
        c = self.k.c
        if self.k.kopru_acik() and not c.bagli:
            self.baglanti_etiket.setText('⚠ Araç açıkken simülatöre yeni bağlantı kurulamaz (senkron modda '
                                         'sunucuyu kilitler). Uygulamak için önce "Araç"ı kapat.')
        elif c.bagli:
            self.baglanti_etiket.setText('✓ Kokpit simülatöre bağlı.')
        elif self.k.moduller['sim'].durum()[0] == 'calisiyor':
            self.baglanti_etiket.setText('Simülatör açık; uygulayınca bağlanılır.')
        else:
            self.baglanti_etiket.setText('Simülatör kapalı. Senaryoyu yine de düzenleyip kaydedebilirsin.')
        hazir = c.bagli or (self.k.moduller['sim'].durum()[0] == 'calisiyor' and not self.k.kopru_acik())
        self.uygula_dugme.setEnabled(hazir)
        self.kaldir_dugme.setEnabled(hazir)
        # canli arac (ROS gercek konumu, CARLA cercevesine)
        with self.k.veri.lock:
            g = self.k.veri.gt[-1] if self.k.veri.gt and self.k.veri.taze('gt') else None
        if g is None:
            if self.ego_ogesi is not None:
                self.ego_ogesi.hide()
            return
        if self.ego_ogesi is None:
            self.ego_ogesi = AracOgesi(QtGui.QColor('#cf222e'))
            self.ego_ogesi.setToolTip('Araç (canlı)')
            self.harita.scene().addItem(self.ego_ogesi)
        self.ego_ogesi.show()
        self.ego_ogesi.setPos(g[1], -g[2])
        self.ego_ogesi.setRotation(-math.degrees(g[3]))
