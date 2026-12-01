# -*- coding: utf-8 -*-
"""Beemobs kumandası -> simülasyon (ROS'suz çekirdek).

Kaynak: Drive'daki beemobs.py (ROS1, `inputs` kütüphanesi, smart_can_msgs). Olay kodları,
eşikler ve ölçekler BİREBİR o dosyadan alındı (kopyası: beemobs_orijinal_ros1.py.txt):

  BTN_START   kontak açık, vites BOŞ(0), fren bırak (PER 0)        "beemobs start"
  BTN_SELECT  gaz 0, fren devre dışı, kontak KAPALI               "beemobs stop"
  BTN_WEST    vites İLERİ (1)        BTN_SOUTH  vites GERİ (2)
  BTN_NORTH   el freni ÇEK           BTN_EAST   el freni İNDİR
  ABS_HAT0Y   -1: kontak 1 + vites 1 (orijinalde yayınlanmıyor; burada da yalnız durum değişir)
              +1: CAN 0x800 [3,..] "thrt geri" (simde karşılığı yok, loglanır)
  ABS_X       > 7500 direksiyon motoru SAĞ (PWM 200), < -7500 SOL (PWM 70), arası motor KAPALI
              -> direksiyon basılı tutuldukça döner, bırakınca düzleşir (köprü: steer_merkez_deg_s)
  ABS_RY      > 7000 fren: vites BOŞ(0), PER = 100*(s-7100)/(34000-7100)
              < -6000 gaz: pedal = 0, s < -7500 ise 50 + 70*(s+7500)/(-33000+7500)  (50..120)
              arası: gaz 0, fren PER 0

Kumanda okuma: `inputs` kurulu değil; aynı evdev olayları /dev/input/eventN'den doğrudan okunur.
Xbox tipi (XInput) kumandada kodlar aynen gelir. Logitech Dual Action gibi DirectInput
kumandalar için konuma göre çeviri yapılır (1=WEST 2=SOUTH 3=EAST 4=NORTH, 9=SELECT 10=START,
sağ çubuk Z/RZ -> RX/RY) ve eksenler absinfo ile ±32767'ye ölçeklenir; böylece eşikler geçerli kalır.
"""
import array
import fcntl
import glob
import os
import select
import struct

EV_KEY, EV_ABS = 0x01, 0x03
ABS_ADI = {0x00: 'ABS_X', 0x01: 'ABS_Y', 0x02: 'ABS_Z', 0x03: 'ABS_RX', 0x04: 'ABS_RY', 0x05: 'ABS_RZ',
           0x10: 'ABS_HAT0X', 0x11: 'ABS_HAT0Y'}
TUS_ADI = {0x130: 'BTN_SOUTH', 0x131: 'BTN_EAST', 0x133: 'BTN_NORTH', 0x134: 'BTN_WEST',
           0x136: 'BTN_TL', 0x137: 'BTN_TR', 0x13a: 'BTN_SELECT', 0x13b: 'BTN_START', 0x13c: 'BTN_MODE',
           0x13d: 'BTN_THUMBL', 0x13e: 'BTN_THUMBR',
           # DirectInput (Logitech Dual Action vb.)
           0x120: 'BTN_TRIGGER', 0x121: 'BTN_THUMB', 0x122: 'BTN_THUMB2', 0x123: 'BTN_TOP', 0x124: 'BTN_TOP2',
           0x125: 'BTN_PINKIE', 0x126: 'BTN_BASE', 0x127: 'BTN_BASE2', 0x128: 'BTN_BASE3', 0x129: 'BTN_BASE4',
           0x12a: 'BTN_BASE5', 0x12b: 'BTN_BASE6'}
# DirectInput -> XInput (konumsal: Dual Action 1 sol, 2 alt, 3 sağ, 4 üst; 9 geri/select, 10 start)
DINPUT_CEVIRI = {'BTN_TRIGGER': 'BTN_WEST', 'BTN_THUMB': 'BTN_SOUTH', 'BTN_THUMB2': 'BTN_EAST',
                 'BTN_TOP': 'BTN_NORTH', 'BTN_TOP2': 'BTN_TL', 'BTN_PINKIE': 'BTN_TR',
                 'BTN_BASE3': 'BTN_SELECT', 'BTN_BASE4': 'BTN_START', 'BTN_BASE5': 'BTN_THUMBL',
                 'BTN_BASE6': 'BTN_THUMBR', 'ABS_Z': 'ABS_RX', 'ABS_RZ': 'ABS_RY'}
OLAY = struct.Struct('llHHi')          # struct input_event (64-bit: timeval + type, code, value)
VITES = {0: 'BOŞ', 1: 'İLERİ', 2: 'GERİ'}


def kumanda_bul():
    """İlk joystick/gamepad evdev aygıtı (/dev/input/by-id/*-event-joystick)."""
    for y in sorted(glob.glob('/dev/input/by-id/*-event-joystick')):
        return os.path.realpath(y), os.path.basename(y)
    return None, None


class EvdevOkuyucu:
    def __init__(self, dev='auto'):
        ad = dev
        if dev in ('', 'auto', None):
            dev, ad = kumanda_bul()
            if dev is None:
                raise OSError('kumanda bulunamadı (/dev/input/by-id/*-event-joystick yok)')
        self.dev, self.ad = dev, ad
        self.fd = os.open(dev, os.O_RDONLY | os.O_NONBLOCK)
        self.absinfo = {}
        for kod in ABS_ADI:
            buf = array.array('i', [0] * 6)
            try:
                fcntl.ioctl(self.fd, 0x80184540 + kod, buf)      # EVIOCGABS
                self.absinfo[kod] = (buf[1], buf[2])             # min, max
            except OSError:
                pass
        # DirectInput mi? (XInput tuşu yoksa)
        self.dinput = not any(k in TUS_ADI and TUS_ADI[k].startswith('BTN_SOUTH') for k in self._tuslar())
        self.alinan = set()      # gerçek olay gelmiş eksenler (DirectInput ilk anda 0 = uç bildirir)

    def _tuslar(self):
        buf = array.array('B', [0] * 96)
        try:
            fcntl.ioctl(self.fd, 0x80604521, buf)               # EVIOCGBIT(EV_KEY, 96)
        except OSError:
            return []
        return [i for i in range(96 * 8) if buf[i // 8] & (1 << (i % 8))]

    def _olcekle(self, kod, v):
        mn, mx = self.absinfo.get(kod, (-32768, 32767))
        if kod in (0x10, 0x11) or mx - mn <= 2:                  # hat: -1/0/1 aynen
            return v
        if mn < 0 and mx >= 32000:                               # zaten XInput ölçeği
            return v
        orta = (mn + mx) / 2.0
        return int(round((v - orta) / ((mx - mn) / 2.0) * 32767))

    def oku(self):
        """[(ev_type, code_adi, state)] — `inputs.get_gamepad()` ile aynı biçim."""
        out = []
        while True:
            r, _, _ = select.select([self.fd], [], [], 0)
            if not r:
                break
            try:
                veri = os.read(self.fd, OLAY.size * 64)
            except BlockingIOError:
                break
            if not veri:
                raise OSError('kumanda bağlantısı koptu')
            for i in range(0, len(veri) - OLAY.size + 1, OLAY.size):
                _, _, tip, kod, deger = OLAY.unpack(veri[i:i + OLAY.size])
                if tip == EV_KEY and kod in TUS_ADI:
                    ad = TUS_ADI[kod]
                    out.append(('Key', DINPUT_CEVIRI.get(ad, ad) if self.dinput else ad, deger))
                elif tip == EV_ABS and kod in ABS_ADI:
                    ad = ABS_ADI[kod]
                    if self.dinput:
                        ad = DINPUT_CEVIRI.get(ad, ad)
                    self.alinan.add(ad)
                    out.append(('Absolute', ad, self._olcekle(kod, deger)))
        return out

    def close(self):
        try:
            os.close(self.fd)
        except OSError:
            pass


class BeemobsKumanda:
    """beemobs.py'nin monitor_gamepad() mantığı; CAN mesajları yerine araç durumunu tutar."""

    def __init__(self, dev='auto'):
        self.js = EvdevOkuyucu(dev)
        self.kontak = 0               # RC_Ignition
        self.vites = 0                # RC_SelectionGear 0 boş / 1 ileri / 2 geri
        self.gaz_pedal = 0            # RC_THRT_PEDAL_POSITION (0 veya 50..120)
        self.fren_per = 0             # AUTONOMOUS_BrakePedalMotor_PER (0..100)
        self.fren_en = 0              # AUTONOMOUS_BrakePedalMotor_EN
        self.direksiyon_pwm = 0       # 0 kapalı, 200 sağ, 70 sol
        self.el_freni = True          # araç el freni çekili başlar (güvenli)
        self.mesajlar = []

    def _log(self, s):
        self.mesajlar.append(s)

    def guncelle(self):
        """Olayları işler; bu çağrıdaki durum mesajlarını döner (beemobs.py'deki print'ler)."""
        self.mesajlar = []
        try:
            olaylar = self.js.oku()
        except OSError as e:
            self._hata(str(e))
            raise
        for _tip, code, state in olaylar:
            if code == 'ABS_HAT0Y' and state == -1:
                self.vites, self.kontak = 1, 1     # orijinalde msg yayınlanmıyor (yalnız alanlar set)
            if code == 'ABS_HAT0Y' and state == 1:
                self._log('beemobs thrt geri (CAN 0x800 [3]) — simde karşılığı yok')
            if code == 'BTN_START' and state:
                self.vites, self.kontak = 0, 1
                self.fren_per, self.fren_en = 0, 1
                self._log('beemobs start (kontak açık, vites boş)')
            if code == 'BTN_SELECT' and state:
                self.gaz_pedal = 0
                self.fren_per, self.fren_en = 0, 0
                self.vites, self.kontak = 0, 0
                self._log('beemobs stop (kontak kapalı)')
            if code == 'BTN_SOUTH' and state:
                self.vites = 2
                self._log('beemobs vites geri')
            if code == 'BTN_NORTH' and state == 1:
                self.el_freni = True
                self._log('el freni cek')
            if code == 'BTN_WEST' and state:
                self.vites = 1
                self._log('beemobs vites ileri')
            if code == 'BTN_EAST' and state:
                self.el_freni = False
                self._log('el freni indir')
            if code == 'ABS_X':
                self.direksiyon_pwm = 200 if state > 7500 else (70 if state < -7500 else 0)
            if code == 'ABS_RY':
                if state > 7000:                                   # fren
                    self.vites = 0
                    self.fren_en, self.fren_per = 1, 0
                    if state > 7100:
                        self.fren_per = int(100 * (state - 7100) / (34000 - 7100))
                    self.gaz_pedal = 0
                elif state < -6000:                                # gaz
                    self.gaz_pedal = 0
                    if state < -7500:
                        self.gaz_pedal = int((120 - 50) * (state + 7500) / (-33000 + 7500) + 50)
                    self.fren_per = 0
                else:
                    self.gaz_pedal = 0
                    self.fren_en, self.fren_per = 1, 0
        return self.mesajlar

    def _hata(self, s):
        """beemobs.py except bloğu: 'gamepad error fren aktif'."""
        self.gaz_pedal, self.direksiyon_pwm = 0, 0
        self.fren_en, self.fren_per = 1, 100

    def durum(self):
        return {'kontak': self.kontak, 'vites': VITES.get(self.vites, self.vites), 'gaz': self.gaz_pedal,
                'fren': self.fren_per, 'direksiyon': {200: 'SAĞ', 70: 'SOL'}.get(self.direksiyon_pwm, '-'),
                'el_freni': self.el_freni}

    def close(self):
        self.js.close()
