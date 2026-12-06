# -*- coding: utf-8 -*-
"""HizPID doyum, anti-windup ve fren esigi birim testleri (ROS'suz)."""
import os
import sys

_BURASI = os.path.dirname(os.path.realpath(__file__))
_PKG_KOK = os.path.dirname(_BURASI)
if _PKG_KOK not in sys.path:
    sys.path.insert(0, _PKG_KOK)

from mergen_kontrol.hiz_pid import HizPID  # noqa: E402


def test_pi_cikisi_ve_doyum():
    pid = HizPID(kp=0.25, ki=0.05, kd=0.0, max_throttle=0.6, max_brake=1.0)
    # Kucuk hata: P + I doyum altinda
    thr, brk = pid.hesapla(hedef_hiz=1.0, mevcut_hiz=0.0, dt=0.1)
    assert abs(thr - (0.25 * 1.0 + 0.05 * 0.1)) < 1e-9
    assert brk == 0.0

    # Buyuk hata: max_throttle = 0.6 doyumunda kesilir
    thr_buyuk, brk_buyuk = pid.hesapla(hedef_hiz=10.0, mevcut_hiz=0.0, dt=0.1)
    assert abs(thr_buyuk - 0.6) < 1e-9
    assert brk_buyuk == 0.0


def test_anti_windup_doyumda_integral_sismez():
    pid = HizPID(kp=0.25, ki=0.05, kd=0.0, max_throttle=0.6, integral_sinir=5.0)
    # Ilk adimda hata=10 -> u_aday = 2.5 + 0.05*(0.5) > 0.6 -> ust doyum, integral birikmemeli
    for _ in range(50):
        thr, brk = pid.hesapla(hedef_hiz=10.0, mevcut_hiz=0.0, dt=0.1)
        assert abs(thr - 0.6) < 1e-9
        assert brk == 0.0
    assert abs(pid.integral) < 1e-9

    # Negatif doyumda da integral sismemeli
    pid.sifirla()
    for _ in range(50):
        thr, brk = pid.hesapla(hedef_hiz=0.0, mevcut_hiz=10.0, dt=0.1)
        assert thr == 0.0
        assert abs(brk - 1.0) < 1e-9
    assert abs(pid.integral) < 1e-9


def test_fren_ve_fren_esigi():
    pid = HizPID(kp=0.25, ki=0.05, fren_esigi=0.05)
    # Kucuk negatif cikis fren esiginin icindeyse (0, 0) donmeli
    thr, brk = pid.hesapla(hedef_hiz=1.0, mevcut_hiz=1.1, dt=0.1)
    assert thr == 0.0
    assert brk == 0.0

    # Buyuk negatif hata fren uretir
    thr2, brk2 = pid.hesapla(hedef_hiz=0.0, mevcut_hiz=2.0, dt=0.1)
    assert thr2 == 0.0
    assert brk2 > 0.4


def test_sifirla_ve_gecersiz_dt():
    pid = HizPID(kp=0.25, ki=0.05)
    pid.hesapla(2.0, 1.0, 0.5)
    assert pid.integral > 0.0
    pid.sifirla()
    assert pid.integral == 0.0
    assert pid.hesapla(2.0, 1.0, 0.0) == (0.0, 0.0)
