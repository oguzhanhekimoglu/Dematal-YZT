# -*- coding: utf-8 -*-
"""Yerel planlayici (rota kaydirma) geometri, hafiza, histerezis ve carpisma testleri."""
import math
import os
import sys

import numpy as np

_BURASI = os.path.dirname(os.path.realpath(__file__))
_PKG_KOK = os.path.dirname(_BURASI)
if _PKG_KOK not in sys.path:
    sys.path.insert(0, _PKG_KOK)

from mergen_planlama.yerel_kaydirma import (  # noqa: E402
    YerelKaydirmaPlanlayici,
    engel_hiz_coz,
    giris_mesafesi_hesapla,
    statik_engel_mi,
)


def _duz_yol(uzunluk_m=60.0, adim_m=0.5):
    xs = np.arange(0.0, uzunluk_m + 1e-9, adim_m)
    return np.column_stack([xs, np.zeros_like(xs)])


def test_serit_ortasi_engel_kaydirma_ve_giris_mesafesi():
    yol = _duz_yol(60.0, 0.5)
    planlayici = YerelKaydirmaPlanlayici(
        arac_genislik_m=1.22,
        arac_uzunluk_m=3.2,
        on_uc_m=1.8,
        guvenlik_payi_m=0.6,
        cikis_m=8.0,
    )
    # Duz yol, x=25 m'de 1.5 m genislikli, 2.0 m uzunluklu engel (s0=24, s1=26)
    gozlem = [{'class_id': 'statik', 'x': 25.0, 'y': 0.0, 'yaw': 0.0, 'sx': 2.0, 'sy': 1.5}]
    sonuc = planlayici.guncelle(yol, arac_x=0.0, arac_y=0.0, arac_yaw=0.0,
                                arac_hiz_ms=2.0, gozlemler=gozlem, zaman_s=10.0)

    assert sonuc['durum'] == 'sakiniyor'
    assert sonuc['taraf'] == 'sol'
    # d >= 0.6 + 1.22/2 + 1.5/2 = 0.6 + 0.61 + 0.75 = 1.96 m
    assert sonuc['kaydirma_m'] >= 0.6 + 0.61 + 0.75 - 1e-6

    # Giris mesafesi L_g = clamp(1.5 * 2.0 * 3, 6, 10) = 9.0 m -> [s0-1-9, s0-1] = [14.0, 23.0]
    assert math.isclose(giris_mesafesi_hesapla(0.0), 6.0)
    assert math.isclose(giris_mesafesi_hesapla(2.0), 9.0)
    assert math.isclose(giris_mesafesi_hesapla(5.0), 10.0)
    xy = sonuc['xy']
    # Cok erken (x <= 14.0) kaydirma olmamali
    assert np.allclose(xy[xy[:, 0] <= 14.0, 1], 0.0, atol=1e-6)
    # Tam kaydirma araliginda [s0-1=23, s1+3.2+1=30.2] y >= 1.96
    tam = xy[(xy[:, 0] >= 23.0) & (xy[:, 0] <= 30.2)]
    assert len(tam) > 0
    assert np.all(tam[:, 1] >= 1.96 - 1e-6)
    # Cikis L_c = 8 m sonrasi (x >= 38.2) /plan'a (y=0) doner
    cikis = xy[xy[:, 0] >= 38.5]
    assert len(cikis) > 0
    assert np.allclose(cikis[:, 1], 0.0, atol=1e-6)


def test_cikista_engel_gecilince_plana_donus():
    yol = _duz_yol(60.0, 0.5)
    planlayici = YerelKaydirmaPlanlayici(arac_genislik_m=1.22, arac_uzunluk_m=3.2, cikis_m=8.0)
    gozlem = [{'class_id': 'statik', 'x': 20.0, 'y': 0.0, 'yaw': 0.0, 'sx': 2.0, 'sy': 1.5}]

    s1 = planlayici.guncelle(yol, arac_x=0.0, arac_y=0.0, arac_yaw=0.0,
                             arac_hiz_ms=2.0, gozlemler=gozlem, zaman_s=1.0)
    assert s1['durum'] == 'sakiniyor'

    # s1=21, tam_bit = 21 + 3.2 + 1 = 25.2, cikis_bit = 33.2. Arac x=34.0'da serbest ve /plan kopyasi
    s2 = planlayici.guncelle(yol, arac_x=34.0, arac_y=0.0, arac_yaw=0.0,
                             arac_hiz_ms=2.0, gozlemler=[], zaman_s=1.5)
    assert s2['durum'] == 'serbest'
    assert np.allclose(s2['xy'], yol, atol=1e-9)


def test_sol_dolu_sag_secimi_ve_iki_taraf_dolu_kapali():
    yol = _duz_yol(60.0, 0.5)
    planlayici = YerelKaydirmaPlanlayici(arac_genislik_m=1.22, arac_uzunluk_m=3.2)

    # 1) Orta + sol serit (y=2.2) dolu, sag bos -> SAG secmeli
    gozlem_sag = [
        {'class_id': 'statik', 'x': 25.0, 'y': 0.0, 'yaw': 0.0, 'sx': 2.0, 'sy': 1.5},
        {'class_id': 'statik', 'x': 25.0, 'y': 2.2, 'yaw': 0.0, 'sx': 3.0, 'sy': 1.5},
    ]
    s_sag = planlayici.guncelle(yol, 0.0, 0.0, 0.0, 2.0, gozlem_sag, 1.0)
    assert s_sag['durum'] == 'sakiniyor'
    assert s_sag['taraf'] == 'sag'
    tam = s_sag['xy'][(s_sag['xy'][:, 0] >= 23.0) & (s_sag['xy'][:, 0] <= 29.0)]
    assert np.all(tam[:, 1] <= -1.96 + 1e-6)

    # 2) Iki taraf da dolu -> durum=kapali
    planlayici.hafiza_temizle()
    gozlem_kapali = gozlem_sag + [
        {'class_id': 'statik', 'x': 25.0, 'y': -2.2, 'yaw': 0.0, 'sx': 3.0, 'sy': 1.5},
    ]
    s_kap = planlayici.guncelle(yol, 0.0, 0.0, 0.0, 2.0, gozlem_kapali, 2.0)
    assert s_kap['durum'] == 'kapali'
    assert s_kap['taraf'] == 'yok'
    assert np.allclose(s_kap['xy'], yol, atol=1e-9)


def test_yan_seritteki_engel_serbest():
    yol = _duz_yol(60.0, 0.5)
    planlayici = YerelKaydirmaPlanlayici(arac_genislik_m=1.22, arac_uzunluk_m=3.2)
    gozlem = [{'class_id': 'statik', 'x': 25.0, 'y': 3.5, 'yaw': 0.0, 'sx': 4.0, 'sy': 1.8}]
    sonuc = planlayici.guncelle(yol, 0.0, 0.0, 0.0, 2.0, gozlem, 5.0)
    assert sonuc['durum'] == 'serbest'
    assert np.allclose(sonuc['xy'], yol, atol=1e-9)


def test_algi_bir_kare_dusunce_yol_degismez_ve_histerezis():
    yol = _duz_yol(60.0, 0.5)
    planlayici = YerelKaydirmaPlanlayici(engel_hafiza_s=2.0, konum_histerezis_m=0.5)
    gozlem = [{'class_id': 'statik', 'x': 25.0, 'y': 0.0, 'yaw': 0.0, 'sx': 2.0, 'sy': 1.5}]

    s0 = planlayici.guncelle(yol, 0.0, 0.0, 0.0, 2.0, gozlem, 10.0)
    assert s0['durum'] == 'sakiniyor'

    # 1-2 kare algi dusse bile (< 2.0 s) yol birebir ayni kalir
    s_dus = planlayici.guncelle(yol, 0.5, 0.0, 0.0, 2.0, [], 10.2)
    assert s_dus['durum'] == 'sakiniyor'
    assert np.array_equal(s_dus['xy'], s0['xy'])

    # Engel konumu <= 0.5 m (0.3 m) degisirse yol yeniden hesaplanmaz (histerezis)
    gozlem_kucuk = [{'class_id': 'statik', 'x': 25.2, 'y': 0.2, 'yaw': 0.0, 'sx': 2.0, 'sy': 1.5}]
    s_hist = planlayici.guncelle(yol, 1.0, 0.0, 0.0, 2.0, gozlem_kucuk, 10.4)
    assert np.array_equal(s_hist['xy'], s0['xy'])

    # Engel konumu > 0.5 m (0.8 m) degisirse yol yeniden hesaplanir
    gozlem_buyuk = [{'class_id': 'statik', 'x': 25.8, 'y': 0.3, 'yaw': 0.0, 'sx': 2.0, 'sy': 1.5}]
    s_yeni = planlayici.guncelle(yol, 1.5, 0.0, 0.0, 2.0, gozlem_buyuk, 10.6)
    assert not np.array_equal(s_yeni['xy'], s0['xy'])
    assert s_yeni['kaydirma_m'] > s0['kaydirma_m']

    # 2.0 s'den fazla algilanmazsa unutulur -> serbest
    s_unut = planlayici.guncelle(yol, 2.0, 0.0, 0.0, 2.0, [], 12.8)
    assert s_unut['durum'] == 'serbest'


def test_hiz_ile_statik_dinamik_ayrimi():
    assert math.isclose(engel_hiz_coz('42|v=0.12'), 0.12)
    assert engel_hiz_coz('42') is None
    assert statik_engel_mi('statik', None) is True
    assert statik_engel_mi('arac', 0.1) is True
    assert statik_engel_mi('arac', 1.5) is False
    assert statik_engel_mi('arac', None) is False
    assert statik_engel_mi('yaya', 0.0) is False

    yol = _duz_yol(60.0, 0.5)
    planlayici = YerelKaydirmaPlanlayici()
    # Hareketli arac -> yerel planlayici kaydirmaz (BT dinamik engel kurali durdurur)
    dinamik = [{'class_id': 'arac', 'x': 25.0, 'y': 0.0, 'yaw': 0.0, 'sx': 4.0, 'sy': 1.8, 'hiz_ms': 2.0}]
    s_din = planlayici.guncelle(yol, 0.0, 0.0, 0.0, 2.0, dinamik, 1.0)
    assert s_din['durum'] == 'serbest'

    # Park etmis arac (|v| < 0.3) -> statik engel olarak kaydirir
    park = [{'class_id': 'arac', 'x': 25.0, 'y': 0.0, 'yaw': 0.0, 'sx': 4.0, 'sy': 1.8, 'hiz_ms': 0.05}]
    s_park = planlayici.guncelle(yol, 0.0, 0.0, 0.0, 2.0, park, 2.0)
    assert s_park['durum'] == 'sakiniyor'
    assert s_park['kaydirma_m'] >= 0.6 + 0.61 + 0.9 - 1e-6
