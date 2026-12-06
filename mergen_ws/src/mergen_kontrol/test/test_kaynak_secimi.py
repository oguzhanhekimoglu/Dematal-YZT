# -*- coding: utf-8 -*-
"""yol_takip kaynak secimi (rota | serit | hibrit) birim testleri (ROS'suz)."""
import math
import os
import sys

_BURASI = os.path.dirname(os.path.realpath(__file__))
_PKG_KOK = os.path.dirname(_BURASI)
if _PKG_KOK not in sys.path:
    sys.path.insert(0, _PKG_KOK)

from mergen_kontrol.kaynak_secici import (  # noqa: E402
    hibrit_karistir,
    kaynak_coz,
    serit_agirligi_hesapla,
    serit_modu_komutu,
)


def test_kaynak_coz():
    assert kaynak_coz('rota') == 'rota'
    assert kaynak_coz('waypoint') == 'rota'
    assert kaynak_coz('serit') == 'serit'
    assert kaynak_coz('HIBRIT') == 'hibrit'
    assert kaynak_coz('rota + serit') == 'hibrit'
    assert kaynak_coz('gecersiz') is None


def test_hibrit_karisim_agirligi():
    # Guven 0.5 ve serit_agirlik 0.6 -> w = 0.6 * 0.5 = 0.3
    aci_rota = math.radians(2.0)
    aci_serit = math.radians(10.0)  # fark 8 deg <= 12 deg
    aci, v, w, etiket = hibrit_karistir(
        aci_rota_rad=aci_rota,
        v_rota=3.0,
        serit_gecerli=True,
        serit_yas_s=0.1,
        serit_aci_rad=aci_serit,
        serit_guven=0.5,
        serit_agirlik=0.6,
        zaman_asimi_s=0.5,
        guven_esik=0.4,
        max_fark_deg=12.0,
    )
    assert abs(w - 0.3) < 1e-9
    beklenen = 0.3 * aci_serit + 0.7 * aci_rota
    assert abs(aci - beklenen) < 1e-9
    assert v == 3.0
    assert etiket == 'rota + serit'


def test_hibrit_korumalar_sifir_agirlik():
    aci_rota = math.radians(2.0)
    aci_serit = math.radians(10.0)
    # 1) Bayat serit (> 0.5 s) -> w = 0
    w_bayat, neden1 = serit_agirligi_hesapla(True, 0.51, 0.9, aci_serit, aci_rota)
    assert w_bayat == 0.0 and neden1 == 'serit_bayat'

    # 2) Dusuk guven (< 0.4) -> w = 0
    w_guven, neden2 = serit_agirligi_hesapla(True, 0.1, 0.39, aci_serit, aci_rota)
    assert w_guven == 0.0 and neden2 == 'serit_guven_dusuk'

    # 3) Asiri aci farki (> 12 deg) -> w = 0
    w_fark, neden3 = serit_agirligi_hesapla(True, 0.1, 0.9, math.radians(20.0), aci_rota)
    assert w_fark == 0.0 and neden3 == 'aci_farki_buyuk'

    # Bayat seritte hibrit sonucu yalniz rota olmalidir
    aci, _, w, _ = hibrit_karistir(aci_rota, 2.5, True, 0.8, aci_serit, 0.9)
    assert w == 0.0
    assert abs(aci - aci_rota) < 1e-9


def test_serit_modu_bayat_ve_dusuk_guven_durur():
    # Taze ve guvenilir serit -> acar ve hiz verir
    aci, v, etiket = serit_modu_komutu(
        serit_gecerli=True,
        serit_yas_s=0.1,
        serit_aci_rad=0.15,
        serit_guven=0.8,
        hedef_hiz_karar=None,
        varsayilan_hiz=3.0,
    )
    assert abs(aci - 0.15) < 1e-9
    assert abs(v - 3.0) < 1e-9
    assert etiket == 'serit'

    # Bayat (> 0.5 s) -> dur
    aci_b, v_b, etiket_b = serit_modu_komutu(
        serit_gecerli=True,
        serit_yas_s=0.55,
        serit_aci_rad=0.15,
        serit_guven=0.9,
        hedef_hiz_karar=2.5,
        varsayilan_hiz=3.0,
    )
    assert aci_b == 0.0 and v_b == 0.0
    assert 'bayat' in etiket_b

    # Gelmemis serit -> dur
    assert serit_modu_komutu(False, float('inf'), 0.15, 0.9)[:2] == (0.0, 0.0)

    # Guven < esik -> dur
    assert serit_modu_komutu(True, 0.1, 0.15, 0.35)[:2] == (0.0, 0.0)

    # Karar dur -> dur
    assert serit_modu_komutu(True, 0.1, 0.15, 0.9, hedef_hiz_karar=0.0, karar_dur=True)[:2] == (0.0, 0.0)
