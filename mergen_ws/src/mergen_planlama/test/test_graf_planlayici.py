# -*- coding: utf-8 -*-
"""GrafPlanlayici sentetik graf, kopukluk atlama ve uzatma_m testleri (ROS'suz)."""
import math
import os
import sys

import numpy as np
import pytest

_BURASI = os.path.dirname(os.path.realpath(__file__))
_PKG_KOK = os.path.dirname(_BURASI)
if _PKG_KOK not in sys.path:
    sys.path.insert(0, _PKG_KOK)

from mergen_planlama.geo_donusum import VARSAYILAN_GEOREF  # noqa: E402
from mergen_planlama.graf_planlayici import GrafPlanlayici, YolBulunamadiHatasi  # noqa: E402


def _serit_dugumleri(bas_x, bas_y, yaw_deg, adet, adim_m=1.0, id_ofset=0, sonu_bagla=True):
    rad = math.radians(yaw_deg)
    c, s = math.cos(rad), math.sin(rad)
    dugumler = []
    for k in range(adet):
        idx = id_ofset + k
        sonraki = [idx + 1] if (k < adet - 1 and sonu_bagla) else []
        dugumler.append({
            'id': idx,
            'x': bas_x + k * adim_m * c,
            'y': bas_y + k * adim_m * s,
            'yaw': yaw_deg,
            'sonraki': sonraki,
        })
    return dugumler


def test_normal_rota_ve_uzatma_graf_uzerinde():
    # 0 -> 19: +X yonunde 19 m duz yol (1 m adim, 20 dugum)
    dugumler = _serit_dugumleri(0.0, 0.0, 0.0, 20, adim_m=1.0)
    gp = GrafPlanlayici({'cerceve': 'enu', 'georeference': VARSAYILAN_GEOREF, 'dugumler': dugumler})

    noktalar = [
        ('arac', 1.0, 0.1, 0.0),
        ('gorev_1', 6.0, 0.0, 0.0),
        ('park_giris', 12.0, 0.0, 0.0),
    ]
    uyarilar = []
    xy, yaw_rad, hedefler = gp.rota(noktalar, uyari=uyarilar.append, uzatma_m=3.0)

    assert uyarilar == []
    assert hedefler['gorev_1'] < hedefler['park_giris']
    # park_giris (x=12) sonrasinda graf boyunca +3 m uzama -> son nokta x=15
    assert abs(xy[hedefler['park_giris'], 0] - 12.0) < 1e-6
    assert abs(xy[-1, 0] - 15.0) < 1e-6
    assert np.all(np.abs(yaw_rad) < 1e-6)


def test_kopukluk_atlama_ve_son_duz_uzatma():
    # Yol A: x=0..6 (0..6 dugumleri)
    # 7 m bosluk (kopru_m=2.0 asar, atlama_m=15.0 icinde)
    # Yol B: x=13..20 (7..14 dugumleri)
    yol_a = _serit_dugumleri(0.0, 0.0, 0.0, 7, id_ofset=0)
    yol_b = _serit_dugumleri(13.0, 0.0, 0.0, 8, id_ofset=7)
    gp = GrafPlanlayici({'cerceve': 'enu', 'dugumler': yol_a + yol_b})

    uyarilar = []
    # Son hedef x=20 (yol B'nin en son dugumu -> graf bitiyor, kalan 3 m duz uzatilmali)
    xy, yaw_rad, hedefler = gp.rota(
        [('arac', 0.0, 0.0, 0.0), ('park_giris', 20.0, 0.0, 0.0)],
        uyari=uyarilar.append,
        uzatma_m=3.0,
        aralik_m=0.5,
    )

    assert len(uyarilar) == 1
    assert 'atlamali' in uyarilar[0]
    assert '1 atlama' in uyarilar[0]
    assert abs(xy[hedefler['park_giris'], 0] - 20.0) < 1e-6
    assert abs(xy[-1, 0] - 23.0) < 1e-6
    assert abs(yaw_rad[-1]) < 1e-6


def test_kisa_kopru_ve_yon_ayrimi():
    # Ters yonlu ust uste iki serit: birine dogru yonle, digerine ters yonle oturtma
    ileri_serit = _serit_dugumleri(0.0, 0.0, 0.0, 10, id_ofset=0)
    ters_serit = _serit_dugumleri(9.0, 0.2, 180.0, 10, id_ofset=10)
    # Kisa 1.0 m kavsak koprusu: dugum 9 -> dugum 20 (ikisi de yaw=0)
    devam_serit = _serit_dugumleri(10.0, 0.0, 0.0, 6, id_ofset=20)
    gp = GrafPlanlayici({'cerceve': 'enu', 'dugumler': ileri_serit + ters_serit + devam_serit})

    # Ters seride degil, ileri serideki dugum 0'a oturmali
    idx_bas = gp.oturt(5.0, 0.1, yaw_deg=0.0)
    assert idx_bas < 10

    uyarilar = []
    xy, _, _ = gp.rota(
        [('arac', 0.0, 0.0, 0.0), ('hedef', 15.0, 0.0, 0.0)],
        uyari=uyarilar.append,
        uzatma_m=0.0,
    )
    # 1.0 m kopru normal grafikte (< 2.0 m) cozuldugu icin atlama uyarisi olmamali
    assert uyarilar == []
    assert abs(xy[-1, 0] - 15.0) < 1e-6


def test_ulasilamayan_hedef_hata():
    yol_a = _serit_dugumleri(0.0, 0.0, 0.0, 5, id_ofset=0)
    # 50 m uzakta kopuk yol (> atlama_m=15.0)
    yol_b = _serit_dugumleri(55.0, 0.0, 0.0, 5, id_ofset=5)
    gp = GrafPlanlayici({'cerceve': 'enu', 'dugumler': yol_a + yol_b})

    with pytest.raises(YolBulunamadiHatasi):
        gp.rota([('arac', 0.0, 0.0, 0.0), ('hedef', 58.0, 0.0, 0.0)])
