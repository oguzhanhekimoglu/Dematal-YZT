# -*- coding: utf-8 -*-
"""osm_serit Pure Pursuit geometri ve olcek testleri (ROS/CARLA bagimsiz)."""
import math
import os
import sys

import numpy as np
import pytest

_BURASI = os.path.dirname(os.path.realpath(__file__))
_PKG_KOK = os.path.dirname(_BURASI)
if _PKG_KOK not in sys.path:
    sys.path.insert(0, _PKG_KOK)

from demetal_lane.osm_serit import (  # noqa: E402
    SeritTakipci3D,
    eski_pure_pursuit_aci_deg,
    pure_pursuit_egrisi_hesapla,
    pure_pursuit_nokta_aci_deg,
)


def _sentetik_cember_polinomu(yaricap_m: float, kamera_arka_aks_m: float, yon: float = 1.0):
    """Arka aksa teget R yaricapli cemberin kamera X cercevesindeki 2. derece polinomu.

    yon = +1.0 -> sol viraj (+Y), -1.0 -> sag viraj (-Y).
    """
    xs_cam = np.linspace(1.4, 5.5, 40)
    xs_arka = xs_cam + kamera_arka_aks_m
    ys = yon * (yaricap_m - np.sqrt(yaricap_m * yaricap_m - xs_arka * xs_arka))
    return np.polyfit(xs_cam, ys, 2)


def test_duz_yolda_aci_sifir():
    hedef_3d = np.array([0.0, 0.0, 0.0])
    aci_deg, _, _ = pure_pursuit_egrisi_hesapla(
        hedef_3d,
        aks_mesafesi_m=1.50,
        kamera_arka_aks_m=1.70,
        aci_kazanc=1.0,
        max_aci_deg=25.0,
    )
    assert aci_deg == 0.0


@pytest.mark.parametrize('yaricap_m', [20.0, 10.0])
def test_sabit_yaricapli_virajda_ackermann_acisi(yaricap_m):
    L = 1.50
    d_cam = 1.70
    hedef_sol = _sentetik_cember_polinomu(yaricap_m, d_cam, yon=+1.0)
    aci_sol_deg, x_bakis, y_bakis = pure_pursuit_egrisi_hesapla(
        hedef_sol,
        aks_mesafesi_m=L,
        kamera_arka_aks_m=d_cam,
        aci_kazanc=1.0,
        max_aci_deg=25.0,
    )
    beklenen_deg = math.degrees(math.atan(L / yaricap_m))

    # REP-103: sol virajda (+)
    assert aci_sol_deg > 0.0
    assert abs(aci_sol_deg - beklenen_deg) <= 1.0
    # lane_follow_node donusumu: angle = -direksiyon, /serit/durum aci_rad = radians(-angle) -> + sol
    angle_line = -aci_sol_deg
    aci_rad_rep103 = math.radians(-angle_line)
    assert aci_rad_rep103 > 0.0
    assert x_bakis >= 3.2 and y_bakis > 0.0

    # Sag viraj simetrik (-)
    hedef_sag = _sentetik_cember_polinomu(yaricap_m, d_cam, yon=-1.0)
    aci_sag_deg, _, _ = pure_pursuit_egrisi_hesapla(
        hedef_sag,
        aks_mesafesi_m=L,
        kamera_arka_aks_m=d_cam,
        aci_kazanc=1.0,
        max_aci_deg=25.0,
    )
    assert aci_sag_deg < 0.0
    assert abs(aci_sag_deg + beklenen_deg) <= 1.0


def test_eski_formul_ayni_girdide_yaklasik_2_6_kat_buyuk_aci_verir():
    # Ayni bakis noktasinda (arka aks cercevesi: L=2.10*1.85 vs L=1.50*1.0 -> 2.10*1.85/1.50 = 2.59x)
    L = 1.50
    R = 20.0
    x = 5.0
    y = R - math.sqrt(R * R - x * x)

    yeni_deg = pure_pursuit_nokta_aci_deg(
        x, y, aks_mesafesi_m=L, kamera_arka_aks_m=0.0, aci_kazanc=1.0, max_aci_deg=25.0
    )
    eski_deg = eski_pure_pursuit_aci_deg(x, y)

    oran = eski_deg / yeni_deg
    assert 2.4 <= oran <= 2.7

    # Kamera cercevesi ofseti olmadan tam eski davranis (d_cam=1.70 ile R=10 m'de doyma)
    hedef_r10 = _sentetik_cember_polinomu(10.0, 1.70, yon=+1.0)
    yeni_r10, xb10, yb10 = pure_pursuit_egrisi_hesapla(
        hedef_r10, aks_mesafesi_m=L, kamera_arka_aks_m=1.70, aci_kazanc=1.0, max_aci_deg=25.0
    )
    eski_r10 = eski_pure_pursuit_aci_deg(xb10, yb10)
    assert yeni_r10 < 10.0
    assert eski_r10 >= 30.0  # eski kod max_angle=30 deg sinirinda doyar -> hibritte reddedilir


def test_max_aci_siniri_ve_parametre_guncelleme():
    # Keskin sapmada max_aci_deg=25.0 sinirina kirpilir
    kirpilan = pure_pursuit_nokta_aci_deg(
        2.0, 3.0, aks_mesafesi_m=1.50, kamera_arka_aks_m=0.0, aci_kazanc=1.0, max_aci_deg=25.0
    )
    assert kirpilan == 25.0

    # KTR gercek arac dingili (1.15 m) ve geriye uyumlu aci_kazanc=1.85 ayarlanabilmeli
    ktr_aci = pure_pursuit_nokta_aci_deg(
        5.0, 0.5, aks_mesafesi_m=1.15, kamera_arka_aks_m=0.0, aci_kazanc=1.85, max_aci_deg=25.0
    )
    beklenen = math.degrees(math.atan(1.15 * (2.0 * 0.5) / (5.0 * 5.0 + 0.5 * 0.5))) * 1.85
    assert math.isclose(ktr_aci, beklenen, rel_tol=1e-6)

    takipci = SeritTakipci3D({}, ayar_dosyasi=None)
    assert takipci.aks_mesafesi_m == 1.50
    assert takipci.kamera_arka_aks_m == 1.70
    assert takipci.aci_kazanc == 1.0
    assert takipci.max_aci_deg == 25.0
    takipci.pp_parametreleri_ayarla(
        aks_mesafesi_m=1.15, kamera_arka_aks_m=1.20, aci_kazanc=1.85, max_aci_deg=28.0
    )
    assert (takipci.aks_mesafesi_m, takipci.kamera_arka_aks_m, takipci.aci_kazanc, takipci.max_aci_deg) == (
        1.15,
        1.20,
        1.85,
        28.0,
    )
