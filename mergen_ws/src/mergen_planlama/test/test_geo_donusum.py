# -*- coding: utf-8 -*-
"""lat/lon <-> xy gidis-donus (< 1 cm) ve MapDonusumu cerceve testleri (ROS'suz)."""
import math
import os
import sys

_BURASI = os.path.dirname(os.path.realpath(__file__))
_PKG_KOK = os.path.dirname(_BURASI)
if _PKG_KOK not in sys.path:
    sys.path.insert(0, _PKG_KOK)

from mergen_planlama.geo_donusum import (  # noqa: E402
    VARSAYILAN_GEOREF,
    MapDonusumu,
    enu_to_ll,
    ll_to_enu,
    ll_to_xy,
    tmerc_parametreleri,
    xy_to_ll,
)


def test_tmerc_ayristirma_ve_gidis_donus_1cm_alti():
    proj = tmerc_parametreleri(VARSAYILAN_GEOREF)
    assert abs(proj['lat0'] - 40.7903314) < 1e-9
    assert abs(proj['lon0'] - 29.50896659) < 1e-9

    # Gebze pisti etrafinda cesitli noktalar (-60..+60 m)
    test_noktalari = [
        (0.0, 0.0),
        (-35.489, -55.894),
        (-13.751, -39.105),
        (19.519, -18.665),
        (120.0, -240.0),
        (-450.0, 380.0),
    ]
    for x, y in test_noktalari:
        lat, lon = xy_to_ll(x, y, proj)
        x2, y2 = ll_to_xy(lat, lon, proj)
        hata_m = math.hypot(x2 - x, y2 - y)
        assert hata_m < 0.01  # < 1 cm (gercekte < 1e-9 m)
        assert hata_m < 1e-7

    # Ters yonde ll -> enu -> ll -> enu
    lat_t, lon_t = 40.7898375, 29.5085274
    e, n = ll_to_enu(lat_t, lon_t, proj['lat0'], proj['lon0'])
    lat2, lon2 = enu_to_ll(e, n, proj['lat0'], proj['lon0'])
    e2, n2 = ll_to_enu(lat2, lon2, proj['lat0'], proj['lon0'])
    assert math.hypot(e2 - e, n2 - n) < 1e-7


def test_map_donusumu_donuk_cerceveler():
    lat0, lon0 = 40.7903314, 29.50896659
    baz = 100.0
    # CARLA/Gazebo senaryosu: map x ekseni ENU'ya gore theta0 + meridyen yakinsamasina donuk
    for theta_deg in (0.0, 180.0, -139.0 - 0.92):
        th = math.radians(theta_deg)
        olcek = 0.9996
        ox, oy = 12.5, -7.3

        def gercek_map(e, n):
            # map = R(-th) * olcek * [e, n] + [ox, oy]  (map x ekseni ENU +th yonunde)
            c, s = math.cos(-th), math.sin(-th)
            return ox + olcek * (c * e - s * n), oy + olcek * (s * e + c * n)

        p0 = gercek_map(0.0, 0.0)
        pE = gercek_map(baz, 0.0)
        pN = gercek_map(0.0, baz)
        md = MapDonusumu(lat0, lon0, p0, pE, pN, baz_m=baz)

        lat_g, lon_g = enu_to_ll(-35.5, -55.9, lat0, lon0)
        mx, my = md.ll_to_map(lat_g, lon_g)
        gx, gy = gercek_map(-35.5, -55.9)
        assert math.hypot(mx - gx, my - gy) < 1e-6

        lat_r, lon_r = md.map_to_ll(mx, my)
        e_r, n_r = ll_to_enu(lat_r, lon_r, lat0, lon0)
        assert math.hypot(e_r - (-35.5), n_r - (-55.9)) < 1e-6

        # Yaw gidis-donus
        yaw_enu = math.radians(40.0)
        yaw_map = md.yaw_enu_to_map(yaw_enu)
        beklenen_map = math.atan2(math.sin(yaw_enu - th), math.cos(yaw_enu - th))
        assert abs(math.atan2(math.sin(yaw_map - beklenen_map), math.cos(yaw_map - beklenen_map))) < 1e-6
        yaw_geri = md.yaw_map_to_enu(yaw_map)
        assert abs(math.atan2(math.sin(yaw_geri - yaw_enu), math.cos(yaw_geri - yaw_enu))) < 1e-6
