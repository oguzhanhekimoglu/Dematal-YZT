# -*- coding: utf-8 -*-
"""serit_gt.py birim testleri (CARLA sunucusuz)."""
import math
import os
import sys

import numpy as np

_BURASI = os.path.dirname(os.path.realpath(__file__))
_PKG_KOK = os.path.dirname(_BURASI)
if _PKG_KOK not in sys.path:
    sys.path.insert(0, _PKG_KOK)

from demetal_lane.serit_gt import serit_gt_olustur, teker_yerel_konumlari  # noqa: E402


class _Loc:
    def __init__(self, x=0.0, y=0.0, z=0.0):
        self.x = float(x)
        self.y = float(y)
        self.z = float(z)


class _Rot:
    def __init__(self, yaw=0.0):
        self.yaw = float(yaw)


class _Tf:
    def __init__(self, loc, rot=None):
        self.location = loc
        self.rotation = rot or _Rot(0.0)

    def get_inverse_matrix(self):
        th = math.radians(self.rotation.yaw)
        c, s = math.cos(th), math.sin(th)
        R_inv = np.array([[c, s, 0.0], [-s, c, 0.0], [0.0, 0.0, 1.0]], dtype=float)
        t = np.array([self.location.x, self.location.y, self.location.z], dtype=float)
        M = np.eye(4, dtype=float)
        M[:3, :3] = R_inv
        M[:3, 3] = -R_inv @ t
        return M

    def transform(self, loc):
        th = math.radians(self.rotation.yaw)
        c, s = math.cos(th), math.sin(th)
        return _Loc(
            self.location.x + c * loc.x - s * loc.y,
            self.location.y + s * loc.x + c * loc.y,
            self.location.z + loc.z,
        )


class _Wheel:
    def __init__(self, x_cm, y_cm, z_cm):
        self.position = _Loc(x_cm, y_cm, z_cm)


class _Phys:
    def __init__(self, wheels):
        self.wheels = wheels


class _Vehicle:
    def __init__(self, tf, wheels):
        self._tf = tf
        self._phys = _Phys(wheels)

    def get_transform(self):
        return self._tf

    def get_physics_control(self):
        return self._phys


class _Wp:
    def __init__(self, road_id, lane_id, cx, cy, yaw=0.0, lane_width=3.5, is_junction=False):
        self.road_id = road_id
        self.lane_id = lane_id
        self.transform = _Tf(_Loc(cx, cy, 0.0), _Rot(yaw))
        self.lane_width = lane_width
        self.is_junction = is_junction

    def _ilerlet(self, d):
        y = math.radians(self.transform.rotation.yaw)
        loc = self.transform.location
        return [_Wp(self.road_id, self.lane_id, loc.x + d * math.cos(y), loc.y + d * math.sin(y),
                    self.transform.rotation.yaw, self.lane_width, self.is_junction)]

    def next(self, d):
        return self._ilerlet(d)

    def previous(self, d):
        return self._ilerlet(-d)


class _Map:
    def __init__(self, fn):
        self._fn = fn

    def get_waypoint(self, loc, project_to_road=False):
        assert project_to_road is False
        return self._fn(loc)


def test_teker_yerel_ve_serit_gt_yol_disi():
    # Arac (10, 0), yaw=0. Tekerler dunyada cm cinsinden
    tf = _Tf(_Loc(10.0, 0.0, 0.0), _Rot(0.0))
    wheels = [
        _Wheel(1100, -50, 25),   # on_sol
        _Wheel(1100, 50, 25),    # on_sag
        _Wheel(950, -50, 25),    # arka_sol
        _Wheel(950, 50, 25),     # arka_sag
    ]
    veh = _Vehicle(tf, wheels)
    yerel = teker_yerel_konumlari(veh)
    assert [a for a, _ in yerel] == ['on_sol', 'on_sag', 'arka_sol', 'arka_sag']

    # Sag taraf y > 1.75 m yol disi (None)
    def wp_fn(loc):
        if loc.y > 1.75:
            return None
        return _Wp(road_id=1, lane_id=-1, cx=loc.x, cy=0.0, yaw=0.0, lane_width=3.5)

    # Araci saga kaydir (y=1.50 -> sag tekerler y=2.00 > 1.75 yol_disi)
    veh._tf = _Tf(_Loc(10.0, 1.50, 0.0), _Rot(0.0))
    gt = serit_gt_olustur(_Map(wp_fn), veh, yerel, zaman_s=5.0, hiz_ms=2.0, location_cls=_Loc)
    by_ad = {t['ad']: t for t in gt['tekerler']}
    assert by_ad['on_sag']['yol_disi'] is True
    assert by_ad['arka_sag']['yol_disi'] is True
    assert by_ad['on_sol']['yol_disi'] is False
    assert by_ad['on_sol']['kendi_seridi'] is True
    assert math.isclose(by_ad['on_sol']['yanal_uzaklik_m'], 1.0, abs_tol=1e-4)
    assert math.isclose(by_ad['on_sol']['yari_genislik_m'], 1.75, abs_tol=1e-4)
    assert gt['arac']['yon_uygun'] is True


def test_road_id_siniri_kendi_seridi_ve_karsi_serit():
    tf = _Tf(_Loc(0.0, 0.0, 0.0), _Rot(0.0))
    wheels = [
        _Wheel(100, -50, 25),
        _Wheel(100, 50, 25),
        _Wheel(-50, -50, 25),
        _Wheel(-50, 50, 25),
    ]
    veh = _Vehicle(tf, wheels)
    yerel = teker_yerel_konumlari(veh)

    # x >= 0.5 -> road_id=2 (ayni serit devami); y < -1.75 -> lane_id=1 (karsi serit)
    def wp_fn(loc):
        rid = 2 if loc.x >= 0.5 else 1
        if loc.y < -1.75:
            return _Wp(road_id=rid, lane_id=1, cx=loc.x, cy=-3.5, yaw=180.0, lane_width=3.5)
        return _Wp(road_id=rid, lane_id=-1, cx=loc.x, cy=0.0, yaw=0.0, lane_width=3.5)

    gt_duz = serit_gt_olustur(_Map(wp_fn), veh, yerel, zaman_s=1.0, hiz_ms=3.0, location_cls=_Loc)
    assert all(t['kendi_seridi'] is True for t in gt_duz['tekerler'])

    # Sola tasma: arac y=-1.5 -> sol tekerler y=-2.0 (lane_id=1, karsi serit)
    veh._tf = _Tf(_Loc(0.0, -1.5, 0.0), _Rot(0.0))
    gt_tas = serit_gt_olustur(_Map(wp_fn), veh, yerel, zaman_s=2.0, hiz_ms=3.0, location_cls=_Loc)
    by_ad = {t['ad']: t for t in gt_tas['tekerler']}
    # 07.12: yanal uzaklik aracin KENDI seridine gore; sol tekerler cizgiyi 0.25 m asti
    assert by_ad['on_sol']['yanal_uzaklik_m'] > by_ad['on_sol']['yari_genislik_m']
    assert by_ad['arka_sol']['yanal_uzaklik_m'] > by_ad['arka_sol']['yari_genislik_m']
    assert by_ad['on_sag']['yanal_uzaklik_m'] < by_ad['on_sag']['yari_genislik_m']


def test_kisa_yol_parcalari_ortadaki_araci_disarida_saymaz():
    # 07.12 CARLA hatasi: gebze'de duran aracin 4 tekeri 4 ayri road_id'ye dusuyordu -> 2 teker 'disarida' sayiliyordu
    veh = _Vehicle(_Tf(_Loc(0.0, 0.0, 0.0), _Rot(0.0)),
                   [_Wheel(100, -50, 25), _Wheel(100, 50, 25), _Wheel(-50, -50, 25), _Wheel(-50, 50, 25)])
    yerel = teker_yerel_konumlari(veh)

    def wp_fn(loc):
        rid = 60 + int(loc.x > 0) * 2 + int(loc.y > 0)   # her ceyrek ayri yol parcasi
        return _Wp(road_id=rid, lane_id=-1, cx=loc.x, cy=0.0, yaw=0.0, lane_width=3.0)

    gt = serit_gt_olustur(_Map(wp_fn), veh, yerel, zaman_s=1.0, hiz_ms=0.0, location_cls=_Loc)
    assert len({t['road_id'] for t in gt['tekerler']}) == 4
    for t in gt['tekerler']:
        assert t['kendi_seridi'] is True
        assert math.isclose(t['yanal_uzaklik_m'], 0.5, abs_tol=1e-4)
