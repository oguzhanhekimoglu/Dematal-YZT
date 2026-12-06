# -*- coding: utf-8 -*-
"""CARLA ideal_algi.py koordinat donusumu ve vision_msgs donusturme testleri (CARLA sunucusuz)."""
import math
import os
import sys

import numpy as np
from builtin_interfaces.msg import Time as TimeMsg

_BURASI = os.path.dirname(os.path.realpath(__file__))
_PKG_KOK = os.path.dirname(_BURASI)
if _PKG_KOK not in sys.path:
    sys.path.insert(0, _PKG_KOK)

from demetal_lane.ideal_algi import (  # noqa: E402
    carla_engel_sinifi,
    carla_goreceli_yaw,
    carla_isik_durumu,
    carla_levha_sinifi,
    dunya_to_base_link,
    engelleri_ayristir,
    enu_to_carla_pose,
    gt_mesajlari_olustur,
)


class _Loc:
    def __init__(self, x, y, z=0.0):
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
        wx = self.location.x + c * loc.x - s * loc.y
        wy = self.location.y + s * loc.x + c * loc.y
        wz = self.location.z + loc.z
        return _Loc(wx, wy, wz)


class _BB:
    def __init__(self, ex, ey, ez, loc=None):
        self.extent = _Loc(ex, ey, ez)
        self.location = loc or _Loc(0.0, 0.0, 0.0)


class _Wp:
    def __init__(self, x, y, z, yaw):
        self.transform = _Tf(_Loc(x, y, z), _Rot(yaw))


class _Actor:
    def __init__(self, aid, tid, tf, bb=None, state=None, stop_wps=None, parent=None, vel=None):
        self.id = aid
        self.type_id = tid
        self._tf = tf
        self.bounding_box = bb or _BB(0.5, 0.5, 0.5)
        self.state = state
        self._stop_wps = stop_wps or []
        self.parent = parent
        self._vel = vel

    def get_transform(self):
        return self._tf

    def get_stop_waypoints(self):
        return self._stop_wps

    def get_velocity(self):
        return self._vel if self._vel is not None else _Loc(0.0, 0.0, 0.0)


class _World:
    def __init__(self, actors):
        self._actors = actors

    def get_actors(self):
        return self._actors


def test_dunya_to_base_link_ve_siniflar():
    # Ego yaw=0, base=(0,0,0): CARLA +Y (sag) -> ROS -Y
    inv_m = _Tf(_Loc(10.0, 5.0, 0.0), _Rot(0.0)).get_inverse_matrix()
    xb, yb, zb = dunya_to_base_link(inv_m, (0.0, 0.0, 0.0), 22.0, 8.0, 0.0)
    assert math.isclose(xb, 12.0, abs_tol=1e-6)
    assert math.isclose(yb, -3.0, abs_tol=1e-6)
    assert math.isclose(zb, 0.0, abs_tol=1e-6)

    assert math.isclose(carla_goreceli_yaw(90.0, 0.0), -math.pi / 2.0, abs_tol=1e-6)
    assert carla_isik_durumu('Red') == 'kirmizi'
    assert carla_isik_durumu('Yellow') == 'sari'
    assert carla_isik_durumu('Green') == 'yesil'
    assert carla_isik_durumu('Off') is None
    assert carla_levha_sinifi('traffic.speed_limit.30') == 'hiz_sinir_30'
    assert carla_levha_sinifi('traffic.stop') == 'dur'
    assert carla_engel_sinifi('vehicle.tesla.model3') == 'arac'
    assert carla_engel_sinifi('walker.pedestrian.0001') == 'yaya'
    assert carla_engel_sinifi('static.prop.trafficcone01') == 'statik'


def test_gt_mesajlari_50m_ve_yon_filtresi():
    ego = _Actor(1, 'vehicle.demetal.robotaksi', _Tf(_Loc(0.0, 0.0, 0.0), _Rot(0.0)))
    sensor = _Actor(2, 'sensor.camera.rgb', _Tf(_Loc(1.0, 0.0, 1.5)), parent=ego)
    # Ayni yonlu isik (yaw=0, 18 m ilerde) + karsi yonlu stop_wp (yaw=180, yoksayilmali)
    tl = _Actor(
        3,
        'traffic.traffic_light',
        _Tf(_Loc(20.0, 3.0, 3.0), _Rot(0.0)),
        state='Red',
        stop_wps=[_Wp(18.0, 0.0, 0.0, 0.0), _Wp(18.0, -3.5, 0.0, 180.0)],
    )
    # 60 m uzakta arac -> >50 m oldugu icin cikmamali
    uzak_arac = _Actor(4, 'vehicle.audi.a2', _Tf(_Loc(60.0, 0.0, 0.0)), _BB(2.0, 0.9, 0.75))
    # 15 m ilerde yaya
    yaya = _Actor(5, 'walker.pedestrian.0002', _Tf(_Loc(15.0, -1.0, 0.0)), _BB(0.3, 0.3, 0.85))
    # Levha
    levha = _Actor(6, 'traffic.speed_limit.20', _Tf(_Loc(12.0, 2.0, 0.0)))

    world = _World([ego, sensor, tl, uzak_arac, yaya, levha])
    stamp = TimeMsg(sec=30, nanosec=0)
    isiklar, levhalar, engeller = gt_mesajlari_olustur(world, ego, (0.0, 0.0, 0.0), stamp, max_mesafe_m=50.0)

    assert isiklar.header.frame_id == 'base_link'
    assert len(isiklar.detections) == 1
    assert isiklar.detections[0].results[0].hypothesis.class_id == 'kirmizi'
    assert math.isclose(isiklar.detections[0].bbox.center.position.x, 18.0, abs_tol=1e-6)

    assert len(levhalar.detections) == 1
    assert levhalar.detections[0].results[0].hypothesis.class_id == 'hiz_sinir_20'
    assert math.isclose(levhalar.detections[0].bbox.center.position.y, -2.0, abs_tol=1e-6)

    assert len(engeller.detections) == 1
    assert engeller.detections[0].results[0].hypothesis.class_id == 'yaya'
    assert math.isclose(engeller.detections[0].bbox.size.z, 1.7, abs_tol=1e-6)


def test_park_etmis_arac_statik_ve_test_engeller_enu():
    assert carla_engel_sinifi('vehicle.tesla.model3', hiz_ms=0.0) == 'statik'
    assert carla_engel_sinifi('vehicle.tesla.model3', hiz_ms=0.25) == 'statik'
    assert carla_engel_sinifi('vehicle.tesla.model3', hiz_ms=0.5) == 'arac'

    ego = _Actor(1, 'vehicle.demetal.robotaksi', _Tf(_Loc(0.0, 0.0, 0.0), _Rot(0.0)))
    park_arac = _Actor(10, 'vehicle.tesla.model3', _Tf(_Loc(12.0, 0.0, 0.0)), _BB(2.0, 0.9, 0.75), vel=_Loc(0.05, 0.0, 0.0))
    giden_arac = _Actor(11, 'vehicle.audi.a2', _Tf(_Loc(20.0, 0.0, 0.0)), _BB(2.0, 0.9, 0.75), vel=_Loc(3.0, 0.0, 0.0))
    bariyer = _Actor(12, 'static.prop.streetbarrier', _Tf(_Loc(8.0, 0.0, 0.0)), _BB(0.4, 0.8, 0.5))

    world = _World([ego, park_arac, giden_arac, bariyer])
    stamp = TimeMsg(sec=10, nanosec=0)
    _, _, engeller = gt_mesajlari_olustur(world, ego, (0.0, 0.0, 0.0), stamp, max_mesafe_m=50.0)
    assert len(engeller.detections) == 3
    by_id = {d.id.split('|')[0]: d for d in engeller.detections}
    assert by_id['10'].results[0].hypothesis.class_id == 'statik'
    assert '|v=0.05' in by_id['10'].id
    assert by_id['11'].results[0].hypothesis.class_id == 'arac'
    assert '|v=3.00' in by_id['11'].id
    assert by_id['12'].results[0].hypothesis.class_id == 'statik'

    # ENU -> CARLA donusum testi
    cx, cy, cyaw = enu_to_carla_pose(10.0, 25.0, 90.0)
    assert math.isclose(cx, 10.0)
    assert math.isclose(cy, -25.0)
    assert math.isclose(cyaw, -90.0)

    parsed = engelleri_ayristir('10.0, 25.0, 90, arac; -5.5, 3.0, 0, bariyer; 1, 2, -45, koni')
    assert len(parsed) == 3
    assert parsed[0]['tur'] == 'arac' and math.isclose(parsed[0]['carla_y'], -25.0)
    assert parsed[1]['tur'] == 'bariyer'
    assert parsed[2]['tur'] == 'koni' and math.isclose(parsed[2]['carla_yaw_deg'], 45.0)
    assert engelleri_ayristir('') == []
