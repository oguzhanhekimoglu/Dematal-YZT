# -*- coding: utf-8 -*-
"""bee1_sensorler ve carla_bridge kapanis korumasi + adim zamanlama testleri."""
import os
import sys
import types
from unittest.mock import MagicMock

import numpy as np
import rclpy
from builtin_interfaces.msg import Time as TimeMsg

_BURASI = os.path.dirname(os.path.realpath(__file__))
_PKG_KOK = os.path.dirname(_BURASI)
if _PKG_KOK not in sys.path:
    sys.path.insert(0, _PKG_KOK)

if 'carla' not in sys.modules:
    sys.modules['carla'] = types.ModuleType('carla')

from demetal_lane import bee1_sensorler as bs  # noqa: E402
from demetal_lane import carla_bridge as cb  # noqa: E402


def _sahte_bee1():
    obj = bs.Bee1Sensorler.__new__(bs.Bee1Sensorler)
    obj._kapatiliyor = False
    obj.log = MagicMock()
    obj.actors = []
    obj.pub = {}
    obj.sol_goz_cb = None
    return obj


def test_rcl_hatalari_bos_degil():
    assert len(bs._RCL_HATALARI) >= 1
    assert len(cb._RCL_HATALARI) >= 1


def test_ister_rclpy_kapaliyken_false(monkeypatch):
    s = _sahte_bee1()
    pub = MagicMock()
    pub.get_subscription_count.return_value = 3
    s.pub = {'left_img': pub}

    monkeypatch.setattr(rclpy, 'ok', lambda: False)
    assert s._ister('left_img') is False
    pub.get_subscription_count.assert_not_called()


def test_ister_rcl_hatasinda_sessizce_false(monkeypatch):
    s = _sahte_bee1()
    hata_sinifi = bs._RCL_HATALARI[0]
    pub = MagicMock()
    pub.get_subscription_count.side_effect = hata_sinifi("publisher's context is invalid")
    s.pub = {'left_img': pub}

    monkeypatch.setattr(rclpy, 'ok', lambda: True)
    assert s._ister('left_img') is False


def test_ister_acikken_true(monkeypatch):
    s = _sahte_bee1()
    pub = MagicMock()
    pub.get_subscription_count.return_value = 1
    s.pub = {'left_img': pub}

    monkeypatch.setattr(rclpy, 'ok', lambda: True)
    assert s._ister('left_img') is True


def test_yayinla_ve_geri_cagrilar_rcl_hatasinda_susar(monkeypatch):
    s = _sahte_bee1()
    hata_sinifi = bs._RCL_HATALARI[0]
    pub = MagicMock()
    pub.publish.side_effect = hata_sinifi("publisher's context is invalid")
    s.pub = {'gnss': pub}

    monkeypatch.setattr(rclpy, 'ok', lambda: True)
    s._yayinla('gnss', object())  # exception atmamali

    monkeypatch.setattr(rclpy, 'ok', lambda: False)
    s._on_zed(MagicMock(), 'left')
    s._on_depth(MagicMock())
    s._on_zed_imu(MagicMock())
    s._on_xsens_imu(MagicMock())
    s._on_gnss(MagicMock())
    s._on_lidar(MagicMock())


def test_bridge_on_image_kapanirken_sessiz(monkeypatch):
    b = cb.CarlaBridge.__new__(cb.CarlaBridge)
    b._kapatiliyor = False
    b.P = {'jpeg_quality': 85, 'rviz': False}
    b.son_kare = 0
    b.cam_tf = None
    hata_sinifi = cb._RCL_HATALARI[0]
    b.img_pub = MagicMock()
    b.img_pub.publish.side_effect = hata_sinifi("publisher's context is invalid")
    b.zaman_msg = lambda: TimeMsg()

    img = MagicMock()
    img.frame = 1
    img.height = 2
    img.width = 2
    img.raw_data = np.zeros((2, 2, 4), dtype=np.uint8).tobytes()

    monkeypatch.setattr(rclpy, 'ok', lambda: True)
    b.on_image(img)  # RCLError yakalanmali

    monkeypatch.setattr(rclpy, 'ok', lambda: False)
    b.on_image(img)


def test_temizle_adim_surelerini_loglar():
    s = _sahte_bee1()
    sira = []

    def aktor(ad):
        a = MagicMock()
        a.id = ad
        a.type_id = 'sensor.' + ad
        a.stop.side_effect = lambda: sira.append(('stop', ad))
        a.destroy.side_effect = lambda: sira.append(('destroy', ad))
        return a

    s.actors = [aktor('a'), aktor('b')]

    b = cb.CarlaBridge.__new__(cb.CarlaBridge)
    b._kapatiliyor = False
    b.kumanda = None
    b.camera = None
    b.eski_ayar = types.SimpleNamespace(synchronous_mode=True, fixed_delta_seconds=0.05)
    b.world = MagicMock()
    b.sensorler = s
    arac = MagicMock()
    arac.id = 99
    arac.type_id = 'vehicle.demetal.robotaksi'
    b.actors = [arac]
    log = MagicMock()
    b.get_logger = lambda: log

    b.temizle()

    # Tum sensorler once stop edilip sonra destroy edilmeli
    assert sira == [('stop', 'b'), ('stop', 'a'), ('destroy', 'b'), ('destroy', 'a')]
    mesajlar = [c.args[0] for c in log.info.call_args_list]
    assert any('senkron kapatma' in m for m in mesajlar)
    assert any('sensor temizle' in m for m in mesajlar)
    assert any('actor destroy' in m for m in mesajlar)
    assert any('toplam' in m for m in mesajlar)
    s.log.info.assert_called_once()
