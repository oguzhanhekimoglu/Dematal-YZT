# -*- coding: utf-8 -*-
"""Adaptor aci->steer normalizasyonu, isaret cevirimi ve TF donusum testleri (ROS'suz)."""
import math
import os
import sys

_BURASI = os.path.dirname(os.path.realpath(__file__))
_PKG_KOK = os.path.dirname(_BURASI)
if _PKG_KOK not in sys.path:
    sys.path.insert(0, _PKG_KOK)

from mergen_kontrol.hiz_pid import HizPID, aci_to_steer, yonlu_hiz_hesapla  # noqa: E402
from mergen_kontrol.pure_pursuit import pose_donustur, quat_to_yaw  # noqa: E402


def test_gazebo_aci_to_steer_isaret_ve_sinir():
    max_gz = 0.6458
    # REP-103 + sol = Gazebo + sol
    assert abs(aci_to_steer(0.3229, max_gz, ters_isaret=False) - 0.5) < 1e-6
    assert abs(aci_to_steer(-0.3229, max_gz, ters_isaret=False) - (-0.5)) < 1e-6
    assert aci_to_steer(1.2, max_gz, ters_isaret=False) == 1.0
    assert aci_to_steer(-1.2, max_gz, ters_isaret=False) == -1.0


def test_carla_aci_to_steer_ters_isaret():
    max_carla = math.radians(25.0)
    # REP-103 + sol -> CARLA -steer (CARLA'da + sagdir)
    s_sol = aci_to_steer(max_carla * 0.5, max_carla, ters_isaret=True)
    s_sag = aci_to_steer(-max_carla * 0.5, max_carla, ters_isaret=True)
    assert abs(s_sol - (-0.5)) < 1e-6
    assert abs(s_sag - 0.5) < 1e-6
    assert aci_to_steer(max_carla * 2.0, max_carla, ters_isaret=True) == -1.0
    assert aci_to_steer(-max_carla * 2.0, max_carla, ters_isaret=True) == 1.0
    assert aci_to_steer(0.3, 0.0, ters_isaret=True) == 0.0


def test_tf_pose_donustur_2d():
    # odom -> map: +90 deg Z dondurme ve (10, 5) oteleme
    t_yaw = math.pi / 2.0
    tqz = math.sin(t_yaw / 2.0)
    tqw = math.cos(t_yaw / 2.0)

    # odom icinde poz (2, 0, yaw=0) -> map icinde (10, 7, yaw=pi/2)
    nx, ny, nyaw = pose_donustur(
        2.0, 0.0, 0.0,
        0.0, 0.0, 0.0, 1.0,
        10.0, 5.0, 0.0,
        0.0, 0.0, tqz, tqw,
    )
    assert abs(nx - 10.0) < 1e-6
    assert abs(ny - 7.0) < 1e-6
    assert abs(nyaw - t_yaw) < 1e-6
    assert abs(quat_to_yaw(0.0, 0.0, tqz, tqw) - t_yaw) < 1e-6


def test_yonlu_hiz_hesapla_geri_vites():
    pid = HizPID(kp=0.25, ki=0.05, max_throttle=0.6, max_brake=1.0)
    # Normal ileri
    thr, brk, geri, og = yonlu_hiz_hesapla(pid, 2.0, 0.5, 0.05, False)
    assert thr > 0.0 and brk == 0.0 and geri is False and og is False
    # Negatif hiz -> geri=True, PID sifirlanir, gaz uretir
    thr_r, brk_r, geri_r, og_r = yonlu_hiz_hesapla(pid, -0.8, 0.0, 0.05, og)
    assert thr_r > 0.0 and brk_r == 0.0 and geri_r is True and og_r is True
    # Dur komutu -> fren, geri=False
    thr_d, brk_d, geri_d, og_d = yonlu_hiz_hesapla(pid, 0.0, 0.0, 0.05, og_r)
    assert thr_d == 0.0 and brk_d == 1.0 and geri_d is False and og_d is False
