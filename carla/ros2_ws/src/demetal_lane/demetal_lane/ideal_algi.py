#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""CARLA dunyasindan base_link cercevesinde ideal algi (vision_msgs/Detection3DArray) uretimi.

Tek CARLA istemcisi (carla_bridge.py) tarafindan her 10 Hz'de bir cagrilir;
ikinci bir CARLA istemcisi acmaz.
"""
import math

import numpy as np
from vision_msgs.msg import Detection3D, Detection3DArray, ObjectHypothesisWithPose


def quat_yaw(yaw_rad: float):
    """Z ekseni etrafinda yaw (rad) -> (x, y, z, w)."""
    return (0.0, 0.0, math.sin(yaw_rad * 0.5), math.cos(yaw_rad * 0.5))


def dunya_to_base_link(inv_matrix, base, wx: float, wy: float, wz: float):
    """CARLA dunya koordinatini (sol el) ROS base_link'e (sag el, arka aks) cevirir."""
    p_veh = inv_matrix @ np.array([float(wx), float(wy), float(wz), 1.0], dtype=float)
    bx, by, bz = base
    return (
        float(p_veh[0] - bx),
        float(-(p_veh[1] - by)),
        float(p_veh[2] - bz),
    )


def carla_aci_fark_deg(a_deg: float, b_deg: float) -> float:
    """Iki CARLA yaw acisi (derece) arasindaki en kucuk mutlak fark [0, 180]."""
    return abs(((float(a_deg) - float(b_deg)) + 180.0) % 360.0 - 180.0)


def carla_goreceli_yaw(obj_yaw_deg: float, ego_yaw_deg: float) -> float:
    """CARLA yon farkini ROS base_link yaw'a (+sol, rad) cevirir."""
    fark_deg = ((float(obj_yaw_deg) - float(ego_yaw_deg)) + 180.0) % 360.0 - 180.0
    return -math.radians(fark_deg)


def carla_isik_durumu(state) -> str:
    """carla.TrafficLightState -> 'kirmizi' | 'sari' | 'yesil' | None."""
    ad = str(state).split('.')[-1].strip().lower()
    return {
        'red': 'kirmizi',
        'yellow': 'sari',
        'green': 'yesil',
    }.get(ad)


def carla_levha_sinifi(type_id: str):
    """CARLA traffic.* levha blueprint id -> standart algi sinifi veya None."""
    tid = str(type_id or '').strip().lower()
    if not tid.startswith('traffic.') or tid.startswith('traffic.traffic_light') or tid == 'traffic.unknown':
        return None
    esleme = {
        'traffic.stop': 'dur',
        'traffic.speed_limit.20': 'hiz_sinir_20',
        'traffic.speed_limit.30': 'hiz_sinir_30',
        'traffic.no_entry': 'girilmez',
        'traffic.pedestrian_crossing': 'yaya_gecidi',
        'traffic.parking': 'park',
        'traffic.no_parking': 'park_yasak',
    }
    if tid in esleme:
        return esleme[tid]
    if 'stop' in tid:
        return 'dur'
    if 'speed_limit' in tid and '20' in tid:
        return 'hiz_sinir_20'
    if 'speed_limit' in tid and '30' in tid:
        return 'hiz_sinir_30'
    if 'pedestrian' in tid or 'crosswalk' in tid:
        return 'yaya_gecidi'
    if 'no_entry' in tid:
        return 'girilmez'
    if 'no_left' in tid:
        return 'sola_donulmez'
    if 'no_right' in tid:
        return 'saga_donulmez'
    if 'no_parking' in tid:
        return 'park_yasak'
    if 'parking' in tid:
        return 'park'
    return None


def carla_engel_sinifi(type_id: str, hiz_ms=None):
    """CARLA aktor type_id ve hiz (m/s) -> 'arac' | 'yaya' | 'statik' | None.

    Park etmis arac (|v| < 0.3 m/s) statik engel olarak raporlanir.
    """
    tid = str(type_id or '').strip().lower()
    if tid.startswith('vehicle.'):
        if hiz_ms is not None and math.isfinite(float(hiz_ms)) and abs(float(hiz_ms)) < 0.3:
            return 'statik'
        return 'arac'
    if tid.startswith('walker.'):
        return 'yaya'
    if tid.startswith('static.prop.'):
        return 'statik'
    return None


def aktor_hiz_ms(aktor):
    """CARLA aktorunun hiz buyuklugunu (m/s) dondurur; yoksa None."""
    fn = getattr(aktor, 'get_velocity', None)
    if not callable(fn):
        return None
    try:
        v = fn()
        return math.sqrt(float(v.x) ** 2 + float(v.y) ** 2 + float(v.z) ** 2)
    except Exception:
        return None


def enu_to_carla_pose(x_enu: float, y_enu: float, yaw_enu_deg: float):
    """ENU (Dogu, Kuzey, CCW deg) -> CARLA dunya (x=Dogu, y=-Kuzey, CW deg)."""
    return float(x_enu), -float(y_enu), -float(yaw_enu_deg)


def engelleri_ayristir(metin: str):
    """'x,y,yaw_deg,tur;...' ENU test engeli tanimini ayristirir.

    tur: 'arac' | 'bariyer' | 'koni'. Gecersiz/bos parcalar ValueError uretir.
    """
    ham = str(metin or '').strip()
    if not ham:
        return []
    gecerli = {'arac', 'bariyer', 'koni'}
    sonuc = []
    for idx, parca in enumerate(ham.split(';')):
        parca = parca.strip()
        if not parca:
            continue
        alanlar = [a.strip() for a in parca.split(',')]
        if len(alanlar) != 4:
            raise ValueError('test_engeller %d. oge 4 alan olmali (x,y,yaw_deg,tur): %r' % (idx + 1, parca))
        x_enu = float(alanlar[0])
        y_enu = float(alanlar[1])
        yaw_enu = float(alanlar[2])
        tur = alanlar[3].lower()
        if tur not in gecerli:
            raise ValueError('test_engeller bilinmeyen tur %r (beklenen: arac|bariyer|koni)' % tur)
        cx, cy, cyaw = enu_to_carla_pose(x_enu, y_enu, yaw_enu)
        sonuc.append({
            'x_enu': x_enu,
            'y_enu': y_enu,
            'yaw_enu_deg': yaw_enu,
            'carla_x': cx,
            'carla_y': cy,
            'carla_yaw_deg': cyaw,
            'tur': tur,
        })
    return sonuc


def det3d_olustur(class_id: str,
                  x: float,
                  y: float,
                  z: float,
                  boyut,
                  yaw_rad: float,
                  stamp,
                  det_id: str = '',
                  score: float = 1.0) -> Detection3D:
    """base_link cercevesinde vision_msgs/Detection3D olusturur."""
    det = Detection3D()
    det.header.frame_id = 'base_link'
    det.header.stamp = stamp
    det.id = str(det_id)

    qx, qy, qz, qw = quat_yaw(yaw_rad)
    hyp = ObjectHypothesisWithPose()
    hyp.hypothesis.class_id = str(class_id)
    hyp.hypothesis.score = float(score)
    hyp.pose.pose.position.x = float(x)
    hyp.pose.pose.position.y = float(y)
    hyp.pose.pose.position.z = float(z)
    hyp.pose.pose.orientation.x = qx
    hyp.pose.pose.orientation.y = qy
    hyp.pose.pose.orientation.z = qz
    hyp.pose.pose.orientation.w = qw
    det.results.append(hyp)

    det.bbox.center.position.x = float(x)
    det.bbox.center.position.y = float(y)
    det.bbox.center.position.z = float(z)
    det.bbox.center.orientation.x = qx
    det.bbox.center.orientation.y = qy
    det.bbox.center.orientation.z = qz
    det.bbox.center.orientation.w = qw
    det.bbox.size.x = float(boyut[0])
    det.bbox.size.y = float(boyut[1])
    det.bbox.size.z = float(boyut[2])
    return det


def _dizi_baslat(stamp) -> Detection3DArray:
    arr = Detection3DArray()
    arr.header.frame_id = 'base_link'
    arr.header.stamp = stamp
    return arr


def gt_mesajlari_olustur(world, ego_vehicle, base, stamp, max_mesafe_m: float = 50.0):
    """CARLA dunyasindan (isiklar, levhalar, engeller) Detection3DArray uclusu uretir."""
    isiklar = _dizi_baslat(stamp)
    levhalar = _dizi_baslat(stamp)
    engeller = _dizi_baslat(stamp)

    ego_tf = ego_vehicle.get_transform()
    ego_yaw = float(ego_tf.rotation.yaw)
    inv_m = np.array(ego_tf.get_inverse_matrix(), dtype=float)
    ego_id = ego_vehicle.id

    aktorler = list(world.get_actors())
    haric_idler = {ego_id}
    for a in aktorler:
        parent = getattr(a, 'parent', None)
        if parent is not None and parent.id == ego_id:
            haric_idler.add(a.id)

    for a in aktorler:
        if a.id in haric_idler:
            continue
        tid = str(getattr(a, 'type_id', '') or '')

        if tid.startswith('traffic.traffic_light'):
            durum = carla_isik_durumu(getattr(a, 'state', None))
            if durum is None:
                continue
            noktalar = []
            try:
                stop_wps = a.get_stop_waypoints() or []
            except Exception:
                stop_wps = []
            if stop_wps:
                for idx, wp in enumerate(stop_wps):
                    wp_tf = wp.transform
                    if carla_aci_fark_deg(wp_tf.rotation.yaw, ego_yaw) > 85.0:
                        continue
                    loc = wp_tf.location
                    noktalar.append((loc.x, loc.y, loc.z, wp_tf.rotation.yaw, f'{a.id}_wp{idx}'))
            else:
                tf = a.get_transform()
                tv = getattr(a, 'trigger_volume', None)
                loc = tf.transform(tv.location) if tv is not None else tf.location
                noktalar.append((loc.x, loc.y, loc.z, tf.rotation.yaw, str(a.id)))

            for wx, wy, wz, wyaw, det_id in noktalar:
                xb, yb, zb = dunya_to_base_link(inv_m, base, wx, wy, wz)
                if math.hypot(xb, yb) <= max_mesafe_m:
                    rel_yaw = carla_goreceli_yaw(wyaw, ego_yaw)
                    isiklar.detections.append(
                        det3d_olustur(durum, xb, yb, zb, (0.4, 0.4, 0.8), rel_yaw, stamp, det_id)
                    )
            continue

        levha_sinif = carla_levha_sinifi(tid)
        if levha_sinif is not None:
            tf = a.get_transform()
            loc = tf.location
            xb, yb, zb = dunya_to_base_link(inv_m, base, loc.x, loc.y, loc.z)
            if math.hypot(xb, yb) <= max_mesafe_m:
                rel_yaw = carla_goreceli_yaw(tf.rotation.yaw, ego_yaw)
                levhalar.detections.append(
                    det3d_olustur(levha_sinif, xb, yb, zb, (0.6, 0.1, 0.8), rel_yaw, stamp, str(a.id))
                )
            continue

        hiz_ms = aktor_hiz_ms(a)
        engel_sinif = carla_engel_sinifi(tid, hiz_ms=hiz_ms)
        if engel_sinif is not None:
            bb = getattr(a, 'bounding_box', None)
            if bb is None:
                continue
            if max(float(bb.extent.x), float(bb.extent.y)) > 20.0:
                continue
            tf = a.get_transform()
            loc = tf.transform(bb.location)
            xb, yb, zb = dunya_to_base_link(inv_m, base, loc.x, loc.y, loc.z)
            if math.hypot(xb, yb) <= max_mesafe_m:
                sx = max(0.2, 2.0 * float(bb.extent.x))
                sy = max(0.2, 2.0 * float(bb.extent.y))
                sz = max(0.2, 2.0 * float(bb.extent.z))
                rel_yaw = carla_goreceli_yaw(tf.rotation.yaw, ego_yaw)
                det_id = str(a.id) if hiz_ms is None else f'{a.id}|v={hiz_ms:.2f}'
                engeller.detections.append(
                    det3d_olustur(engel_sinif, xb, yb, zb, (sx, sy, sz), rel_yaw, stamp, det_id)
                )

    return isiklar, levhalar, engeller
