#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""CARLA dunyasindan 4 tekerin serit cizgilerine gore GT konumu (/demetal/serit_gt).

Tek CARLA istemcisi (carla_bridge.py) tarafindan 10 Hz'de cagrilir;
ikinci bir CARLA istemcisi acmaz.
"""
import math

import numpy as np


def teker_yerel_konumlari(vehicle):
    """Aracin 4 tekerini arac cercevesinde (m) dondurur: [(ad, (x, y, z)), ...]."""
    M = np.array(vehicle.get_transform().get_inverse_matrix(), dtype=float)
    tek = []
    for w in vehicle.get_physics_control().wheels:
        p = M @ np.array([w.position.x / 100.0, w.position.y / 100.0, w.position.z / 100.0, 1.0], dtype=float)
        tek.append((float(p[0]), float(p[1]), float(p[2])))
    if len(tek) == 4:
        tek.sort(key=lambda t: t[0])
        arka = sorted(tek[:2], key=lambda t: t[1])   # CARLA sol el: -y sol, +y sag
        on = sorted(tek[2:], key=lambda t: t[1])
        return [
            ('on_sol', on[0]),
            ('on_sag', on[1]),
            ('arka_sol', arka[0]),
            ('arka_sag', arka[1]),
        ]
    return [('teker_%d' % (i + 1), t) for i, t in enumerate(tek)]


def _yanal_uzaklik_2d(loc, wp) -> float:
    """Noktanin waypoint serit merkez eksenine dik 2B uzakligi (m)."""
    yaw_rad = math.radians(float(wp.transform.rotation.yaw))
    dx = float(loc.x) - float(wp.transform.location.x)
    dy = float(loc.y) - float(wp.transform.location.y)
    return abs(-math.sin(yaw_rad) * dx + math.cos(yaw_rad) * dy)


def _aci_fark_deg(a_deg: float, b_deg: float) -> float:
    return abs(((float(a_deg) - float(b_deg)) + 180.0) % 360.0 - 180.0)


def _kendi_seridi_mi(wp_teker, wp_arac) -> bool:
    """Teker waypoint'i aracin aktif seridi (veya boylamsal devami) uzerinde mi?"""
    if wp_teker is None or wp_arac is None:
        return False
    if int(wp_teker.road_id) == int(wp_arac.road_id):
        return int(wp_teker.lane_id) == int(wp_arac.lane_id)
    # Farkli road_id: ayni seridin kavsak/yol segmenti boyunca devami olabilir
    arac_yaw = math.radians(float(wp_arac.transform.rotation.yaw))
    dx = float(wp_teker.transform.location.x) - float(wp_arac.transform.location.x)
    dy = float(wp_teker.transform.location.y) - float(wp_arac.transform.location.y)
    lat_fark = abs(-math.sin(arac_yaw) * dx + math.cos(arac_yaw) * dy)
    aci_fark = _aci_fark_deg(wp_teker.transform.rotation.yaw, wp_arac.transform.rotation.yaw)
    return lat_fark < 0.5 * float(wp_arac.lane_width) and aci_fark < 45.0


def _arac_seridinde_karsilik(wp_arac, loc):
    """Aracin kendi seridi boyunca, loc'un hizasindaki serit merkezi waypoint'i.

    07.12: tekerleri kendi waypoint'leriyle (road_id/lane_id) karsilastirmak yanlisti: gebze yollari kisa
    parcalara bolunmus, duran aracin 4 tekeri 4 ayri road_id'ye dusuyordu. Simdi aracin seridini boyuna
    (next/previous) yurutup tekerin hizasindaki merkezi buluyoruz; serit kimligi karsilastirilmaz.
    """
    yaw = math.radians(float(wp_arac.transform.rotation.yaw))
    dx = float(loc.x) - float(wp_arac.transform.location.x)
    dy = float(loc.y) - float(wp_arac.transform.location.y)
    ileri = math.cos(yaw) * dx + math.sin(yaw) * dy
    adaylar = [wp_arac]
    if abs(ileri) > 0.05:
        try:
            adaylar += list(wp_arac.next(ileri) if ileri > 0 else wp_arac.previous(-ileri))
        except RuntimeError:
            pass

    def _d(w):
        return math.hypot(float(loc.x) - float(w.transform.location.x), float(loc.y) - float(w.transform.location.y))
    return min(adaylar, key=_d)


def _wp_bilgi(loc, wp):
    if wp is None:
        return {
            'yol_disi': True,
            'road_id': None,
            'lane_id': None,
            'yanal_uzaklik_m': None,
            'yari_genislik_m': None,
            'kavsak': False,
        }
    return {
        'yol_disi': False,
        'road_id': int(wp.road_id),
        'lane_id': int(wp.lane_id),
        'yanal_uzaklik_m': round(_yanal_uzaklik_2d(loc, wp), 4),
        'yari_genislik_m': round(0.5 * float(wp.lane_width), 4),
        'kavsak': bool(getattr(wp, 'is_junction', False)),
    }


def serit_gt_olustur(carla_map, vehicle, teker_yerel, zaman_s: float, hiz_ms: float, location_cls):
    """/demetal/serit_gt JSON sozlugunu uretir."""
    veh_tf = vehicle.get_transform()
    if teker_yerel:
        cx = sum(p[0] for _, p in teker_yerel) / len(teker_yerel)
        cy = sum(p[1] for _, p in teker_yerel) / len(teker_yerel)
        cz = sum(p[2] for _, p in teker_yerel) / len(teker_yerel)
        arac_loc = veh_tf.transform(location_cls(x=cx, y=cy, z=cz))
    else:
        arac_loc = veh_tf.location

    wp_arac = carla_map.get_waypoint(arac_loc, project_to_road=False)
    arac_bilgi = _wp_bilgi(arac_loc, wp_arac)
    if wp_arac is not None:
        arac_bilgi['yon_uygun'] = _aci_fark_deg(veh_tf.rotation.yaw, wp_arac.transform.rotation.yaw) < 90.0
    else:
        arac_bilgi['yon_uygun'] = False

    teker_list = []
    for ad, (lx, ly, lz) in teker_yerel:
        t_loc = veh_tf.transform(location_cls(x=lx, y=ly, z=lz))
        wp_t = carla_map.get_waypoint(t_loc, project_to_road=False)
        b = _wp_bilgi(t_loc, wp_t)
        b['ad'] = ad
        if wp_arac is not None:
            # Yanal uzaklik ve yari genislik: aracin KENDI seridinin bu tekerin hizasindaki merkezine gore
            wp_ref = _arac_seridinde_karsilik(wp_arac, t_loc)
            b['yanal_uzaklik_m'] = round(_yanal_uzaklik_2d(t_loc, wp_ref), 4)
            b['yari_genislik_m'] = round(0.5 * float(wp_ref.lane_width), 4)
            b['kendi_seridi'] = True
        else:
            b['kendi_seridi'] = _kendi_seridi_mi(wp_t, wp_arac)
        teker_list.append(b)

    return {
        'zaman_s': round(float(zaman_s), 3),
        'hiz_ms': round(float(hiz_ms), 3),
        'arac': arac_bilgi,
        'tekerler': teker_list,
    }
