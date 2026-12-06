# -*- coding: utf-8 -*-
"""Duz planlayici, GEOJSON ayristirma ve uzatma_m testleri (ROS'suz)."""
import json
import math
import os
import sys

import pytest

_BURASI = os.path.dirname(os.path.realpath(__file__))
_PKG_KOK = os.path.dirname(_BURASI)
if _PKG_KOK not in sys.path:
    sys.path.insert(0, _PKG_KOK)

from mergen_planlama.duz_planlayici import (  # noqa: E402
    duz_planla,
    geojson_oku,
    kalan_hedefleri_sec,
    toplam_uzunluk,
)


def test_duz_planla_siklastirma_ve_uzatma():
    noktalar = [(0.0, 0.0), (10.0, 0.0), (10.0, 10.0)]
    yol = duz_planla(noktalar, aralik_m=0.5, uzatma_m=3.0)

    # Toplam uzunluk: 10 + 10 + 3 = 23 m
    assert abs(toplam_uzunluk(yol) - 23.0) < 1e-6
    # Son nokta (10, 13) olmali, yonu +Y (pi/2)
    assert abs(yol[-1][0] - 10.0) < 1e-6
    assert abs(yol[-1][1] - 13.0) < 1e-6
    assert abs(yol[-1][2] - (math.pi / 2.0)) < 1e-6
    # Tum ardisik adimlar <= 0.501 m
    for a, b in zip(yol[:-1], yol[1:]):
        assert math.hypot(b[0] - a[0], b[1] - a[1]) <= 0.5001


def test_geojson_oku_ve_kalan_hedefler(tmp_path):
    gj = {
        'type': 'FeatureCollection',
        'features': [
            {
                'type': 'Feature',
                'properties': {'name': 'datum', 'heading': 230.0},
                'geometry': {'type': 'Point', 'coordinates': [29.50896659, 40.7903314]},
            },
            {
                'type': 'Feature',
                'properties': {'name': 'start', 'heading': 230.0},
                'geometry': {'type': 'Point', 'coordinates': [29.50896659, 40.7903314]},
            },
            {
                'type': 'Feature',
                'properties': {'name': 'gorev_1', 'heading': 140.0},
                'geometry': {'type': 'Point', 'coordinates': [29.5085274, 40.7898375]},
            },
            {
                'type': 'Feature',
                'properties': {'name': 'gorev_2', 'heading': 50.0},
                'geometry': {'type': 'Point', 'coordinates': [29.5087905, 40.789983]},
            },
            {
                'type': 'Feature',
                'properties': {'name': 'park_giris', 'heading': 50.0},
                'geometry': {'type': 'Point', 'coordinates': [29.5091914, 40.79015839]},
            },
        ],
    }
    dosya = tmp_path / 'rota.geojson'
    dosya.write_text(json.dumps(gj), encoding='utf-8')

    datum_ll, hedefler = geojson_oku(str(dosya))
    assert datum_ll == (40.7903314, 29.50896659)
    assert [h['ad'] for h in hedefler] == ['gorev_1', 'gorev_2', 'park_giris']
    # heading 140 (GD) -> ENU yaw = 90 - 140 = -50 deg
    assert abs(hedefler[0]['yaw_enu_deg'] - (-50.0)) < 1e-6

    assert [h['ad'] for h in kalan_hedefleri_sec(hedefler, 0)] == ['gorev_1', 'gorev_2', 'park_giris']
    assert [h['ad'] for h in kalan_hedefleri_sec(hedefler, 1)] == ['gorev_2', 'park_giris']
    assert [h['ad'] for h in kalan_hedefleri_sec(hedefler, 2)] == ['park_giris']


def test_geojson_ters_sira_hatasi(tmp_path):
    gj = {
        'type': 'FeatureCollection',
        'features': [{
            'type': 'Feature',
            'properties': {'name': 'gorev_1'},
            'geometry': {'type': 'Point', 'coordinates': [120.5, 95.2]},
        }],
    }
    dosya = tmp_path / 'bozuk.geojson'
    dosya.write_text(json.dumps(gj), encoding='utf-8')

    with pytest.raises(ValueError):
        geojson_oku(str(dosya))
