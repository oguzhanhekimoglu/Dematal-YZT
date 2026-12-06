# -*- coding: utf-8 -*-
"""sahte_algi.py vision_msgs/Detection3DArray mesaj bicimi ve yardimci testleri."""
import math
import os
import sys

from builtin_interfaces.msg import Time as TimeMsg

_BURASI = os.path.dirname(os.path.realpath(__file__))
_SCRIPTS = os.path.join(os.path.dirname(_BURASI), 'scripts')
if _SCRIPTS not in sys.path:
    sys.path.insert(0, _SCRIPTS)

import sahte_algi as SA  # noqa: E402


def test_detection3d_array_bicimi_ve_cerceve():
    stamp = TimeMsg(sec=12, nanosec=345000000)
    x, y = SA.mesafe_konum_coz(15.0, y_m=-0.5, on_uc_m=2.10)
    assert math.isclose(x, 17.10, abs_tol=1e-6)
    assert math.isclose(y, -0.5, abs_tol=1e-6)

    arr = SA.detection3d_array_olustur(
        [{'class_id': 'kirmizi', 'x': x, 'y': y, 'z': 0.5, 'boyut': (0.4, 0.4, 0.8), 'score': 0.92}],
        stamp=stamp,
    )
    assert arr.header.frame_id == 'base_link'
    assert arr.header.stamp.sec == 12
    assert arr.header.stamp.nanosec == 345000000
    assert len(arr.detections) == 1

    det = arr.detections[0]
    assert det.header.frame_id == 'base_link'
    assert det.results[0].hypothesis.class_id == 'kirmizi'
    assert math.isclose(det.results[0].hypothesis.score, 0.92, abs_tol=1e-6)
    assert math.isclose(det.results[0].pose.pose.position.x, 17.10, abs_tol=1e-6)
    assert math.isclose(det.results[0].pose.pose.position.y, -0.5, abs_tol=1e-6)
    assert math.isclose(det.bbox.center.position.x, 17.10, abs_tol=1e-6)
    assert math.isclose(det.bbox.size.x, 0.4, abs_tol=1e-6)


def test_sahte_algi_engel_ve_yaya_boyut_duzeltmesi():
    # Engel mesafesi on uctan on kenara verildiginden merkez x = on_uc + mesafe + size_x/2
    ex, ey = SA.mesafe_konum_coz(6.0, y_m=0.0, on_uc_m=2.0, boyut_x=4.0)
    assert math.isclose(ex, 10.0, abs_tol=1e-6)
    assert math.isclose(ey, 0.0, abs_tol=1e-6)

    stamp = TimeMsg(sec=5, nanosec=0)
    arr = SA.detection3d_array_olustur(
        [{'class_id': 'arac', 'x': ex, 'y': ey, 'boyut': (4.0, 1.8, 1.5), 'score': 1.0}],
        stamp=stamp,
    )
    assert arr.detections[0].results[0].hypothesis.class_id == 'arac'
    assert math.isclose(arr.detections[0].bbox.size.x, 4.0, abs_tol=1e-6)
    assert math.isclose(arr.detections[0].bbox.size.y, 1.8, abs_tol=1e-6)


def test_sahte_algi_arguman_cozme():
    a_isik = SA._argumanlari_coz(['isik', 'kirmizi', '20.0', '0.5', '--score', '0.8'])
    assert a_isik.komut == 'isik'
    assert a_isik.deger == 'kirmizi'
    assert a_isik.mesafe == '20.0'
    assert math.isclose(a_isik.y, 0.5)
    assert math.isclose(a_isik.score, 0.8)

    a_engel = SA._argumanlari_coz(['engel', '7.5', '-0.3', '--tur', 'arac'])
    assert a_engel.komut == 'engel'
    assert a_engel.tur == 'arac'
    assert math.isclose(a_engel.y, -0.3)

    a_yaya = SA._argumanlari_coz(['yaya', 'true', '5.0', '0.2'])
    assert a_yaya.komut == 'yaya'
    assert a_yaya.deger == 'true'
    assert math.isclose(a_yaya.mesafe, 5.0)
