# -*- coding: utf-8 -*-
"""CARLA koprusu surus modu esleme birim testleri (ROS/CARLA bagimsiz)."""
import os
import sys

_BURASI = os.path.dirname(os.path.realpath(__file__))
_PKG_KOK = os.path.dirname(_BURASI)
if _PKG_KOK not in sys.path:
    sys.path.insert(0, _PKG_KOK)

from demetal_lane.mod_esleme import KOPRU_MODLARI, ESKI_MODLAR, mod_coz  # noqa: E402


def test_kopru_modlari_degismez():
    uyarilan = set()
    for mod in KOPRU_MODLARI:
        cozulen, uyari = mod_coz(mod, uyarilan)
        assert cozulen == mod
        assert uyari is None
    assert len(uyarilan) == 0


def test_eski_modlar_ortaka_eslenir_ve_bir_kez_uyarir():
    uyarilan = set()
    for eski in ESKI_MODLAR:
        cozulen1, uyari1 = mod_coz(eski, uyarilan)
        assert cozulen1 == 'ortak'
        assert uyari1 is not None and eski in uyari1

        # Ayni eski mod tekrar geldiginde ikinci kez uyarmaz
        cozulen2, uyari2 = mod_coz(eski, uyarilan)
        assert cozulen2 == 'ortak'
        assert uyari2 is None


def test_rota_eki_ve_bosluk_buyuk_kucuk_harf():
    uyarilan = set()
    cozulen, uyari = mod_coz('  WAYPOINT:ucuncutur ', uyarilan)
    assert cozulen == 'ortak'
    assert uyari is not None

    cozulen2, uyari2 = mod_coz('hibrit:birincitur', uyarilan)
    assert cozulen2 == 'ortak'
    assert uyari2 is not None

    cozulen3, uyari3 = mod_coz(' ORTAK ', uyarilan)
    assert cozulen3 == 'ortak'
    assert uyari3 is None


def test_bilinmeyen_mod_reddedilir():
    uyarilan = set()
    assert mod_coz('sacma_mod', uyarilan) == (None, None)
    assert mod_coz('', uyarilan) == (None, None)
    assert mod_coz(None, uyarilan) == (None, None)
