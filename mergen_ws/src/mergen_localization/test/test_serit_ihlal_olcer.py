# -*- coding: utf-8 -*-
"""serit_ihlal_olcer.py sartname kural testleri."""
import os
import sys

_BURASI = os.path.dirname(os.path.realpath(__file__))
_SCRIPTS = os.path.join(os.path.dirname(_BURASI), 'scripts')
if _SCRIPTS not in sys.path:
    sys.path.insert(0, _SCRIPTS)

from serit_ihlal_olcer import SeritIhlalOlcer  # noqa: E402


def _teker(ad, yol_disi=False, road_id=1, lane_id=-1, yanal=0.3, yari=1.75, kavsak=False, kendi_seridi=True):
    return {
        'ad': ad,
        'yol_disi': yol_disi,
        'road_id': None if yol_disi else road_id,
        'lane_id': None if yol_disi else lane_id,
        'yanal_uzaklik_m': None if yol_disi else yanal,
        'yari_genislik_m': None if yol_disi else yari,
        'kavsak': kavsak,
        'kendi_seridi': False if yol_disi else kendi_seridi,
    }


def _gt(t, disari_sayisi=0, hiz_ms=2.5, kavsak=False, diger_serit=False, yanal_diger=1.2):
    tekerler = []
    adlar = ('on_sol', 'on_sag', 'arka_sol', 'arka_sag')
    for i, ad in enumerate(adlar):
        if i < disari_sayisi:
            if diger_serit:
                tekerler.append(_teker(
                    ad, yol_disi=False, road_id=1, lane_id=1, yanal=yanal_diger,
                    yari=1.75, kavsak=kavsak, kendi_seridi=False
                ))
            else:
                tekerler.append(_teker(ad, yol_disi=True, kavsak=kavsak))
        else:
            tekerler.append(_teker(ad, yol_disi=False, kavsak=kavsak))
    return {
        'zaman_s': t,
        'hiz_ms': hiz_ms,
        'arac': {
            'yol_disi': False,
            'road_id': 1,
            'lane_id': -1,
            'yanal_uzaklik_m': 0.5,
            'yari_genislik_m': 1.75,
            'kavsak': kavsak,
            'yon_uygun': True,
        },
        'tekerler': tekerler,
    }


def test_25_saniye_kesintisiz_disarida_3_ihlal():
    olcer = SeritIhlalOlcer()
    # 0.0 -> 25.0 s arasinda 0.1 s adimla 2 teker serit disinda ve hareketli
    for i in range(251):
        t = i * 0.1
        sonuc = olcer.guncelle(_gt(t, disari_sayisi=2, hiz_ms=2.5), yerel_durum='serbest')
    assert sonuc['sayi'] == 3
    assert sonuc['aktif'] is True
    assert sonuc['son_ihlal_s'] == 20.0


def test_durarak_bekleme_tek_ihlal():
    olcer = SeritIhlalOlcer()
    # 2 teker disarida ama arac duruyor -> 25 s boyunca tek ihlal
    for i in range(251):
        t = i * 0.1
        sonuc = olcer.guncelle(_gt(t, disari_sayisi=2, hiz_ms=0.0), yerel_durum='serbest')
    assert sonuc['sayi'] == 1
    assert sonuc['aktif'] is True

    # Duraklayip tekrar harekete gecerse durakladigi sure penaltiya dahil edilir
    sonuc_hareket = olcer.guncelle(_gt(25.5, disari_sayisi=2, hiz_ms=2.0), yerel_durum='serbest')
    assert sonuc_hareket['sayi'] == 3


def test_sakinma_manevrasi_sifir_ihlal():
    olcer = SeritIhlalOlcer()
    for i in range(151):
        t = i * 0.1
        sonuc = olcer.guncelle(_gt(t, disari_sayisi=2, hiz_ms=2.0, diger_serit=True), yerel_durum='sakiniyor')
    assert sonuc['sayi'] == 0
    assert sonuc['aktif'] is False
    assert sonuc['muaf_neden'] == 'sakinma'


def test_kavsak_donusu_sifir_ihlal():
    olcer = SeritIhlalOlcer()
    for i in range(151):
        t = i * 0.1
        sonuc = olcer.guncelle(_gt(t, disari_sayisi=2, hiz_ms=2.0, kavsak=True, diger_serit=True), yerel_durum='serbest')
    assert sonuc['sayi'] == 0
    assert sonuc['aktif'] is False
    assert sonuc['muaf_neden'] == 'kavsak'


def test_cizgi_payi_ve_tek_teker_ihlal_sayilmaz():
    olcer = SeritIhlalOlcer(cizgi_payi_m=0.15)
    # Tek teker disarida -> ihlal yok
    s1 = olcer.guncelle(_gt(1.0, disari_sayisi=1, hiz_ms=2.0))
    assert s1['sayi'] == 0
    # Iki teker diger seritte ama cizgiye degiyor (yanal=1.70, sinira 0.05 m < 0.15 m pay) -> ihlal yok
    s2 = olcer.guncelle(_gt(2.0, disari_sayisi=2, hiz_ms=2.0, diger_serit=True, yanal_diger=1.70))
    assert s2['sayi'] == 0
    # Cizgiyi tamamen asti (yanal=1.50, sinira 0.25 m > 0.15 m) -> 1 ihlal
    s3 = olcer.guncelle(_gt(3.0, disari_sayisi=2, hiz_ms=2.0, diger_serit=True, yanal_diger=1.50))
    assert s3['sayi'] == 1


def test_park_manevrasi_sifir_ihlal():
    # 07.12: park yeri yol sonunda, serit disinda; park manevrasi serit ihlali sayilmaz
    o = SeritIhlalOlcer()
    for k in range(250):
        r = o.guncelle(_gt(k * 0.1, disari_sayisi=4), karar_neden='park_manevra')
    assert r['sayi'] == 0 and r['muaf_neden'] == 'park'

