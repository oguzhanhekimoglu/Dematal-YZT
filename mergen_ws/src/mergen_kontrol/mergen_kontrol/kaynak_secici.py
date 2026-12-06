# -*- coding: utf-8 -*-
"""Yol takip kaynak secimi (rota | serit | hibrit) ve karisim yardimcilari (ROS'tan bagimsiz)."""
import math

SURUS_KAYNAKLARI = ('rota', 'serit', 'hibrit')

_KAYNAK_ESLEME = {
    'rota': 'rota',
    'waypoint': 'rota',
    'serit': 'serit',
    'otonom': 'serit',
    'hibrit': 'hibrit',
    'rota+serit': 'hibrit',
    'rota + serit': 'hibrit',
}


def kaynak_coz(deger):
    """Kaynak adini ('rota' | 'serit' | 'hibrit') cozer; gecersizse None dondurur."""
    anahtar = str(deger or '').strip().lower()
    return _KAYNAK_ESLEME.get(anahtar)


def serit_agirligi_hesapla(
    serit_gecerli: bool,
    serit_yas_s: float,
    serit_guven: float,
    aci_serit_rad: float,
    aci_rota_rad: float,
    serit_agirlik: float = 0.6,
    zaman_asimi_s: float = 0.5,
    guven_esik: float = 0.4,
    max_fark_deg: float = 12.0,
):
    """Hibrit modda seridin direksiyondaki agirligini (0..serit_agirlik) hesaplar.

    Koprudeki _serit_agirligi mantiginin birebir karsiligi + guven carpani:
      - serit verisi yok veya bayatsa (> zaman_asimi_s) -> 0.0
      - serit guveni < guven_esik -> 0.0
      - |aci_serit - aci_rota| > max_fark_deg (kavsak / yanlis serit) -> 0.0
      - aksi halde w = clamp(serit_agirlik, 0, 1) * clamp(serit_guven, 0, 1)
    -> (w, neden)
    """
    if not serit_gecerli or float(serit_yas_s) > float(zaman_asimi_s) or float(serit_yas_s) < 0.0:
        return 0.0, 'serit_bayat'
    guven = max(0.0, min(1.0, float(serit_guven)))
    if guven < float(guven_esik):
        return 0.0, 'serit_guven_dusuk'
    if abs(float(aci_serit_rad) - float(aci_rota_rad)) > math.radians(float(max_fark_deg)):
        return 0.0, 'aci_farki_buyuk'
    ayar = max(0.0, min(1.0, float(serit_agirlik)))
    return ayar * guven, 'ok'


def serit_modu_komutu(
    serit_gecerli: bool,
    serit_yas_s: float,
    serit_aci_rad: float,
    serit_guven: float,
    hedef_hiz_karar=None,
    varsayilan_hiz: float = 3.0,
    karar_dur: bool = False,
    zaman_asimi_s: float = 0.5,
    guven_esik: float = 0.4,
):
    """Yalniz serit kaynagi icin (aci_rad, hedef_hiz, durum_etiketi) uretir.

    Bayat (> zaman_asimi_s) veya guven < guven_esik ise araci durdurur.
    """
    if karar_dur:
        return 0.0, 0.0, 'dur (karar)'
    if not serit_gecerli or float(serit_yas_s) > float(zaman_asimi_s) or float(serit_yas_s) < 0.0:
        return 0.0, 0.0, 'dur (serit bayat/yok)'
    guven = max(0.0, min(1.0, float(serit_guven)))
    if guven < float(guven_esik):
        return 0.0, 0.0, 'dur (serit guven dusuk)'
    v = float(varsayilan_hiz) if hedef_hiz_karar is None else max(0.0, float(hedef_hiz_karar))
    return float(serit_aci_rad), max(0.0, v), 'serit'


def hibrit_karistir(
    aci_rota_rad: float,
    v_rota: float,
    serit_gecerli: bool,
    serit_yas_s: float,
    serit_aci_rad: float,
    serit_guven: float,
    serit_agirlik: float = 0.6,
    zaman_asimi_s: float = 0.5,
    guven_esik: float = 0.4,
    max_fark_deg: float = 12.0,
):
    """Rota ve serit acisini karistirir -> (aci_rad, hiz_ms, w, kaynak_etiketi)."""
    w, _neden = serit_agirligi_hesapla(
        serit_gecerli=serit_gecerli,
        serit_yas_s=serit_yas_s,
        serit_guven=serit_guven,
        aci_serit_rad=serit_aci_rad,
        aci_rota_rad=aci_rota_rad,
        serit_agirlik=serit_agirlik,
        zaman_asimi_s=zaman_asimi_s,
        guven_esik=guven_esik,
        max_fark_deg=max_fark_deg,
    )
    aci = w * float(serit_aci_rad) + (1.0 - w) * float(aci_rota_rad)
    etiket = 'rota + serit' if w > 0.0 else 'yalniz rota (serit guvenilmez)'
    return aci, float(v_rota), w, etiket
