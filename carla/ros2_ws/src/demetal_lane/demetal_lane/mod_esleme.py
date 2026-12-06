# -*- coding: utf-8 -*-
"""CARLA koprusu surus modu eslemesi (ROS ve CARLA kutuphanesinden bagimsiz).

Kopru yalniz adaptor olarak 4 moda sahiptir:
  - dur
  - klavye
  - kumanda
  - ortak (/arac/komut)

Eski surus beyni/kontrol mod adlari ('waypoint', 'hibrit', 'serit', 'otonom',
'harici') geriye uyumluluk icin 'ortak'a eslenir ve bir kez uyari uretir.
"""

KOPRU_MODLARI = ('dur', 'klavye', 'kumanda', 'ortak')
ESKI_MODLAR = ('waypoint', 'hibrit', 'serit', 'otonom', 'harici')


def mod_coz(istek, uyarilan=None):
    """Mod istegini ('mod' veya 'mod:rota') kopru moduna cozer.

    Returns:
        (mod, uyari_metni)
        - mod: KOPRU_MODLARI icinden bir ad veya gecersizse None.
        - uyari_metni: Eski mod ilk kez eslendiyse uyari metni, aksi halde None.
    """
    ham_mod, _, _rota = str(istek or '').strip().partition(':')
    ham_mod = ham_mod.strip().lower()
    if ham_mod in KOPRU_MODLARI:
        return ham_mod, None
    if ham_mod in ESKI_MODLAR:
        uyari = None
        if uyarilan is None or ham_mod not in uyarilan:
            if uyarilan is not None:
                uyarilan.add(ham_mod)
            uyari = (
                "Eski surus modu '%s' -> 'ortak' olarak eslendi "
                "(kopru yalniz adaptor; surus /arac/komut uzerinden yurur)." % ham_mod
            )
        return 'ortak', uyari
    return None, None
