# -*- coding: utf-8 -*-
"""osm_serit.SeritTakipci3D için sim uyarlaması (osm_serit.py orijinal haliyle kalır).

Düzeltilen: osm şerit genişliğini ilk 18 iki-şerit ölçümünün medyanında kilitler ve bir daha
güncellemez. Başlangıçta yanlış ölçülürse (CARLA'da asfalt lekeleriyle 2.38 m, gerçek 3.0 m)
tek-şerit modunda karşı çizgi bu dar genişlikle tahmin edilir -> koridor şeridi kaplamaz.
Burada genişlik son ölçümlerin kayan medyanıdır ve nominal genişliğin ±%15'iyle sınırlanır.
"""
import numpy as np

from .osm_serit import SeritTakipci3D


class OsmSeritTakipci(SeritTakipci3D):
    PENCERE = 18

    def __init__(self, kalib, ayar_dosyasi, nominal_genislik_m=3.0, tolerans=0.15):
        super().__init__(kalib, ayar_dosyasi=ayar_dosyasi)
        self.nominal = float(nominal_genislik_m)
        self.alt, self.ust = self.nominal * (1.0 - tolerans), self.nominal * (1.0 + tolerans)
        self.serit_genislik_m = self.nominal

    def guncelle(self, frame_bgr, engel_kutulari=None, telemetri=None):
        if len(self._gen_ornekler) >= self.PENCERE:      # kilitlenme yok: en eski ölçümü bırak
            self._gen_ornekler.pop(0)
        if self.baslangic_genislik_m is not None:
            self.baslangic_genislik_m = float(np.clip(np.median(self._gen_ornekler) if self._gen_ornekler
                                                      else self.baslangic_genislik_m, self.alt, self.ust))
        else:
            self.baslangic_genislik_m = self.nominal      # ilk karelerden itibaren fiziksel ön bilgi
        self.serit_genislik_m = float(np.clip(self.serit_genislik_m, self.alt, self.ust))
        return super().guncelle(frame_bgr, engel_kutulari, telemetri)
