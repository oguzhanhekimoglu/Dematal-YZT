#include "mergen_davranis/lokalizasyon_asama.hpp"

#include <cmath>

namespace mergen_davranis {

namespace {

constexpr double DURMA_HIZ_ESIGI_MS = 0.05;
constexpr double ZAMAN_TOLERANS_S = 1e-9;

}  // namespace

LokalizasyonTakibi::LokalizasyonTakibi(const Ayarlar& ayarlar) : ayarlar_(ayarlar) {
  if (ayarlar_.baslangic_bekleme_s <= 0.0) {
    bekleme_tamam_ = true;
  }
}

void LokalizasyonTakibi::datumKuruldu() {
  gps_datum_kuruldu_ = true;
}

LokalizasyonTakibi::Sonuc LokalizasyonTakibi::guncelle(double sim_zaman_s,
                                                      bool global_taze,
                                                      const OdometriDurumu& global_odom,
                                                      bool local_taze,
                                                      const OdometriDurumu& local_odom,
                                                      bool kopru_taze,
                                                      double kopru_hiz_ms) {
  if (!ilk_konum_alindi_ && (local_odom.alindi || global_odom.alindi)) {
    ilk_konum_alindi_ = true;
    son_zaman_s_ = sim_zaman_s;
  }

  if (!bekleme_tamam_) {
    if (ayarlar_.baslangic_bekleme_s <= 0.0) {
      bekleme_tamam_ = true;
    } else if (ilk_konum_alindi_) {
      if (son_zaman_s_ < 0.0 || sim_zaman_s < son_zaman_s_) {
        son_zaman_s_ = sim_zaman_s;
      } else {
        double dt = sim_zaman_s - son_zaman_s_;
        son_zaman_s_ = sim_zaman_s;

        bool hiz_taze = local_taze || global_taze || kopru_taze;
        double olculen_hiz = kopru_taze ? kopru_hiz_ms
                                        : (local_taze ? local_odom.hiz_x : global_odom.hiz_x);
        if (hiz_taze && std::isfinite(olculen_hiz) &&
            std::abs(olculen_hiz) < DURMA_HIZ_ESIGI_MS) {
          durarak_gecen_s_ += dt;
          if (durarak_gecen_s_ + ZAMAN_TOLERANS_S >= ayarlar_.baslangic_bekleme_s) {
            bekleme_tamam_ = true;
          }
        }
      }
    }
  }

  Sonuc s;
  if (!bekleme_tamam_) {
    s.lok_asama = "bekleme";
  } else if (!ayarlar_.gps_kullan || gps_datum_kuruldu_) {
    s.lok_asama = "hazir";
  } else {
    s.lok_asama = "yon_arama";
  }

  if (s.lok_asama == "hazir") {
    if (ayarlar_.gps_kullan && global_taze) {
      s.konum_kaynak = "global";
      s.aktif_odom = global_odom;
    } else if (local_taze) {
      s.konum_kaynak = "local";
      s.aktif_odom = local_odom;
    }
  } else {
    // Bekleme ve yon_arama asamasinda datum kurulmadigi icin /odometry/local kullanilir.
    if (local_taze) {
      s.konum_kaynak = "local";
      s.aktif_odom = local_odom;
    }
  }

  s.konum_taze = (s.konum_kaynak != "yok");
  return s;
}

}  // namespace mergen_davranis
