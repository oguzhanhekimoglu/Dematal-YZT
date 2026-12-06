#include "mergen_davranis/hedef_takibi.hpp"

#include <cmath>

namespace mergen_davranis {

HedefTakibi::HedefTakibi(const Ayarlar& ayarlar) : ayarlar_(ayarlar) {}

void HedefTakibi::sifirla() {
  takip_indeksi_ = -1;
  takip_adi_.clear();
  izleme_basladi_ = false;
  d_min_ = -1.0;
  gecildi_ = false;
  once_onunde_ = false;
  kacirildi_ = false;
}

HedefTakibi::Sonuc HedefTakibi::guncelle(int gorev_indeksi,
                                         const std::string& hedef_adi,
                                         bool izlenebilir,
                                         double on_x,
                                         double on_y,
                                         double arac_yaw,
                                         double hedef_x,
                                         double hedef_y,
                                         bool kacirma_etkin) {
  if (gorev_indeksi != takip_indeksi_ || hedef_adi != takip_adi_) {
    sifirla();
    takip_indeksi_ = gorev_indeksi;
    takip_adi_ = hedef_adi;
  }

  Sonuc s;
  s.en_yakin_m = d_min_;
  s.gecildi = gecildi_;
  s.kacirildi = kacirildi_;
  s.izleme_basladi = izleme_basladi_;

  if (!izlenebilir) {
    return s;
  }

  const double dx = hedef_x - on_x;
  const double dy = hedef_y - on_y;
  const double d = std::hypot(dx, dy);
  const double cy = std::cos(arac_yaw);
  const double sy = std::sin(arac_yaw);
  const double ileri = dx * cy + dy * sy;
  const double yanal = -dx * sy + dy * cy;

  if (ileri >= 0.0) {
    once_onunde_ = true;
  }

  const bool yanal_gecis_uygun = std::abs(yanal) <= ayarlar_.gecis_yanal_sinir_m;

  if (!izleme_basladi_ && yanal_gecis_uygun && d <= ayarlar_.yaklasma_m) {
    izleme_basladi_ = true;
    d_min_ = d;
  }

  if (izleme_basladi_ && yanal_gecis_uygun) {
    if (d_min_ < 0.0 || d < d_min_) {
      d_min_ = d;
    }
    // Hedef yaklasim penceresine girdikten sonra uzaklasmaya baslandi ve hedef artik aracin arkasinda.
    if (d > d_min_ + ayarlar_.gecme_payi_m && ileri < 0.0) {
      gecildi_ = true;
    }
  }

  // Yandan gecilen hedef: daha once onde goruldu, yanal sinir disinda ve ileri mesafe esigini gecti -> kacirildi.
  if (kacirma_etkin && !gecildi_ && !yanal_gecis_uygun &&
      once_onunde_ && ileri < -ayarlar_.kacirma_ileri_esigi_m) {
    kacirildi_ = true;
  }

  s.mesafe_m = d;
  s.en_yakin_m = d_min_;
  s.ileri_mesafe_m = ileri;
  s.yanal_mesafe_m = yanal;
  s.gecildi = gecildi_;
  s.kacirildi = kacirildi_;
  s.izleme_basladi = izleme_basladi_;
  return s;
}

}  // namespace mergen_davranis
