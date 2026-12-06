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
}

HedefTakibi::Sonuc HedefTakibi::guncelle(int gorev_indeksi,
                                         const std::string& hedef_adi,
                                         bool izlenebilir,
                                         double on_x,
                                         double on_y,
                                         double arac_yaw,
                                         double hedef_x,
                                         double hedef_y) {
  if (gorev_indeksi != takip_indeksi_ || hedef_adi != takip_adi_) {
    sifirla();
    takip_indeksi_ = gorev_indeksi;
    takip_adi_ = hedef_adi;
  }

  Sonuc s;
  s.en_yakin_m = d_min_;
  s.gecildi = gecildi_;
  s.izleme_basladi = izleme_basladi_;

  if (!izlenebilir) {
    return s;
  }

  double dx = hedef_x - on_x;
  double dy = hedef_y - on_y;
  double d = std::hypot(dx, dy);
  double ileri = dx * std::cos(arac_yaw) + dy * std::sin(arac_yaw);

  if (!izleme_basladi_ && d <= ayarlar_.yaklasma_m) {
    izleme_basladi_ = true;
    d_min_ = d;
  }

  if (izleme_basladi_) {
    if (d_min_ < 0.0 || d < d_min_) {
      d_min_ = d;
    }
    // Hedef yaklasim penceresine girdikten sonra uzaklasmaya baslandi ve hedef artik aracin arkasinda.
    if (d > d_min_ + ayarlar_.gecme_payi_m && ileri < 0.0) {
      gecildi_ = true;
    }
  }

  s.mesafe_m = d;
  s.en_yakin_m = d_min_;
  s.ileri_mesafe_m = ileri;
  s.gecildi = gecildi_;
  s.izleme_basladi = izleme_basladi_;
  return s;
}

}  // namespace mergen_davranis
