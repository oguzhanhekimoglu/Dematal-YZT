#pragma once

#include <string>

#include "mergen_davranis/kara_tahta_anahtarlari.hpp"

namespace mergen_davranis {

// Mevcut gorev veya park girisi hedefi icin "en yakin yaklasma" (d_min) ve
// "hedef gecildi" izini tutar.
// Pure C++ olarak ayrilmistir; hem DunyaDurumu hem ROS'suz GTest kullanabilir.
class HedefTakibi {
 public:
  struct Ayarlar {
    double yaklasma_m = 4.0;
    double gecme_payi_m = 0.3;
    double gecis_yanal_sinir_m = 5.0;
    double kacirma_ileri_esigi_m = 2.0;
  };

  struct Sonuc {
    double mesafe_m = -1.0;
    double en_yakin_m = -1.0;
    double ileri_mesafe_m = sonsuzMesafe();
    double yanal_mesafe_m = sonsuzMesafe();
    bool gecildi = false;
    bool kacirildi = false;
    bool izleme_basladi = false;
  };

  HedefTakibi() = default;
  explicit HedefTakibi(const Ayarlar& ayarlar);

  // Iz durumunu sifirlar (gorev indeksi veya hedef listesi degistiginde).
  void sifirla();

  // Aracin on ucuna (front_tip) gore mesafe, en yakin yaklasma, gecilme ve kacirilma durumunu gunceller.
  // Gorev indeksi veya hedef adi degisirse onceki iz otomatik sifirlanir.
  Sonuc guncelle(int gorev_indeksi,
                 const std::string& hedef_adi,
                 bool izlenebilir,
                 double on_x,
                 double on_y,
                 double arac_yaw,
                 double hedef_x,
                 double hedef_y,
                 bool kacirma_etkin = true);

 private:
  Ayarlar ayarlar_;
  int takip_indeksi_ = -1;
  std::string takip_adi_;
  bool izleme_basladi_ = false;
  double d_min_ = -1.0;
  bool gecildi_ = false;
  bool once_onunde_ = false;
  bool kacirildi_ = false;
};

}  // namespace mergen_davranis
