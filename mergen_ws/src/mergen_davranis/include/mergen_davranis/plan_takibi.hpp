#pragma once

#include <cstddef>
#include <vector>

#include "mergen_davranis/kara_tahta_anahtarlari.hpp"

namespace mergen_davranis {

struct PlanSapmaSonucu {
  bool gecerli = false;
  std::size_t en_yakin_indeks = 0;
  double yanal_mesafe_m = 0.0;
  double yon_fark_deg = 0.0;
};

// base_link konumunun (x, y, yaw) /plan polycizgisine en yakin parcasina olan
// yanal mesafesini ve yon farkini (deg) hesaplar.
PlanSapmaSonucu planSapmaHesapla(const std::vector<PlanNoktasi>& plan,
                                 double x,
                                 double y,
                                 double yaw,
                                 double esik_m = 3.0);

// /plan'in girilmez levhasinin arkasindaki yol parcasina girip girmedigini denetler.
bool planGirilmezYolunaGiriyorMu(const std::vector<PlanNoktasi>& plan,
                                 double arac_x,
                                 double arac_y,
                                 double arac_yaw,
                                 double levha_x,
                                 double levha_y);

}  // namespace mergen_davranis
