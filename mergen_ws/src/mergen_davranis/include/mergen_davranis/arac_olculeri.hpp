#pragma once

#include <string>

namespace mergen_davranis {

// on_uc_ofset_m parametresinin ayristirilmis hali ("auto" veya acik sayi).
struct OnUcAyari {
  bool otomatik = true;
  double varsayilan_m = 2.10;
  bool gecerli = true;
};

// "auto" / bos -> otomatik=true, gecerli sayi -> otomatik=false + deger,
// gecersiz metin -> otomatik=false, varsayilan_m, gecerli=false.
OnUcAyari onUcParametreAyristir(const std::string& metin, double varsayilan_m = 2.10);

// /demetal/arac_olculeri JSON icinden pozitif "on_uc_m" degerini cikarir.
bool aracOlculeriOnUcAyristir(const std::string& json_metin, double& on_uc_m_out);

}  // namespace mergen_davranis
