#include "mergen_davranis/arac_olculeri.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdlib>

#include "mergen_davranis/basit_json.hpp"

namespace mergen_davranis {

namespace {

std::string kirpVeKucult(const std::string& s) {
  size_t bas = 0;
  while (bas < s.size() && std::isspace(static_cast<unsigned char>(s[bas]))) {
    ++bas;
  }
  size_t son = s.size();
  while (son > bas && std::isspace(static_cast<unsigned char>(s[son - 1]))) {
    --son;
  }
  std::string out = s.substr(bas, son - bas);
  std::transform(out.begin(), out.end(), out.begin(), [](unsigned char c) {
    return static_cast<char>(std::tolower(c));
  });
  return out;
}

}  // namespace

OnUcAyari onUcParametreAyristir(const std::string& metin, double varsayilan_m) {
  OnUcAyari sonuc;
  sonuc.varsayilan_m = varsayilan_m;

  std::string k = kirpVeKucult(metin);
  if (k.empty() || k == "auto") {
    sonuc.otomatik = true;
    sonuc.gecerli = true;
    return sonuc;
  }

  sonuc.otomatik = false;
  char* bitis = nullptr;
  double val = std::strtod(k.c_str(), &bitis);
  if (bitis == k.c_str() || *bitis != '\0' || !std::isfinite(val) || val <= 0.0) {
    sonuc.gecerli = false;
    return sonuc;
  }

  sonuc.varsayilan_m = val;
  sonuc.gecerli = true;
  return sonuc;
}

bool aracOlculeriOnUcAyristir(const std::string& json_metin, double& on_uc_m_out) {
  JsonDeger kok;
  std::string hata;
  if (!jsonAyristir(json_metin, kok, hata) || !kok.nesneMi()) {
    return false;
  }
  const JsonDeger* alan = kok.alan("on_uc_m");
  if (!alan || !alan->sayiMi() || !std::isfinite(alan->sayi) || alan->sayi <= 0.0) {
    return false;
  }
  on_uc_m_out = alan->sayi;
  return true;
}

bool aracOlculeriAyristir(const std::string& json_metin, AracOlculeriBilgisi& out) {
  JsonDeger kok;
  std::string hata;
  if (!jsonAyristir(json_metin, kok, hata) || !kok.nesneMi()) {
    return false;
  }
  bool herhangi = false;
  auto oku = [&](const char* ad, double& hedef, double alt_sinir) {
    const JsonDeger* alan = kok.alan(ad);
    if (alan && alan->sayiMi() && std::isfinite(alan->sayi) && alan->sayi > alt_sinir) {
      hedef = alan->sayi;
      herhangi = true;
    }
  };
  oku("on_uc_m", out.on_uc_m, 0.1);
  oku("dingil_m", out.dingil_m, 0.2);
  oku("uzunluk_m", out.uzunluk_m, 0.4);
  oku("genislik_m", out.genislik_m, 0.2);
  oku("iz_m", out.iz_m, 0.2);
  return herhangi;
}

}  // namespace mergen_davranis
