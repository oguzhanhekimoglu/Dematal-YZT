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

}  // namespace mergen_davranis
