#include "mergen_davranis/gorev_turu.hpp"

#include <algorithm>
#include <cctype>
#include <sstream>

namespace mergen_davranis {

namespace {

std::string kucukHarf(std::string s) {
  std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) {
    return static_cast<char>(std::tolower(c));
  });
  return s;
}

std::string kirp(const std::string& s) {
  size_t bas = 0;
  while (bas < s.size() && std::isspace(static_cast<unsigned char>(s[bas]))) {
    ++bas;
  }
  size_t son = s.size();
  while (son > bas && std::isspace(static_cast<unsigned char>(s[son - 1]))) {
    --son;
  }
  return s.substr(bas, son - bas);
}

bool basliyorMu(const std::string& s, const std::string& onek) {
  return s.size() >= onek.size() && s.compare(0, onek.size(), onek) == 0;
}

bool gecerliTurMu(const std::string& k) {
  return k == "yolcu" || k == "durak" || k == "gecis";
}

}  // namespace

std::string gorevTuruNormallestir(const std::string& tur, const std::string& varsayilan) {
  std::string k = kucukHarf(kirp(tur));
  if (k == "yolcu" || k == "durak") return "yolcu";
  if (k == "gecis") return "gecis";
  std::string v = kucukHarf(kirp(varsayilan));
  if (v == "gecis") return "gecis";
  return "yolcu";
}

std::map<std::string, std::string> gorevTurleriAyristir(const std::string& metin) {
  std::map<std::string, std::string> sonuc;
  std::stringstream ss(metin);
  std::string parca;
  while (std::getline(ss, parca, ',')) {
    size_t ayir = parca.find(':');
    if (ayir == std::string::npos) continue;
    std::string ad = kucukHarf(kirp(parca.substr(0, ayir)));
    std::string tur = kucukHarf(kirp(parca.substr(ayir + 1)));
    if (ad.empty() || !gecerliTurMu(tur)) continue;
    sonuc[ad] = gorevTuruNormallestir(tur);
  }
  return sonuc;
}

std::string noktaTuruBelirle(const std::string& ad,
                             const std::string& aciklama,
                             const std::map<std::string, std::string>& gorev_turleri,
                             const std::string& varsayilan_gorev_turu,
                             bool tum_gorevler_gecis) {
  std::string k = kucukHarf(kirp(ad));
  if (k == "datum") return "datum";
  if (k == "start") return "start";
  if (k == "park_giris") return "park_giris";
  if (basliyorMu(k, "park")) return "park_alani";
  if (tum_gorevler_gecis) return "gecis";

  auto it = gorev_turleri.find(k);
  if (it != gorev_turleri.end()) {
    return gorevTuruNormallestir(it->second, varsayilan_gorev_turu);
  }
  if (basliyorMu(k, "yolcu") || basliyorMu(k, "durak")) {
    return "yolcu";
  }
  if (kucukHarf(aciklama).find("yolcu") != std::string::npos) {
    return "yolcu";
  }
  return gorevTuruNormallestir(varsayilan_gorev_turu);
}

}  // namespace mergen_davranis
