#pragma once

#include <map>
#include <string>
#include <vector>

namespace mergen_davranis {

// Harici kutuphane bagimliligi olmadan GEOJSON ve /demetal/surus_durum JSON
// icerigini okumak ve JSON cikti uretmek icin hafif yardimci.
struct JsonDeger {
  enum class Tur { BOS, MANTIK, SAYI, METIN, DIZI, NESNE };

  Tur tur = Tur::BOS;
  bool mantik = false;
  double sayi = 0.0;
  std::string metin;
  std::vector<JsonDeger> dizi;
  std::map<std::string, JsonDeger> nesne;

  bool nesneMi() const { return tur == Tur::NESNE; }
  bool diziMi() const { return tur == Tur::DIZI; }
  bool metinMi() const { return tur == Tur::METIN; }
  bool sayiMi() const { return tur == Tur::SAYI; }

  const JsonDeger* alan(const std::string& ad) const;
  std::string metinAl(const std::string& ad, const std::string& varsayilan = "") const;
  double sayiAl(const std::string& ad, double varsayilan = 0.0) const;
};

// JSON metnini ayristirir; hata durumunda false doner ve hata mesajini yazar.
bool jsonAyristir(const std::string& girdi, JsonDeger& cikti, std::string& hata);

// JSON metin kacisi (string escape) yapar.
std::string jsonMetinKacis(const std::string& s);

}  // namespace mergen_davranis
