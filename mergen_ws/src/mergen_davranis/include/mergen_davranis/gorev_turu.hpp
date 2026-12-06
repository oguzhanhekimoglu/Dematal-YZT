#pragma once

#include <map>
#include <string>

namespace mergen_davranis {

// Gorev turu metnini ("yolcu" | "gecis") normallestirir; eski "durak" adini "yolcu"ya esler.
std::string gorevTuruNormallestir(const std::string& tur,
                                  const std::string& varsayilan = "yolcu");

// "gorev_1:yolcu,gorev_2:gecis" bicimindeki parametreyi kucuk harfli nokta adi -> tur eslemesine ayristirir.
std::map<std::string, std::string> gorevTurleriAyristir(const std::string& metin);

// GEOJSON noktasinin agac icindeki turunu belirler:
//   datum | start | park_giris | park_alani | yolcu | gecis.
// Oncelik (gorev/yolcu/gecis noktalari icin):
//   1) tum_gorevler_gecis true ise "gecis" (datum/start/park* haric)
//   2) gorev_turleri eslemesinde acikca varsa o
//   3) ad "yolcu*" veya "durak*" ise "yolcu"
//   4) description icinde "yolcu" geciyorsa "yolcu"
//   5) varsayilan_gorev_turu ("yolcu" | "gecis")
std::string noktaTuruBelirle(const std::string& ad,
                             const std::string& aciklama,
                             const std::map<std::string, std::string>& gorev_turleri,
                             const std::string& varsayilan_gorev_turu = "yolcu",
                             bool tum_gorevler_gecis = false);

}  // namespace mergen_davranis
