#include "mergen_davranis/basit_json.hpp"

#include <cctype>
#include <cstdlib>
#include <sstream>

namespace mergen_davranis {

namespace {

class Cozumleyici {
 public:
  explicit Cozumleyici(const std::string& s) : s_(s) {}

  bool coz(JsonDeger& cikti, std::string& hata) {
    boslukAtla();
    if (!degerOku(cikti, hata)) {
      return false;
    }
    boslukAtla();
    if (pos_ != s_.size()) {
      hata = "JSON sonunda beklenmeyen karakter";
      return false;
    }
    return true;
  }

 private:
  const std::string& s_;
  size_t pos_ = 0;

  void boslukAtla() {
    while (pos_ < s_.size() && std::isspace(static_cast<unsigned char>(s_[pos_]))) {
      ++pos_;
    }
  }

  bool karakterBekle(char beklenen, std::string& hata) {
    boslukAtla();
    if (pos_ >= s_.size() || s_[pos_] != beklenen) {
      hata = std::string("Beklenen karakter '") + beklenen + "'";
      return false;
    }
    ++pos_;
    return true;
  }

  bool degerOku(JsonDeger& d, std::string& hata) {
    boslukAtla();
    if (pos_ >= s_.size()) {
      hata = "Beklenmeyen JSON sonu";
      return false;
    }
    char c = s_[pos_];
    if (c == '{') return nesneOku(d, hata);
    if (c == '[') return diziOku(d, hata);
    if (c == '"') {
      d = JsonDeger{};
      d.tur = JsonDeger::Tur::METIN;
      return metinOku(d.metin, hata);
    }
    if (c == 't' && s_.compare(pos_, 4, "true") == 0) {
      d = JsonDeger{};
      d.tur = JsonDeger::Tur::MANTIK;
      d.mantik = true;
      pos_ += 4;
      return true;
    }
    if (c == 'f' && s_.compare(pos_, 5, "false") == 0) {
      d = JsonDeger{};
      d.tur = JsonDeger::Tur::MANTIK;
      d.mantik = false;
      pos_ += 5;
      return true;
    }
    if (c == 'n' && s_.compare(pos_, 4, "null") == 0) {
      d = JsonDeger{};
      d.tur = JsonDeger::Tur::BOS;
      pos_ += 4;
      return true;
    }
    if (c == '-' || std::isdigit(static_cast<unsigned char>(c))) {
      return sayiOku(d, hata);
    }
    hata = std::string("Gecersiz JSON baslangici: ") + c;
    return false;
  }

  bool metinOku(std::string& out, std::string& hata) {
    if (pos_ >= s_.size() || s_[pos_] != '"') {
      hata = "Metin tirnak ile baslamali";
      return false;
    }
    ++pos_;
    out.clear();
    while (pos_ < s_.size()) {
      char c = s_[pos_++];
      if (c == '"') return true;
      if (c == '\\') {
        if (pos_ >= s_.size()) {
          hata = "Tamamlanmamis kacis dizisi";
          return false;
        }
        char k = s_[pos_++];
        switch (k) {
          case '"': out.push_back('"'); break;
          case '\\': out.push_back('\\'); break;
          case '/': out.push_back('/'); break;
          case 'b': out.push_back('\b'); break;
          case 'f': out.push_back('\f'); break;
          case 'n': out.push_back('\n'); break;
          case 'r': out.push_back('\r'); break;
          case 't': out.push_back('\t'); break;
          case 'u': {
            // 4 hex hane: temel ASCII veya ? olarak atla
            if (pos_ + 4 > s_.size()) {
              hata = "Eksik unicode kacisi";
              return false;
            }
            unsigned long kod = std::strtoul(s_.substr(pos_, 4).c_str(), nullptr, 16);
            pos_ += 4;
            out.push_back(kod < 128 ? static_cast<char>(kod) : '?');
            break;
          }
          default:
            out.push_back(k);
            break;
        }
      } else {
        out.push_back(c);
      }
    }
    hata = "Kapanmamis metin";
    return false;
  }

  bool sayiOku(JsonDeger& d, std::string& hata) {
    const char* bas = s_.c_str() + pos_;
    char* son = nullptr;
    double val = std::strtod(bas, &son);
    if (son == bas) {
      hata = "Gecersiz sayi";
      return false;
    }
    pos_ = static_cast<size_t>(son - s_.c_str());
    d = JsonDeger{};
    d.tur = JsonDeger::Tur::SAYI;
    d.sayi = val;
    return true;
  }

  bool diziOku(JsonDeger& d, std::string& hata) {
    d = JsonDeger{};
    d.tur = JsonDeger::Tur::DIZI;
    ++pos_;  // '['
    boslukAtla();
    if (pos_ < s_.size() && s_[pos_] == ']') {
      ++pos_;
      return true;
    }
    while (true) {
      JsonDeger eleman;
      if (!degerOku(eleman, hata)) return false;
      d.dizi.push_back(std::move(eleman));
      boslukAtla();
      if (pos_ < s_.size() && s_[pos_] == ',') {
        ++pos_;
        continue;
      }
      return karakterBekle(']', hata);
    }
  }

  bool nesneOku(JsonDeger& d, std::string& hata) {
    d = JsonDeger{};
    d.tur = JsonDeger::Tur::NESNE;
    ++pos_;  // '{'
    boslukAtla();
    if (pos_ < s_.size() && s_[pos_] == '}') {
      ++pos_;
      return true;
    }
    while (true) {
      boslukAtla();
      std::string ad;
      if (!metinOku(ad, hata)) return false;
      if (!karakterBekle(':', hata)) return false;
      JsonDeger val;
      if (!degerOku(val, hata)) return false;
      d.nesne[std::move(ad)] = std::move(val);
      boslukAtla();
      if (pos_ < s_.size() && s_[pos_] == ',') {
        ++pos_;
        continue;
      }
      return karakterBekle('}', hata);
    }
  }
};

}  // namespace

const JsonDeger* JsonDeger::alan(const std::string& ad) const {
  if (tur != Tur::NESNE) return nullptr;
  auto it = nesne.find(ad);
  return it == nesne.end() ? nullptr : &it->second;
}

std::string JsonDeger::metinAl(const std::string& ad, const std::string& varsayilan) const {
  const JsonDeger* p = alan(ad);
  return (p && p->tur == Tur::METIN) ? p->metin : varsayilan;
}

double JsonDeger::sayiAl(const std::string& ad, double varsayilan) const {
  const JsonDeger* p = alan(ad);
  return (p && p->tur == Tur::SAYI) ? p->sayi : varsayilan;
}

bool jsonAyristir(const std::string& girdi, JsonDeger& cikti, std::string& hata) {
  Cozumleyici c(girdi);
  return c.coz(cikti, hata);
}

std::string jsonMetinKacis(const std::string& s) {
  std::ostringstream oss;
  for (unsigned char c : s) {
    switch (c) {
      case '"': oss << "\\\""; break;
      case '\\': oss << "\\\\"; break;
      case '\b': oss << "\\b"; break;
      case '\f': oss << "\\f"; break;
      case '\n': oss << "\\n"; break;
      case '\r': oss << "\\r"; break;
      case '\t': oss << "\\t"; break;
      default:
        if (c < 0x20) {
          oss << ' ';
        } else {
          oss << static_cast<char>(c);
        }
        break;
    }
  }
  return oss.str();
}

}  // namespace mergen_davranis
