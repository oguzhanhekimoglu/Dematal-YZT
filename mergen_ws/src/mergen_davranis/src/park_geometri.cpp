#include "mergen_davranis/park_geometri.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include "mergen_davranis/basit_json.hpp"

namespace mergen_davranis {

namespace {

std::array<std::pair<double, double>, 4> kutuKoseleri(
    double cx, double cy, double yaw, double sx, double sy) {
  const double hx = 0.5 * std::max(0.05, sx);
  const double hy = 0.5 * std::max(0.05, sy);
  const double c = std::cos(yaw);
  const double s = std::sin(yaw);
  const double dx[4] = {hx, hx, -hx, -hx};
  const double dy[4] = {hy, -hy, -hy, hy};
  std::array<std::pair<double, double>, 4> out;
  for (int i = 0; i < 4; ++i) {
    out[static_cast<size_t>(i)] = {
        cx + c * dx[i] - s * dy[i],
        cy + s * dx[i] + c * dy[i],
    };
  }
  return out;
}

bool eksenlerdeAyriliyorMu(const std::array<std::pair<double, double>, 4>& a,
                           const std::array<std::pair<double, double>, 4>& b) {
  for (int i = 0; i < 2; ++i) {
    const double ex = a[static_cast<size_t>(i + 1)].first - a[static_cast<size_t>(i)].first;
    const double ey = a[static_cast<size_t>(i + 1)].second - a[static_cast<size_t>(i)].second;
    const double uzun = std::hypot(ex, ey);
    if (uzun < 1e-9) continue;
    const double ax = ex / uzun;
    const double ay = ey / uzun;

    double a_min = std::numeric_limits<double>::infinity();
    double a_max = -std::numeric_limits<double>::infinity();
    double b_min = std::numeric_limits<double>::infinity();
    double b_max = -std::numeric_limits<double>::infinity();
    for (int k = 0; k < 4; ++k) {
      const double pa = a[static_cast<size_t>(k)].first * ax + a[static_cast<size_t>(k)].second * ay;
      const double pb = b[static_cast<size_t>(k)].first * ax + b[static_cast<size_t>(k)].second * ay;
      a_min = std::min(a_min, pa);
      a_max = std::max(a_max, pa);
      b_min = std::min(b_min, pb);
      b_max = std::max(b_max, pb);
    }
    if (a_max < b_min || b_max < a_min) {
      return true;
    }
  }
  return false;
}

}  // namespace

double aciSarRad(double rad) {
  return std::atan2(std::sin(rad), std::cos(rad));
}

double aciFarkRad(double a, double b) {
  return aciSarRad(a - b);
}

bool obbKesisiyorMu(double ax, double ay, double ayaw, double asx, double asy,
                    double bx, double by, double byaw, double bsx, double bsy) {
  const auto ka = kutuKoseleri(ax, ay, ayaw, asx, asy);
  const auto kb = kutuKoseleri(bx, by, byaw, bsx, bsy);
  return !eksenlerdeAyriliyorMu(ka, kb) && !eksenlerdeAyriliyorMu(kb, ka);
}

bool noktaParkYerindeMi(double px, double py, const ParkYeriBilgisi& yer, double pay_m) {
  const double dx = px - yer.merkez_x;
  const double dy = py - yer.merkez_y;
  const double c = std::cos(yer.yaw);
  const double s = std::sin(yer.yaw);
  const double lokal_x = dx * c + dy * s;
  const double lokal_y = -dx * s + dy * c;
  const double hx = 0.5 * yer.uzunluk_m - pay_m;
  const double hy = 0.5 * yer.genislik_m - pay_m;
  return std::abs(lokal_x) <= hx + 1e-6 && std::abs(lokal_y) <= hy + 1e-6;
}

bool parkYeriDoluMu(const ParkYeriBilgisi& yer, const std::vector<EngelKutusu2D>& engeller) {
  for (const auto& e : engeller) {
    if (!std::isfinite(e.x) || !std::isfinite(e.y)) continue;
    if (obbKesisiyorMu(yer.merkez_x, yer.merkez_y, yer.yaw, yer.uzunluk_m, yer.genislik_m,
                       e.x, e.y, e.yaw, e.sx, e.sy)) {
      return true;
    }
  }
  return false;
}

std::array<std::pair<double, double>, 4> dortTekerNoktalari(
    double arac_x, double arac_y, double arac_yaw, double dingil_m, double iz_m) {
  const double yari_iz = 0.5 * std::max(0.2, iz_m);
  const double l = std::max(0.2, dingil_m);
  const double c = std::cos(arac_yaw);
  const double s = std::sin(arac_yaw);
  const double lx[4] = {0.0, 0.0, l, l};
  const double ly[4] = {yari_iz, -yari_iz, yari_iz, -yari_iz};
  std::array<std::pair<double, double>, 4> out;
  for (int i = 0; i < 4; ++i) {
    out[static_cast<size_t>(i)] = {
        arac_x + c * lx[i] - s * ly[i],
        arac_y + s * lx[i] + c * ly[i],
    };
  }
  return out;
}

void parkHedefPozu(const ParkYeriBilgisi& yer,
                   double on_uc_m,
                   double& hx_out,
                   double& hy_out,
                   double& hyaw_out,
                   double on_kenar_pay_m) {
  double s_hedef = 0.5 * yer.uzunluk_m - on_kenar_pay_m - on_uc_m;
  s_hedef = std::max(-0.5 * yer.uzunluk_m + 0.1, std::min(0.5 * yer.uzunluk_m - 0.4, s_hedef));
  hx_out = yer.merkez_x + s_hedef * std::cos(yer.yaw);
  hy_out = yer.merkez_y + s_hedef * std::sin(yer.yaw);
  hyaw_out = aciSarRad(yer.yaw);
}

ParkSonucuDeger parkSonucuHesapla(const ParkYeriBilgisi& yer,
                                  double arac_x,
                                  double arac_y,
                                  double arac_yaw,
                                  double dingil_m,
                                  double iz_m,
                                  const std::vector<EngelKutusu2D>& engeller) {
  ParkSonucuDeger out;
  const auto tekerler = dortTekerNoktalari(arac_x, arac_y, arac_yaw, dingil_m, iz_m);
  int icerde = 0;
  for (const auto& t : tekerler) {
    if (noktaParkYerindeMi(t.first, t.second, yer)) {
      ++icerde;
    }
  }
  out.icerde_teker = icerde;
  out.disarda_teker = 4 - icerde;

  const bool levha_uygun = (yer.levha == "park");
  const bool engelli = parkYeriDoluMu(yer, engeller);
  out.uygun_yer = levha_uygun && !engelli;

  if (!out.uygun_yer) {
    out.sonuc = "uygun_degil";
    out.puan = -20;
    return out;
  }
  if (icerde == 4) {
    out.sonuc = "tam";
    out.puan = 80;
    return out;
  }
  out.sonuc = "eksik";
  out.puan = 20;
  return out;
}

std::vector<ParkYeriBilgisi> parkAlaniJsonAyristir(const std::string& json_metin) {
  std::vector<ParkYeriBilgisi> out;
  JsonDeger kok;
  std::string hata;
  if (!jsonAyristir(json_metin, kok, hata) || !kok.nesneMi()) {
    return out;
  }
  const JsonDeger* yerler = kok.alan("yerler");
  if (!yerler || !yerler->diziMi()) {
    return out;
  }
  for (size_t i = 0; i < yerler->dizi.size(); ++i) {
    const JsonDeger& y = yerler->dizi[i];
    if (!y.nesneMi()) continue;
    const JsonDeger* merkez = y.alan("merkez");
    if (!merkez || !merkez->nesneMi()) continue;

    ParkYeriBilgisi p;
    p.id = static_cast<int>(std::llround(y.sayiAl("id", static_cast<double>(i + 1))));
    p.ad = y.metinAl("ad", "park_" + std::to_string(p.id));
    p.levha = y.metinAl("levha", "park");
    p.merkez_x = merkez->sayiAl("x", 0.0);
    p.merkez_y = merkez->sayiAl("y", 0.0);
    const JsonDeger* yrad = y.alan("yaw_rad");
    if (yrad && yrad->sayiMi()) {
      p.yaw = yrad->sayi;
    } else {
      p.yaw = y.sayiAl("yaw_deg", 0.0) * M_PI / 180.0;
    }
    p.genislik_m = std::max(0.5, y.sayiAl("genislik_m", 2.4));
    p.uzunluk_m = std::max(1.0, y.sayiAl("uzunluk_m", 6.5));
    out.push_back(std::move(p));
  }
  return out;
}

}  // namespace mergen_davranis
