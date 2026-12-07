#pragma once

#include <array>
#include <string>
#include <utility>
#include <vector>

namespace mergen_davranis {

struct EngelKutusu2D {
  double x = 0.0;
  double y = 0.0;
  double yaw = 0.0;
  double sx = 0.8;
  double sy = 0.8;
};

struct ParkYeriBilgisi {
  int id = -1;
  std::string ad;
  std::string levha = "park";  // "park" | "park_yasak"
  double merkez_x = 0.0;
  double merkez_y = 0.0;
  double yaw = 0.0;
  double genislik_m = 2.4;
  double uzunluk_m = 6.5;
};

struct ParkSonucuDeger {
  std::string sonuc = "uygun_degil";  // "tam" | "eksik" | "uygun_degil"
  int icerde_teker = 0;
  int disarda_teker = 4;
  int puan = -20;
  bool uygun_yer = false;
};

double aciSarRad(double rad);
double aciFarkRad(double a, double b);

bool obbKesisiyorMu(double ax, double ay, double ayaw, double asx, double asy,
                    double bx, double by, double byaw, double bsx, double bsy);

bool noktaParkYerindeMi(double px, double py, const ParkYeriBilgisi& yer, double pay_m = 0.0);

bool parkYeriDoluMu(const ParkYeriBilgisi& yer, const std::vector<EngelKutusu2D>& engeller);

std::array<std::pair<double, double>, 4> dortTekerNoktalari(
    double arac_x, double arac_y, double arac_yaw, double dingil_m, double iz_m);

void parkHedefPozu(const ParkYeriBilgisi& yer,
                   double on_uc_m,
                   double& hx_out,
                   double& hy_out,
                   double& hyaw_out,
                   double on_kenar_pay_m = 0.40);

ParkSonucuDeger parkSonucuHesapla(const ParkYeriBilgisi& yer,
                                  double arac_x,
                                  double arac_y,
                                  double arac_yaw,
                                  double dingil_m,
                                  double iz_m,
                                  const std::vector<EngelKutusu2D>& engeller);

std::vector<ParkYeriBilgisi> parkAlaniJsonAyristir(const std::string& json_metin);

}  // namespace mergen_davranis
