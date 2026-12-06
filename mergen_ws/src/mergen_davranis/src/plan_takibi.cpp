#include "mergen_davranis/plan_takibi.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace mergen_davranis {

namespace {

constexpr double kPi = 3.14159265358979323846;

double aciSarRad(double aci) {
  return std::atan2(std::sin(aci), std::cos(aci));
}

double aciFarkDeg(double a, double b) {
  return std::abs(aciSarRad(a - b)) * (180.0 / kPi);
}

}  // namespace

PlanSapmaSonucu planSapmaHesapla(const std::vector<PlanNoktasi>& plan,
                                 double x,
                                 double y,
                                 double yaw,
                                 double esik_m) {
  PlanSapmaSonucu sonuc;
  if (plan.empty() || !std::isfinite(x) || !std::isfinite(y) || !std::isfinite(yaw)) {
    return sonuc;
  }

  sonuc.gecerli = true;
  if (plan.size() == 1) {
    sonuc.en_yakin_indeks = 0;
    sonuc.yanal_mesafe_m = std::hypot(x - plan[0].x, y - plan[0].y);
    double pyaw = plan[0].yaw_var ? plan[0].yaw : yaw;
    sonuc.yon_fark_deg = aciFarkDeg(yaw, pyaw);
    return sonuc;
  }

  double en_iyi_d = std::numeric_limits<double>::infinity();
  double en_iyi_yaw_fark = 0.0;
  std::size_t en_iyi_i = 0;

  double uyumlu_d = std::numeric_limits<double>::infinity();
  double uyumlu_yaw_fark = 0.0;
  std::size_t uyumlu_i = 0;

  for (std::size_t i = 0; i + 1 < plan.size(); ++i) {
    const double ax = plan[i].x;
    const double ay = plan[i].y;
    const double bx = plan[i + 1].x;
    const double by = plan[i + 1].y;
    const double dx = bx - ax;
    const double dy = by - ay;
    const double l2 = dx * dx + dy * dy;

    double px = ax;
    double py = ay;
    double seg_yaw = plan[i].yaw_var ? plan[i].yaw : yaw;
    if (l2 > 1e-9) {
      double t = ((x - ax) * dx + (y - ay) * dy) / l2;
      t = std::max(0.0, std::min(1.0, t));
      px = ax + t * dx;
      py = ay + t * dy;
      seg_yaw = std::atan2(dy, dx);
    }

    const double d = std::hypot(x - px, y - py);
    const double yf = aciFarkDeg(yaw, seg_yaw);
    if (d < en_iyi_d) {
      en_iyi_d = d;
      en_iyi_yaw_fark = yf;
      en_iyi_i = i;
    }
    if (yf <= 90.0 && d < uyumlu_d) {
      uyumlu_d = d;
      uyumlu_yaw_fark = yf;
      uyumlu_i = i;
    }
  }

  // Iki yonlu / kendini kesen rotalarda kendi seridimiz esik icindeyse ters seridi secme.
  if (uyumlu_d <= esik_m) {
    sonuc.en_yakin_indeks = uyumlu_i;
    sonuc.yanal_mesafe_m = uyumlu_d;
    sonuc.yon_fark_deg = uyumlu_yaw_fark;
  } else {
    sonuc.en_yakin_indeks = en_iyi_i;
    sonuc.yanal_mesafe_m = en_iyi_d;
    sonuc.yon_fark_deg = en_iyi_yaw_fark;
  }
  return sonuc;
}

bool planGirilmezYolunaGiriyorMu(const std::vector<PlanNoktasi>& plan,
                                 double arac_x,
                                 double arac_y,
                                 double arac_yaw,
                                 double levha_x,
                                 double levha_y) {
  if (plan.size() < 2 || !std::isfinite(arac_x) || !std::isfinite(arac_y) ||
      !std::isfinite(arac_yaw) || !std::isfinite(levha_x) || !std::isfinite(levha_y)) {
    return false;
  }

  const auto sapma = planSapmaHesapla(plan, arac_x, arac_y, arac_yaw);
  const std::size_t bas = sapma.gecerli ? sapma.en_yakin_indeks : 0;

  const double fx = std::cos(arac_yaw);
  const double fy = std::sin(arac_yaw);
  double katedilen_m = 0.0;

  for (std::size_t i = bas; i + 1 < plan.size(); ++i) {
    const double dx = plan[i + 1].x - plan[i].x;
    const double dy = plan[i + 1].y - plan[i].y;
    const double seg_len = std::hypot(dx, dy);
    if (seg_len < 1e-6) {
      continue;
    }
    katedilen_m += seg_len;
    if (katedilen_m > 40.0) {
      break;
    }

    const double seg_yaw = std::atan2(dy, dx);
    if (aciFarkDeg(seg_yaw, arac_yaw) >= 75.0) {
      continue;
    }

    // Segment bitis noktasi ve orta noktasi icin levha arkasindaki yol bolgesini kontrol et
    for (double t : {0.5, 1.0}) {
      const double px = plan[i].x + t * dx;
      const double py = plan[i].y + t * dy;
      const double rx = px - levha_x;
      const double ry = py - levha_y;
      const double ileri_proj = rx * fx + ry * fy;
      const double yanal = std::abs(-rx * fy + ry * fx);
      if (ileri_proj >= 0.5 && ileri_proj <= 10.0 && yanal <= 3.5) {
        return true;
      }
    }
  }
  return false;
}

}  // namespace mergen_davranis
