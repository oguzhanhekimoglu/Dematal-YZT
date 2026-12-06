#include "mergen_davranis/algi_isleyici.hpp"

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <cstdlib>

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

bool gecerliFrameMi(const std_msgs::msg::Header& header) {
  return header.frame_id.empty() || header.frame_id == "base_link";
}

bool enIyiHipotezBul(const vision_msgs::msg::Detection3D& det,
                     double min_score,
                     std::string& class_id_out,
                     double& score_out,
                     geometry_msgs::msg::Point& poz_out) {
  bool bulundu = false;
  double en_yuksek = -1.0;
  for (const auto& r : det.results) {
    const double sc = r.hypothesis.score;
    if (!std::isfinite(sc) || sc < min_score) {
      continue;
    }
    const std::string cid = kirpVeKucult(r.hypothesis.class_id);
    if (cid.empty()) {
      continue;
    }
    if (!bulundu || sc > en_yuksek) {
      bulundu = true;
      en_yuksek = sc;
      class_id_out = cid;
      score_out = sc;
      const auto& p = r.pose.pose.position;
      const bool hyp_poz_var =
          (std::abs(p.x) > 1e-6 || std::abs(p.y) > 1e-6 || std::abs(p.z) > 1e-6);
      poz_out = hyp_poz_var ? p : det.bbox.center.position;
    }
  }
  return bulundu;
}

bool gecerliIsikSinifiMi(const std::string& cid) {
  return cid == "kirmizi" || cid == "sari" || cid == "yesil";
}

bool gecerliLevhaSinifiMi(const std::string& cid) {
  return !cid.empty() && cid != "yok";
}

bool dinamikEngelSinifiMi(const std::string& cid, bool hiz_var, double hiz_ms) {
  if (cid == "yaya") {
    return true;
  }
  if (cid == "arac") {
    return !hiz_var || std::abs(hiz_ms) >= 0.3;
  }
  return false;
}

double quatYawRad(const geometry_msgs::msg::Quaternion& q) {
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y),
                    1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

double aciSar(double r) {
  return std::atan2(std::sin(r), std::cos(r));
}

}  // namespace

bool engelHizCoz(const std::string& det_id, double& hiz_out) {
  const std::string k = kirpVeKucult(det_id);
  if (k.empty()) {
    return false;
  }
  const std::size_t v_pos = k.find("v=");
  if (v_pos != std::string::npos &&
      (v_pos == 0 || k[v_pos - 1] == '|' || k[v_pos - 1] == ';' ||
       k[v_pos - 1] == ',' || std::isspace(static_cast<unsigned char>(k[v_pos - 1])))) {
    char* bit = nullptr;
    const double val = std::strtod(k.c_str() + v_pos + 2, &bit);
    if (bit != k.c_str() + v_pos + 2 && std::isfinite(val)) {
      hiz_out = val;
      return true;
    }
  }
  const std::size_t vx_pos = k.find("vx=");
  const std::size_t vy_pos = k.find("vy=");
  if (vx_pos != std::string::npos && vy_pos != std::string::npos) {
    char* b1 = nullptr;
    char* b2 = nullptr;
    const double vx = std::strtod(k.c_str() + vx_pos + 3, &b1);
    const double vy = std::strtod(k.c_str() + vy_pos + 3, &b2);
    if (b1 != k.c_str() + vx_pos + 3 && b2 != k.c_str() + vy_pos + 3 &&
        std::isfinite(vx) && std::isfinite(vy)) {
      hiz_out = std::hypot(vx, vy);
      return true;
    }
  }
  return false;
}

double mesajDamgaSaniye(const std_msgs::msg::Header& header) {
  if (header.stamp.sec == 0 && header.stamp.nanosec == 0) {
    return -1.0;
  }
  return static_cast<double>(header.stamp.sec) +
         static_cast<double>(header.stamp.nanosec) * 1e-9;
}

bool algiTazeMi(double sim_zaman_s, double msg_zaman_s, double zaman_asimi_s) {
  if (!std::isfinite(sim_zaman_s) || !std::isfinite(msg_zaman_s) || msg_zaman_s < 0.0) {
    return false;
  }
  const double fark = sim_zaman_s - msg_zaman_s;
  return fark >= -0.05 && fark <= zaman_asimi_s;
}

IsikAlgiSonucu isikTespitiSec(const vision_msgs::msg::Detection3DArray& msg,
                               double on_uc_m,
                               const AlgiEsikAyarlari& ayar,
                               double sim_zaman_s) {
  IsikAlgiSonucu sonuc;
  const double msg_t = mesajDamgaSaniye(msg.header);
  if (!gecerliFrameMi(msg.header) || !algiTazeMi(sim_zaman_s, msg_t, ayar.zaman_asimi_s)) {
    return sonuc;
  }
  sonuc.taze = true;

  double en_yakin_d = sonsuzMesafe();
  for (const auto& det : msg.detections) {
    std::string cid;
    double sc = 0.0;
    geometry_msgs::msg::Point p;
    if (!enIyiHipotezBul(det, ayar.min_score, cid, sc, p) || !gecerliIsikSinifiMi(cid)) {
      continue;
    }
    if (!std::isfinite(p.x) || !std::isfinite(p.y)) {
      continue;
    }
    // Arac arkasinda kalmis veya yan seritteki isik yoksayilir.
    if (p.x < on_uc_m - 0.3 || std::abs(p.y) > ayar.isik_yanal_sinir_m) {
      continue;
    }
    const double d_on = std::max(0.0, p.x - on_uc_m);
    if (d_on < en_yakin_d) {
      en_yakin_d = d_on;
      sonuc.gecerli = true;
      sonuc.isik = cid;
      sonuc.mesafe_m = d_on;
      sonuc.x = p.x;
      sonuc.y = p.y;
      sonuc.score = sc;
    }
  }
  return sonuc;
}

LevhaAlgiSonucu levhaTespitiSec(const vision_msgs::msg::Detection3DArray& msg,
                                 double on_uc_m,
                                 const AlgiEsikAyarlari& ayar,
                                 double sim_zaman_s) {
  LevhaAlgiSonucu sonuc;
  const double msg_t = mesajDamgaSaniye(msg.header);
  if (!gecerliFrameMi(msg.header) || !algiTazeMi(sim_zaman_s, msg_t, ayar.zaman_asimi_s)) {
    return sonuc;
  }
  sonuc.taze = true;

  double en_yakin_d = sonsuzMesafe();
  for (const auto& det : msg.detections) {
    std::string cid;
    double sc = 0.0;
    geometry_msgs::msg::Point p;
    if (!enIyiHipotezBul(det, ayar.min_score, cid, sc, p) || !gecerliLevhaSinifiMi(cid)) {
      continue;
    }
    if (!std::isfinite(p.x) || !std::isfinite(p.y)) {
      continue;
    }
    if (p.x < on_uc_m - 0.5 || std::abs(p.y) > ayar.levha_yanal_sinir_m) {
      continue;
    }
    const double d_on = std::max(0.0, p.x - on_uc_m);
    if (d_on < en_yakin_d) {
      en_yakin_d = d_on;
      sonuc.gecerli = true;
      sonuc.levha = cid;
      sonuc.mesafe_m = d_on;
      sonuc.x = p.x;
      sonuc.y = p.y;
      sonuc.score = sc;
    }
  }
  return sonuc;
}

EngelAlgiSonucu engelTespitiSec(const vision_msgs::msg::Detection3DArray& msg,
                                 double on_uc_m,
                                 const AlgiEsikAyarlari& ayar,
                                 double sim_zaman_s) {
  EngelAlgiSonucu sonuc;
  const double msg_t = mesajDamgaSaniye(msg.header);
  if (!gecerliFrameMi(msg.header) || !algiTazeMi(sim_zaman_s, msg_t, ayar.zaman_asimi_s)) {
    return sonuc;
  }
  sonuc.taze = true;

  for (const auto& det : msg.detections) {
    std::string cid;
    double sc = 0.0;
    geometry_msgs::msg::Point p;
    if (!enIyiHipotezBul(det, ayar.min_score, cid, sc, p)) {
      continue;
    }
    if (!std::isfinite(p.x) || !std::isfinite(p.y)) {
      continue;
    }
    const double sx = std::isfinite(det.bbox.size.x) && det.bbox.size.x > 0.0 ? det.bbox.size.x : 0.0;
    const double sy = std::isfinite(det.bbox.size.y) && det.bbox.size.y > 0.0 ? det.bbox.size.y : 0.0;

    // Tamamen aracin on ucunun arkasinda kalan engelleri yoksay
    if (p.x + sx * 0.5 < on_uc_m - 0.5) {
      continue;
    }
    // Yanal koridor: engel kutusunun serit merkezine en yakin kenari sinir icinde olmali
    const double yanal_kenar = std::max(0.0, std::abs(p.y) - sy * 0.5);
    if (yanal_kenar > ayar.engel_yanal_sinir_m) {
      continue;
    }

    const double d_on = std::max(0.0, (p.x - sx * 0.5) - on_uc_m);
    if (d_on < sonuc.en_yakin_mesafe_m) {
      sonuc.en_yakin_mesafe_m = d_on;
    }

    double engel_v = 0.0;
    const bool hiz_var = engelHizCoz(det.id, engel_v);
    if (dinamikEngelSinifiMi(cid, hiz_var, engel_v)) {
      if (d_on < sonuc.dinamik_mesafe_m) {
        sonuc.dinamik_var = true;
        sonuc.dinamik_tur = cid;
        sonuc.dinamik_mesafe_m = d_on;
      }
    } else {
      if (d_on < sonuc.statik_mesafe_m) {
        sonuc.statik_var = true;
        sonuc.statik_mesafe_m = d_on;
      }
    }
  }
  return sonuc;
}

double yerelKoridordaStatikEngelSec(const vision_msgs::msg::Detection3DArray& msg,
                                    double on_uc_m,
                                    const std::vector<PlanNoktasi>& aktif_yol,
                                    double arac_x,
                                    double arac_y,
                                    double arac_yaw,
                                    double koridor_yari_genislik_m,
                                    const AlgiEsikAyarlari& ayar,
                                    double sim_zaman_s) {
  const double msg_t = mesajDamgaSaniye(msg.header);
  if (!gecerliFrameMi(msg.header) || !algiTazeMi(sim_zaman_s, msg_t, ayar.zaman_asimi_s)) {
    return sonsuzMesafe();
  }

  const bool yol_var =
      aktif_yol.size() >= 2 && std::isfinite(arac_x) && std::isfinite(arac_y) && std::isfinite(arac_yaw);

  std::vector<double> yol_s;
  double s_arac = 0.0;
  if (yol_var) {
    yol_s.resize(aktif_yol.size(), 0.0);
    for (std::size_t i = 1; i < aktif_yol.size(); ++i) {
      yol_s[i] = yol_s[i - 1] + std::hypot(aktif_yol[i].x - aktif_yol[i - 1].x,
                                           aktif_yol[i].y - aktif_yol[i - 1].y);
    }
    auto yolaIzdus = [&](double x, double y, double yaw_opt, bool yaw_kullan, double min_s,
                         double& s_out, double& l_out, double& px_out, double& py_out, double& seg_yaw_out) {
      double en_d = sonsuzMesafe();
      double uy_d = sonsuzMesafe();
      double uy_s = 0.0, uy_l = 0.0, uy_px = 0.0, uy_py = 0.0, uy_yaw = 0.0;
      for (std::size_t i = 0; i + 1 < aktif_yol.size(); ++i) {
        if (yol_s[i + 1] < min_s) continue;
        const double ax = aktif_yol[i].x, ay = aktif_yol[i].y;
        const double dx = aktif_yol[i + 1].x - ax, dy = aktif_yol[i + 1].y - ay;
        const double l2 = dx * dx + dy * dy;
        double px = ax, py = ay, syaw = 0.0, sp = yol_s[i];
        if (l2 > 1e-9) {
          const double t = std::max(0.0, std::min(1.0, ((x - ax) * dx + (y - ay) * dy) / l2));
          px = ax + t * dx;
          py = ay + t * dy;
          syaw = std::atan2(dy, dx);
          sp = yol_s[i] + t * std::sqrt(l2);
        }
        const double d = std::hypot(x - px, y - py);
        const double l_signed = -(x - px) * std::sin(syaw) + (y - py) * std::cos(syaw);
        if (d < en_d) {
          en_d = d;
          s_out = sp;
          l_out = l_signed;
          px_out = px;
          py_out = py;
          seg_yaw_out = syaw;
        }
        if (yaw_kullan && std::abs(aciSar(yaw_opt - syaw)) <= 1.57079632679 && d < uy_d) {
          uy_d = d;
          uy_s = sp;
          uy_l = l_signed;
          uy_px = px;
          uy_py = py;
          uy_yaw = syaw;
        }
      }
      if (yaw_kullan && uy_d <= 5.0) {
        s_out = uy_s;
        l_out = uy_l;
        px_out = uy_px;
        py_out = uy_py;
        seg_yaw_out = uy_yaw;
        return uy_d;
      }
      return en_d;
    };

    double l_a = 0.0, px_a = 0.0, py_a = 0.0, sy_a = 0.0;
    yolaIzdus(arac_x, arac_y, arac_yaw, true, -1e9, s_arac, l_a, px_a, py_a, sy_a);

    double en_yakin_d = sonsuzMesafe();
    const double ca = std::cos(arac_yaw), sa = std::sin(arac_yaw);
    for (const auto& det : msg.detections) {
      std::string cid;
      double sc = 0.0;
      geometry_msgs::msg::Point p;
      if (!enIyiHipotezBul(det, ayar.min_score, cid, sc, p)) continue;
      if (!std::isfinite(p.x) || !std::isfinite(p.y)) continue;

      double engel_v = 0.0;
      const bool hiz_var = engelHizCoz(det.id, engel_v);
      if (dinamikEngelSinifiMi(cid, hiz_var, engel_v)) continue;

      const double sx = std::isfinite(det.bbox.size.x) && det.bbox.size.x > 0.0 ? det.bbox.size.x : 0.8;
      const double sy = std::isfinite(det.bbox.size.y) && det.bbox.size.y > 0.0 ? det.bbox.size.y : 0.8;
      const double rel_yaw = quatYawRad(det.bbox.center.orientation);

      const double mx = arac_x + ca * p.x - sa * p.y;
      const double my = arac_y + sa * p.x + ca * p.y;
      const double myaw = aciSar(arac_yaw + rel_yaw);

      double sc_e = 0.0, lc_e = 0.0, px_e = 0.0, py_e = 0.0, sy_e = 0.0;
      const double d_yol = yolaIzdus(mx, my, 0.0, false, std::max(0.0, s_arac - 2.0),
                                     sc_e, lc_e, px_e, py_e, sy_e);
      if (!std::isfinite(d_yol) || d_yol > 8.0) continue;

      const double hx = 0.5 * sx, hy = 0.5 * sy;
      const double ce = std::cos(myaw), se = std::sin(myaw);
      const double ct = std::cos(sy_e), st = std::sin(sy_e);
      const std::array<std::pair<double, double>, 4> koseler = {{
          {hx, hy}, {hx, -hy}, {-hx, -hy}, {-hx, hy},
      }};
      double s0 = sonsuzMesafe(), s1 = -sonsuzMesafe();
      double l_min = sonsuzMesafe(), l_max = -sonsuzMesafe();
      for (const auto& k : koseler) {
        const double wx = mx + ce * k.first - se * k.second;
        const double wy = my + se * k.first + ce * k.second;
        const double rx = wx - px_e, ry = wy - py_e;
        const double sk = sc_e + rx * ct + ry * st;
        const double lk = -rx * st + ry * ct;
        s0 = std::min(s0, sk);
        s1 = std::max(s1, sk);
        l_min = std::min(l_min, lk);
        l_max = std::max(l_max, lk);
      }

      if (s1 < s_arac + on_uc_m - 0.5) continue;
      if (l_min >= koridor_yari_genislik_m || l_max <= -koridor_yari_genislik_m) continue;

      const double d_on = std::max(0.0, s0 - (s_arac + on_uc_m));
      if (d_on < en_yakin_d) {
        en_yakin_d = d_on;
      }
    }
    return en_yakin_d;
  }

  // Yol henuz yoksa base_link duz koridoru ile olc
  double en_yakin_d = sonsuzMesafe();
  for (const auto& det : msg.detections) {
    std::string cid;
    double sc = 0.0;
    geometry_msgs::msg::Point p;
    if (!enIyiHipotezBul(det, ayar.min_score, cid, sc, p)) continue;
    if (!std::isfinite(p.x) || !std::isfinite(p.y)) continue;

    double engel_v = 0.0;
    const bool hiz_var = engelHizCoz(det.id, engel_v);
    if (dinamikEngelSinifiMi(cid, hiz_var, engel_v)) continue;

    const double sx = std::isfinite(det.bbox.size.x) && det.bbox.size.x > 0.0 ? det.bbox.size.x : 0.0;
    const double sy = std::isfinite(det.bbox.size.y) && det.bbox.size.y > 0.0 ? det.bbox.size.y : 0.0;
    if (p.x + sx * 0.5 < on_uc_m - 0.5) continue;
    const double yanal_kenar = std::max(0.0, std::abs(p.y) - sy * 0.5);
    if (yanal_kenar >= koridor_yari_genislik_m) continue;

    const double d_on = std::max(0.0, (p.x - sx * 0.5) - on_uc_m);
    if (d_on < en_yakin_d) {
      en_yakin_d = d_on;
    }
  }
  return en_yakin_d;
}

bool statikEngelKapaliDurmaliMi(double mesafe_m, double hiz_ms, double fren_ivme_ms2, double pay_m) {
  if (!std::isfinite(mesafe_m) || mesafe_m < 0.0) {
    return true;
  }
  if (!std::isfinite(fren_ivme_ms2) || fren_ivme_ms2 <= 0.0 || !std::isfinite(pay_m)) {
    return mesafe_m <= pay_m;
  }
  const double v = std::isfinite(hiz_ms) ? std::abs(hiz_ms) : 0.0;
  const double d_fren = (v * v) / (2.0 * fren_ivme_ms2) + pay_m;
  return mesafe_m <= d_fren;
}

bool sariIkilemGecilmeliMi(double mesafe_m, double hiz_ms, double max_fren_ivme_ms2) {
  if (!std::isfinite(mesafe_m) || mesafe_m < 0.0 ||
      !std::isfinite(hiz_ms) || !std::isfinite(max_fren_ivme_ms2) ||
      max_fren_ivme_ms2 <= 0.0) {
    return false;
  }
  const double v = std::abs(hiz_ms);
  const double d_fren_min = (v * v) / (2.0 * max_fren_ivme_ms2);
  return mesafe_m < d_fren_min;
}

double isikYavaslamaHizSiniri(double mesafe_m, double hedef_mesafe_m, double konfor_ivme_ms2) {
  if (!std::isfinite(mesafe_m) || !std::isfinite(hedef_mesafe_m) ||
      !std::isfinite(konfor_ivme_ms2) || konfor_ivme_ms2 <= 0.0) {
    return sonsuzMesafe();
  }
  const double d_kalan = std::max(0.0, mesafe_m - hedef_mesafe_m);
  return std::sqrt(2.0 * konfor_ivme_ms2 * d_kalan);
}

bool isikDurmaliMi(const std::string& isik,
                   double mesafe_m,
                   double hiz_ms,
                   const std::string& beklenen,
                   double hedef_mesafe_m,
                   double dur_pencere_m,
                   double max_fren_ivme_ms2) {
  if (isik != beklenen) {
    return false;
  }
  // Mesafe bilinmiyorsa (eski /algi/isik uyumlulugu) hemen dur.
  if (!std::isfinite(mesafe_m) || mesafe_m < 0.0) {
    return true;
  }
  if (isik == "sari" && sariIkilemGecilmeliMi(mesafe_m, hiz_ms, max_fren_ivme_ms2)) {
    return false;
  }
  if (mesafe_m <= hedef_mesafe_m) {
    return true;
  }
  const double v = std::abs(hiz_ms);
  if (mesafe_m <= dur_pencere_m && std::isfinite(v) && v < 0.25) {
    return true;
  }
  if (max_fren_ivme_ms2 > 0.0 && std::isfinite(v)) {
    const double d_fren_max = (v * v) / (2.0 * max_fren_ivme_ms2);
    if ((mesafe_m - hedef_mesafe_m) <= d_fren_max) {
      return true;
    }
  }
  return false;
}

double dinamikEngelDurmaEsigiM(double hiz_ms, double fren_ivme_ms2, double pay_m) {
  if (!std::isfinite(hiz_ms) || !std::isfinite(fren_ivme_ms2) ||
      fren_ivme_ms2 <= 0.0 || !std::isfinite(pay_m)) {
    return pay_m;
  }
  const double v = std::abs(hiz_ms);
  return (v * v) / (2.0 * fren_ivme_ms2) + pay_m;
}

double dinamikEngelGuvenliHiz(double mesafe_m, double pay_m, double konfor_ivme_ms2) {
  if (!std::isfinite(mesafe_m) || !std::isfinite(pay_m) ||
      !std::isfinite(konfor_ivme_ms2) || konfor_ivme_ms2 <= 0.0) {
    return sonsuzMesafe();
  }
  const double d_kalan = std::max(0.0, mesafe_m - pay_m);
  return std::sqrt(2.0 * konfor_ivme_ms2 * d_kalan);
}

YesilKalkisOlcer::Durum YesilKalkisOlcer::guncelle(double sim_zaman_s,
                                                   const std::string& aktif_isik,
                                                   const std::string& komut_mod,
                                                   double komut_hiz,
                                                   const std::string& komut_neden,
                                                   double arac_hiz_ms) {
  Durum d;
  if ((onceki_isik_ == "kirmizi" || onceki_isik_ == "sari") &&
      (komut_neden == "kirmizi_isik" || komut_neden == "sari_isik" || std::abs(arac_hiz_ms) < 0.3)) {
    isikte_durdu_ = true;
  }

  if (isikte_durdu_ && aktif_isik == "yesil" && onceki_isik_ != "yesil") {
    olculuyor_ = true;
    yesil_donus_s_ = sim_zaman_s;
    komut_gecikme_s_ = -1.0;
  }

  if (olculuyor_) {
    if (sim_zaman_s < yesil_donus_s_) {
      yesil_donus_s_ = sim_zaman_s;
    }
    if (komut_gecikme_s_ < 0.0 && komut_mod != "dur" && komut_hiz > 0.0) {
      komut_gecikme_s_ = sim_zaman_s - yesil_donus_s_;
    }
    if (aktif_isik == "kirmizi" || aktif_isik == "sari") {
      olculuyor_ = false;
    } else if (std::abs(arac_hiz_ms) >= 0.2) {
      son_komut_gecikme_s_ = (komut_gecikme_s_ >= 0.0) ? komut_gecikme_s_ : (sim_zaman_s - yesil_donus_s_);
      son_kalkis_s_ = sim_zaman_s - yesil_donus_s_;
      olculuyor_ = false;
      isikte_durdu_ = false;
      d.olcum_tamam = true;
    }
  }

  onceki_isik_ = aktif_isik;
  d.son_komut_gecikme_s = son_komut_gecikme_s_;
  d.son_kalkis_s = son_kalkis_s_;
  return d;
}

}  // namespace mergen_davranis
