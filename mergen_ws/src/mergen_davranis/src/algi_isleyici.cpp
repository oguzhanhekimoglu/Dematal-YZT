#include "mergen_davranis/algi_isleyici.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>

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

bool dinamikEngelSinifiMi(const std::string& cid) {
  return cid == "yaya" || cid == "arac";
}

}  // namespace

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

    if (dinamikEngelSinifiMi(cid)) {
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
