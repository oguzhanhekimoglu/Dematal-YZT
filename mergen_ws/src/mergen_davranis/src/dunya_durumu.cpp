#include "mergen_davranis/dunya_durumu.hpp"

#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <sstream>

#include "mergen_davranis/basit_json.hpp"
#include "mergen_davranis/plan_takibi.hpp"

namespace mergen_davranis {

namespace {

std::string kucukHarf(std::string s) {
  std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) {
    return static_cast<char>(std::tolower(c));
  });
  return s;
}

double mesafe2D(double x1, double y1, double x2, double y2) {
  return std::hypot(x1 - x2, y1 - y2);
}

}  // namespace

DunyaDurumu::DunyaDurumu(rclcpp::Node* dugum, const Ayarlar& ayarlar)
    : dugum_(dugum),
      ayarlar_(ayarlar),
      lok_takibi_(LokalizasyonTakibi::Ayarlar{ayarlar_.baslangic_bekleme_s, ayarlar_.gps_kullan}),
      hedef_takibi_(HedefTakibi::Ayarlar{ayarlar_.yaklasma_m, ayarlar_.gecme_payi_m,
                                         ayarlar_.gecis_yanal_sinir_m, ayarlar_.kacirma_ileri_esigi_m}),
      gorev_turleri_haritasi_(gorevTurleriAyristir(ayarlar_.gorev_turleri)),
      varsayilan_gorev_turu_(gorevTuruNormallestir(ayarlar_.varsayilan_gorev_turu, "yolcu")) {
  const OnUcAyari on_uc = onUcParametreAyristir(ayarlar_.on_uc_ofset_m, ayarlar_.varsayilan_on_uc_ofset_m);
  on_uc_otomatik_ = on_uc.otomatik;
  aktif_on_uc_m_ = on_uc.varsayilan_m;
  aktif_arac_genislik_m_ = ayarlar_.arac_genislik_m;
  if (!on_uc.gecerli) {
    RCLCPP_WARN(dugum_->get_logger(),
                "Gecersiz on_uc_ofset_m parametresi (%s); varsayilan %.3f m kullaniliyor",
                ayarlar_.on_uc_ofset_m.c_str(), aktif_on_uc_m_);
  }

  if (!ayarlar_.geojson_yolu.empty()) {
    geojsonYukle(ayarlar_.geojson_yolu);
  }

  auto goals_qos = rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable();

  sub_odom_global_ = dugum_->create_subscription<nav_msgs::msg::Odometry>(
      "/odometry/global", 10,
      [this](const nav_msgs::msg::Odometry::SharedPtr msg) { onOdomGlobal(msg); });

  sub_odom_local_ = dugum_->create_subscription<nav_msgs::msg::Odometry>(
      "/odometry/local", 10,
      [this](const nav_msgs::msg::Odometry::SharedPtr msg) { onOdomLocal(msg); });

  sub_odom_gps_ = dugum_->create_subscription<nav_msgs::msg::Odometry>(
      "/odometry/gps", 10,
      [this](const nav_msgs::msg::Odometry::SharedPtr msg) { onOdomGps(msg); });

  sub_goals_ = dugum_->create_subscription<geometry_msgs::msg::PoseArray>(
      "/goals", goals_qos,
      [this](const geometry_msgs::msg::PoseArray::SharedPtr msg) { onGoals(msg); });

  sub_plan_ = dugum_->create_subscription<nav_msgs::msg::Path>(
      "/plan", goals_qos,
      [this](const nav_msgs::msg::Path::SharedPtr msg) { onPlan(msg); });

  sub_yerel_plan_ = dugum_->create_subscription<nav_msgs::msg::Path>(
      "/plan_yerel", goals_qos,
      [this](const nav_msgs::msg::Path::SharedPtr msg) { onYerelPlan(msg); });

  sub_yerel_durum_ = dugum_->create_subscription<std_msgs::msg::String>(
      "/planlama/yerel_durum", 10,
      [this](const std_msgs::msg::String::SharedPtr msg) { onYerelDurum(msg); });

  const std::string algi_onek = (kucukHarf(ayarlar_.algi_kaynagi) == "gt") ? "/algi/gt" : "/algi";
  sub_isiklar_ = dugum_->create_subscription<vision_msgs::msg::Detection3DArray>(
      algi_onek + "/isiklar", 10,
      [this](const vision_msgs::msg::Detection3DArray::SharedPtr msg) { onIsiklar(msg); });

  sub_levhalar_ = dugum_->create_subscription<vision_msgs::msg::Detection3DArray>(
      algi_onek + "/levhalar", 10,
      [this](const vision_msgs::msg::Detection3DArray::SharedPtr msg) { onLevhalar(msg); });

  sub_engeller_ = dugum_->create_subscription<vision_msgs::msg::Detection3DArray>(
      algi_onek + "/engeller", 10,
      [this](const vision_msgs::msg::Detection3DArray::SharedPtr msg) { onEngeller(msg); });

  sub_levha_ = dugum_->create_subscription<std_msgs::msg::String>(
      "/algi/levha", 10,
      [this](const std_msgs::msg::String::SharedPtr msg) { onLevha(msg); });

  sub_levha_mesafe_ = dugum_->create_subscription<std_msgs::msg::Float32>(
      "/algi/levha_mesafe", 10,
      [this](const std_msgs::msg::Float32::SharedPtr msg) { onLevhaMesafe(msg); });

  sub_isik_ = dugum_->create_subscription<std_msgs::msg::String>(
      "/algi/isik", 10,
      [this](const std_msgs::msg::String::SharedPtr msg) { onIsik(msg); });

  sub_engel_mesafe_ = dugum_->create_subscription<std_msgs::msg::Float32>(
      "/algi/engel_mesafe", 10,
      [this](const std_msgs::msg::Float32::SharedPtr msg) { onEngelMesafe(msg); });

  sub_yaya_ = dugum_->create_subscription<std_msgs::msg::Bool>(
      "/algi/yaya", 10,
      [this](const std_msgs::msg::Bool::SharedPtr msg) { onYaya(msg); });

  sub_surus_durum_ = dugum_->create_subscription<std_msgs::msg::String>(
      "/demetal/surus_durum", 10,
      [this](const std_msgs::msg::String::SharedPtr msg) { onSurusDurum(msg); });

  sub_arac_olculeri_ = dugum_->create_subscription<std_msgs::msg::String>(
      "/demetal/arac_olculeri", goals_qos,
      [this](const std_msgs::msg::String::SharedPtr msg) { onAracOlculeri(msg); });

  sub_park_alani_ = dugum_->create_subscription<std_msgs::msg::String>(
      "/planlama/park_alani", goals_qos,
      [this](const std_msgs::msg::String::SharedPtr msg) { onParkAlani(msg); });

  pub_yasak_ = dugum_->create_publisher<std_msgs::msg::String>("/planlama/yasak", 10);
  pub_park_plani_ = dugum_->create_publisher<std_msgs::msg::String>("/planlama/park_plani", 10);
  cli_yeniden_planla_ = dugum_->create_client<std_srvs::srv::Trigger>("/planlama/yeniden_planla");
}

void DunyaDurumu::geojsonYukle(const std::string& yol) {
  std::ifstream f(yol);
  if (!f.is_open()) {
    RCLCPP_WARN(dugum_->get_logger(), "GEOJSON acilamadi: %s", yol.c_str());
    return;
  }
  std::ostringstream ss;
  ss << f.rdbuf();
  JsonDeger kok;
  std::string hata;
  if (!jsonAyristir(ss.str(), kok, hata) || !kok.nesneMi()) {
    RCLCPP_WARN(dugum_->get_logger(), "GEOJSON ayristirilamadi (%s): %s",
                yol.c_str(), hata.c_str());
    return;
  }
  const JsonDeger* feats = kok.alan("features");
  if (!feats || !feats->diziMi()) {
    RCLCPP_WARN(dugum_->get_logger(), "GEOJSON features dizisi yok: %s", yol.c_str());
    return;
  }

  std::lock_guard<std::mutex> kilit(mutex_);
  ham_noktalar_.clear();
  for (size_t i = 0; i < feats->dizi.size(); ++i) {
    const JsonDeger* feat = &feats->dizi[i];
    const JsonDeger* geom = feat->alan("geometry");
    if (!geom || geom->metinAl("type") != "Point") {
      continue;
    }
    const JsonDeger* props = feat->alan("properties");
    std::string ad = props ? props->metinAl("name", "hedef_" + std::to_string(i + 1))
                           : ("hedef_" + std::to_string(i + 1));
    std::string aciklama = props ? props->metinAl("description", "") : "";
    GorevBilgisi nokta;
    nokta.ad = ad;
    nokta.tur = noktaTuruBelirle(ad, aciklama, gorev_turleri_haritasi_,
                                 varsayilan_gorev_turu_, ayarlar_.tum_gorevler_gecis);
    nokta.konum_hazir = false;
    ham_noktalar_.push_back(std::move(nokta));
  }

  hedefleriYenidenDuzenleLocked();
  RCLCPP_INFO(dugum_->get_logger(),
              "GEOJSON yuklendi: %zu nokta (%zu gorev, park_var=%s)",
              ham_noktalar_.size(), gorev_listesi_.size(), park_var_ ? "evet" : "hayir");
}

void DunyaDurumu::hedefleriYenidenDuzenleLocked() {
  gorev_listesi_.clear();
  park_noktasi_ = GorevBilgisi{};
  park_var_ = false;

  for (const auto& n : ham_noktalar_) {
    if (n.tur == "yolcu" || n.tur == "durak" || n.tur == "gecis") {
      gorev_listesi_.push_back(n);
    } else if (n.tur == "park_giris") {
      park_noktasi_ = n;
      park_var_ = true;
    } else if (n.tur == "park_alani" && !park_var_) {
      park_noktasi_ = n;
      park_var_ = true;
    }
  }
}

DunyaDurumu::OdometriKaydi DunyaDurumu::odometriCoz(
    const nav_msgs::msg::Odometry& msg, double sim_zaman_s) {
  OdometriKaydi kayit;
  kayit.alindi = true;
  kayit.son_zaman_s = sim_zaman_s;
  kayit.x = msg.pose.pose.position.x;
  kayit.y = msg.pose.pose.position.y;

  tf2::Quaternion q;
  tf2::fromMsg(msg.pose.pose.orientation, q);
  double r = 0.0;
  double p = 0.0;
  double yaw = 0.0;
  tf2::Matrix3x3(q).getRPY(r, p, yaw);
  kayit.yaw = yaw;
  kayit.hiz_x = msg.twist.twist.linear.x;

  // 6x6 kovaryans matrisinden x (0), y (7), yaw (35) varyanslari
  kayit.varyans_xy = std::max(msg.pose.covariance[0], msg.pose.covariance[7]);
  kayit.varyans_yaw = msg.pose.covariance[35];
  return kayit;
}

void DunyaDurumu::onOdomGlobal(const nav_msgs::msg::Odometry::SharedPtr msg) {
  double t = dugum_->now().seconds();
  std::lock_guard<std::mutex> kilit(mutex_);
  odom_global_ = odometriCoz(*msg, t);
}

void DunyaDurumu::onOdomLocal(const nav_msgs::msg::Odometry::SharedPtr msg) {
  double t = dugum_->now().seconds();
  std::lock_guard<std::mutex> kilit(mutex_);
  odom_local_ = odometriCoz(*msg, t);
}

void DunyaDurumu::onOdomGps(const nav_msgs::msg::Odometry::SharedPtr /*msg*/) {
  std::lock_guard<std::mutex> kilit(mutex_);
  if (!lok_takibi_.datumKurulduMu()) {
    lok_takibi_.datumKuruldu();
    RCLCPP_INFO(dugum_->get_logger(), "/odometry/gps alindi -> GPS datumu kuruldu");
  }
}

void DunyaDurumu::onGoals(const geometry_msgs::msg::PoseArray::SharedPtr msg) {
  std::lock_guard<std::mutex> kilit(mutex_);
  goals_alindi_ = true;

  const auto& poses = msg->poses;
  if (ham_noktalar_.empty()) {
    for (size_t i = 0; i < poses.size(); ++i) {
      GorevBilgisi g;
      g.ad = "hedef_" + std::to_string(i + 1);
      g.tur = "gecis";
      g.x = poses[i].position.x;
      g.y = poses[i].position.y;
      g.konum_hazir = true;
      ham_noktalar_.push_back(std::move(g));
    }
  } else if (poses.size() == ham_noktalar_.size()) {
    for (size_t i = 0; i < poses.size(); ++i) {
      ham_noktalar_[i].x = poses[i].position.x;
      ham_noktalar_[i].y = poses[i].position.y;
      ham_noktalar_[i].konum_hazir = true;
    }
  } else {
    // Bazi boru hatlari datum/start noktalarini /goals disinda birakabilir: sayim eslesirse esle.
    std::vector<size_t> hedefler_idx;
    for (size_t i = 0; i < ham_noktalar_.size(); ++i) {
      if (ham_noktalar_[i].tur != "datum" && ham_noktalar_[i].tur != "start") {
        hedefler_idx.push_back(i);
      }
    }
    if (poses.size() == hedefler_idx.size()) {
      for (size_t k = 0; k < poses.size(); ++k) {
        auto& g = ham_noktalar_[hedefler_idx[k]];
        g.x = poses[k].position.x;
        g.y = poses[k].position.y;
        g.konum_hazir = true;
      }
    } else {
      RCLCPP_WARN(dugum_->get_logger(),
                  "/goals boyutu (%zu) GEOJSON nokta sayisi (%zu) ile uyusmuyor; /goals baz aliniyor.",
                  poses.size(), ham_noktalar_.size());
      ham_noktalar_.clear();
      for (size_t i = 0; i < poses.size(); ++i) {
        GorevBilgisi g;
        g.ad = "hedef_" + std::to_string(i + 1);
        g.tur = "gecis";
        g.x = poses[i].position.x;
        g.y = poses[i].position.y;
        g.konum_hazir = true;
        ham_noktalar_.push_back(std::move(g));
      }
    }
  }

  hedefleriYenidenDuzenleLocked();
  hedef_takibi_.sifirla();
  RCLCPP_INFO(dugum_->get_logger(),
              "/goals alindi (%zu poz): %zu gorev hazir (park=%s)",
              poses.size(), gorev_listesi_.size(), park_var_ ? "evet" : "hayir");
}

void DunyaDurumu::onPlan(const nav_msgs::msg::Path::SharedPtr msg) {
  std::vector<PlanNoktasi> noktalar;
  noktalar.reserve(msg->poses.size());
  for (const auto& ps : msg->poses) {
    PlanNoktasi pn;
    pn.x = ps.pose.position.x;
    pn.y = ps.pose.position.y;
    const auto& qmsg = ps.pose.orientation;
    const bool birim_q =
        std::abs(qmsg.x) < 1e-4 && std::abs(qmsg.y) < 1e-4 &&
        std::abs(qmsg.z) < 1e-4 && std::abs(qmsg.w - 1.0) < 1e-4;
    if (!birim_q) {
      tf2::Quaternion q;
      tf2::fromMsg(qmsg, q);
      double r = 0.0;
      double p = 0.0;
      double yaw = 0.0;
      tf2::Matrix3x3(q).getRPY(r, p, yaw);
      pn.yaw = yaw;
      pn.yaw_var = true;
    }
    noktalar.push_back(pn);
  }

  const double t = dugum_->now().seconds();
  std::lock_guard<std::mutex> kilit(mutex_);
  plan_noktalari_ = std::move(noktalar);
  plan_hazir_ = !plan_noktalari_.empty();
  plan_surum_ += 1;
  plan_zamani_s_ = t;
  RCLCPP_INFO(dugum_->get_logger(),
              "/plan alindi (surum=%d, %zu nokta)",
              plan_surum_, plan_noktalari_.size());
}

void DunyaDurumu::onYerelPlan(const nav_msgs::msg::Path::SharedPtr msg) {
  std::vector<PlanNoktasi> noktalar;
  noktalar.reserve(msg->poses.size());
  for (const auto& ps : msg->poses) {
    PlanNoktasi pn;
    pn.x = ps.pose.position.x;
    pn.y = ps.pose.position.y;
    const auto& qmsg = ps.pose.orientation;
    const bool birim_q =
        std::abs(qmsg.x) < 1e-4 && std::abs(qmsg.y) < 1e-4 &&
        std::abs(qmsg.z) < 1e-4 && std::abs(qmsg.w - 1.0) < 1e-4;
    if (!birim_q) {
      tf2::Quaternion q;
      tf2::fromMsg(qmsg, q);
      double r = 0.0, p = 0.0, yaw = 0.0;
      tf2::Matrix3x3(q).getRPY(r, p, yaw);
      pn.yaw = yaw;
      pn.yaw_var = true;
    }
    noktalar.push_back(pn);
  }
  const double t = dugum_->now().seconds();
  std::lock_guard<std::mutex> kilit(mutex_);
  yerel_plan_noktalari_ = std::move(noktalar);
  yerel_plan_hazir_ = !yerel_plan_noktalari_.empty();
  yerel_plan_zamani_s_ = t;
}

void DunyaDurumu::onYerelDurum(const std_msgs::msg::String::SharedPtr msg) {
  const double t = dugum_->now().seconds();
  JsonDeger kok;
  std::string hata;
  if (!jsonAyristir(msg->data, kok, hata) || !kok.nesneMi()) {
    return;
  }
  std::lock_guard<std::mutex> kilit(mutex_);
  yerel_durum_alindi_ = true;
  yerel_durum_zamani_s_ = t;
  yerel_durum_ = kucukHarf(kok.metinAl("durum", "serbest"));
  if (yerel_durum_.empty()) yerel_durum_ = "serbest";
  yerel_taraf_ = kucukHarf(kok.metinAl("taraf", "yok"));
  if (yerel_taraf_.empty()) yerel_taraf_ = "yok";
  yerel_kaydirma_m_ = kok.sayiAl("kaydirma_m", 0.0);
  const JsonDeger* es = kok.alan("engel_s_m");
  yerel_engel_s_m_ = (es && es->sayiMi() && std::isfinite(es->sayi)) ? es->sayi : sonsuzMesafe();
}

void DunyaDurumu::onIsiklar(const vision_msgs::msg::Detection3DArray::SharedPtr msg) {
  if (mesajDamgaSaniye(msg->header) < 0.0) {
    RCLCPP_WARN_THROTTLE(dugum_->get_logger(), *dugum_->get_clock(), 5000,
                         "isiklar Detection3DArray header.stamp bos (0); yok sayiliyor");
    return;
  }
  std::lock_guard<std::mutex> kilit(mutex_);
  son_isiklar_msg_ = msg;
}

void DunyaDurumu::onLevhalar(const vision_msgs::msg::Detection3DArray::SharedPtr msg) {
  if (mesajDamgaSaniye(msg->header) < 0.0) {
    RCLCPP_WARN_THROTTLE(dugum_->get_logger(), *dugum_->get_clock(), 5000,
                         "levhalar Detection3DArray header.stamp bos (0); yok sayiliyor");
    return;
  }
  std::lock_guard<std::mutex> kilit(mutex_);
  son_levhalar_msg_ = msg;
}

void DunyaDurumu::onEngeller(const vision_msgs::msg::Detection3DArray::SharedPtr msg) {
  if (mesajDamgaSaniye(msg->header) < 0.0) {
    RCLCPP_WARN_THROTTLE(dugum_->get_logger(), *dugum_->get_clock(), 5000,
                         "engeller Detection3DArray header.stamp bos (0); yok sayiliyor");
    return;
  }
  std::lock_guard<std::mutex> kilit(mutex_);
  son_engeller_msg_ = msg;
}

void DunyaDurumu::onLevha(const std_msgs::msg::String::SharedPtr msg) {
  double t = dugum_->now().seconds();
  std::lock_guard<std::mutex> kilit(mutex_);
  levha_alindi_ = true;
  levha_zamani_s_ = t;
  levha_ = kucukHarf(msg->data);
  if (levha_.empty()) levha_ = "yok";
}

void DunyaDurumu::onLevhaMesafe(const std_msgs::msg::Float32::SharedPtr msg) {
  double t = dugum_->now().seconds();
  std::lock_guard<std::mutex> kilit(mutex_);
  levha_mesafe_alindi_ = true;
  levha_mesafe_zamani_s_ = t;
  levha_mesafe_m_ = std::isfinite(msg->data) ? static_cast<double>(msg->data) : sonsuzMesafe();
}

void DunyaDurumu::onIsik(const std_msgs::msg::String::SharedPtr msg) {
  double t = dugum_->now().seconds();
  std::lock_guard<std::mutex> kilit(mutex_);
  isik_alindi_ = true;
  isik_zamani_s_ = t;
  isik_ = kucukHarf(msg->data);
  if (isik_.empty()) isik_ = "yok";
}

void DunyaDurumu::onEngelMesafe(const std_msgs::msg::Float32::SharedPtr msg) {
  double t = dugum_->now().seconds();
  std::lock_guard<std::mutex> kilit(mutex_);
  engel_alindi_ = true;
  engel_zamani_s_ = t;
  engel_mesafe_m_ = std::isfinite(msg->data) ? static_cast<double>(msg->data) : sonsuzMesafe();
}

void DunyaDurumu::onYaya(const std_msgs::msg::Bool::SharedPtr msg) {
  double t = dugum_->now().seconds();
  std::lock_guard<std::mutex> kilit(mutex_);
  yaya_alindi_ = true;
  yaya_zamani_s_ = t;
  yaya_var_ = msg->data;
}

void DunyaDurumu::onSurusDurum(const std_msgs::msg::String::SharedPtr msg) {
  double t = dugum_->now().seconds();
  JsonDeger kok;
  std::string hata;
  if (!jsonAyristir(msg->data, kok, hata) || !kok.nesneMi()) {
    return;
  }
  std::lock_guard<std::mutex> kilit(mutex_);
  kopru_durum_alindi_ = true;
  kopru_durum_zamani_s_ = t;
  kopru_hiz_ms_ = kok.sayiAl("hiz", kopru_hiz_ms_);
  kopru_mod_ = kok.metinAl("mod", kopru_mod_);
}

void DunyaDurumu::onAracOlculeri(const std_msgs::msg::String::SharedPtr msg) {
  AracOlculeriBilgisi olculer;
  if (!aracOlculeriAyristir(msg->data, olculer)) {
    RCLCPP_WARN(dugum_->get_logger(),
                "/demetal/arac_olculeri ayrıştırılamadı: %s",
                msg->data.c_str());
    return;
  }
  std::lock_guard<std::mutex> kilit(mutex_);
  arac_olculeri_alindi_ = true;
  arac_olculeri_on_uc_m_ = olculer.on_uc_m;
  aktif_dingil_m_ = olculer.dingil_m;
  aktif_arac_uzunluk_m_ = olculer.uzunluk_m;
  aktif_arac_genislik_m_ = olculer.genislik_m;
  aktif_iz_m_ = olculer.iz_m;
  if (on_uc_otomatik_) {
    aktif_on_uc_m_ = olculer.on_uc_m;
    RCLCPP_INFO(dugum_->get_logger(),
                "/demetal/arac_olculeri alindi: on_uc=%.3f m, dingil=%.3f m, iz=%.3f m",
                aktif_on_uc_m_, aktif_dingil_m_, aktif_iz_m_);
  }
}

void DunyaDurumu::onParkAlani(const std_msgs::msg::String::SharedPtr msg) {
  auto yerler = parkAlaniJsonAyristir(msg->data);
  if (yerler.empty()) {
    RCLCPP_WARN(dugum_->get_logger(), "/planlama/park_alani bos veya gecersiz");
    return;
  }
  std::lock_guard<std::mutex> kilit(mutex_);
  park_yerleri_ = std::move(yerler);
  park_yerleri_hazir_ = true;
  RCLCPP_INFO(dugum_->get_logger(),
              "/planlama/park_alani alindi (%zu yer, map cercevesi)",
              park_yerleri_.size());
}

void DunyaDurumu::karaTahtayaGeriCagrilariYaz(const BT::Blackboard::Ptr& kara_tahta) {
  if (!kara_tahta) return;
  YenidenPlanIstekCb yp_cb = [this](double sim_zaman_s) {
    return this->yenidenPlanIstegiGonder(sim_zaman_s);
  };
  YasakYayinlaCb yasak_cb = [this](const std::string& tur, double x, double y) {
    this->yasakYayinla(tur, x, y);
  };
  ParkPlaniIstekCb park_cb = [this](int yer_id) {
    this->parkPlaniIste(yer_id);
  };
  kara_tahta->set(anahtar::YENIDEN_PLAN_ISTEK_CB, yp_cb);
  kara_tahta->set(anahtar::YASAK_YAYINLA_CB, yasak_cb);
  kara_tahta->set(anahtar::PARK_PLANI_ISTEK_CB, park_cb);
}

bool DunyaDurumu::yenidenPlanIstegiGonder(double sim_zaman_s) {
  std::lock_guard<std::mutex> kilit(mutex_);
  if (yeniden_plan_istek_devam_ediyor_) {
    return false;
  }
  if (!cli_yeniden_planla_ || !cli_yeniden_planla_->service_is_ready()) {
    RCLCPP_WARN(dugum_->get_logger(),
                "/planlama/yeniden_planla servisi hazir degil; istek atlandi");
    son_yeniden_plan_zaman_s_ = sim_zaman_s;
    son_yeniden_plan_basarili_ = false;
    son_yeniden_plan_mesaj_ = "servis_hazir_degil";
    return false;
  }

  auto req = std::make_shared<std_srvs::srv::Trigger::Request>();
  yeniden_plan_istek_devam_ediyor_ = true;
  cli_yeniden_planla_->async_send_request(
      req,
      [this, sim_zaman_s](rclcpp::Client<std_srvs::srv::Trigger>::SharedFuture fut) {
        bool basarili = false;
        std::string mesaj;
        try {
          auto resp = fut.get();
          basarili = resp->success;
          mesaj = resp->message;
        } catch (const std::exception& e) {
          basarili = false;
          mesaj = e.what();
        }
        {
          std::lock_guard<std::mutex> lk(mutex_);
          yeniden_plan_istek_devam_ediyor_ = false;
          double t_now = dugum_->now().seconds();
          son_yeniden_plan_zaman_s_ = (t_now > 0.0) ? t_now : sim_zaman_s;
          son_yeniden_plan_basarili_ = basarili;
          son_yeniden_plan_mesaj_ = mesaj;
        }
        if (basarili) {
          RCLCPP_INFO(dugum_->get_logger(),
                      "Yeniden planlama basarili: %s", mesaj.c_str());
        } else {
          RCLCPP_WARN(dugum_->get_logger(),
                      "Yeniden planlama basarisiz: %s", mesaj.c_str());
        }
      });
  RCLCPP_INFO(dugum_->get_logger(),
              "Yeniden planlama istegi gonderildi (/planlama/yeniden_planla)");
  return true;
}

void DunyaDurumu::yasakYayinla(const std::string& tur, double x, double y) {
  if (!pub_yasak_) return;
  std::ostringstream oss;
  oss << std::fixed << std::setprecision(3)
      << "{\"tur\":\"" << jsonMetinKacis(tur)
      << "\",\"x\":" << x << ",\"y\":" << y << "}";
  std_msgs::msg::String msg;
  msg.data = oss.str();
  pub_yasak_->publish(msg);
  RCLCPP_INFO(dugum_->get_logger(),
              "/planlama/yasak yayinlandi: %s", msg.data.c_str());
}

void DunyaDurumu::parkPlaniIste(int yer_id) {
  if (!pub_park_plani_) return;
  std::ostringstream oss;
  oss << "{\"yer_id\":" << yer_id << "}";
  std_msgs::msg::String msg;
  msg.data = oss.str();
  pub_park_plani_->publish(msg);
  RCLCPP_INFO(dugum_->get_logger(),
              "/planlama/park_plani istendi: yer_id=%d", yer_id);
}

bool DunyaDurumu::tazeMi(bool alindi, double son_zaman_s,
                         double zaman_asimi_s, double sim_zaman_s) const {
  if (!alindi || son_zaman_s < 0.0) return false;
  double fark = sim_zaman_s - son_zaman_s;
  // Kucuk saat sapmasi (-0.05 s) tolere edilir; saat geri sarilirsa suresi dolmus sayilir.
  return fark >= -0.05 && fark <= zaman_asimi_s;
}

void DunyaDurumu::karaTahtayiGuncelle(const BT::Blackboard::Ptr& kara_tahta, double sim_zaman_s) {
  std::lock_guard<std::mutex> kilit(mutex_);

  kara_tahta->set(anahtar::ZAMAN_S, sim_zaman_s);
  kara_tahta->set(anahtar::SURUS_MODU_ISTENEN, ayarlar_.surus_modu);
  // Her tick basinda hiz siniri sifirlanir; aktif levha varsa HizSinirla yeniden yazar.
  kara_tahta->set(anahtar::HIZ_SINIRI_MS, sonsuzMesafe());

  // 1) Lokalizasyon asamasi ve konum kaynagi:
  //    - bekleme / yon_arama -> /odometry/local (datum yokken global varyansi buyur)
  //    - hazir -> /odometry/global (yoksa /odometry/local; gps_kullan=false ise yalniz yerel)
  bool global_taze = tazeMi(odom_global_.alindi, odom_global_.son_zaman_s,
                            ayarlar_.konum_zaman_asimi_s, sim_zaman_s);
  bool local_taze = tazeMi(odom_local_.alindi, odom_local_.son_zaman_s,
                           ayarlar_.konum_zaman_asimi_s, sim_zaman_s);
  bool kopru_taze = tazeMi(kopru_durum_alindi_, kopru_durum_zamani_s_,
                           ayarlar_.algi_zaman_asimi_s * 2.0, sim_zaman_s);

  auto lok = lok_takibi_.guncelle(sim_zaman_s, global_taze, odom_global_,
                                  local_taze, odom_local_, kopru_taze, kopru_hiz_ms_);
  if (lok.lok_asama != son_lok_asama_) {
    RCLCPP_INFO(dugum_->get_logger(),
                "Lokalizasyon asamasi: %s -> %s (kaynak=%s, durma=%.1f s)",
                son_lok_asama_.empty() ? "yok" : son_lok_asama_.c_str(),
                lok.lok_asama.c_str(), lok.konum_kaynak.c_str(),
                lok_takibi_.durarakGecenSure());
    son_lok_asama_ = lok.lok_asama;
  }

  const bool konum_taze = lok.konum_taze;
  const std::string& konum_kaynak = lok.konum_kaynak;
  const OdometriKaydi& aktif_odom = lok.aktif_odom;
  if (ilk_kara_tahta_s_ < 0.0 || sim_zaman_s < ilk_kara_tahta_s_) {
    ilk_kara_tahta_s_ = sim_zaman_s;
  }
  if (on_uc_otomatik_ && !arac_olculeri_alindi_ && !on_uc_uyarisi_yazildi_ &&
      ((sim_zaman_s - ilk_kara_tahta_s_) >= 2.0 || lok.lok_asama == "hazir")) {
    on_uc_uyarisi_yazildi_ = true;
    RCLCPP_WARN(dugum_->get_logger(),
                "/demetal/arac_olculeri gelmedi; varsayilan on_uc_ofset_m=%.3f m kullaniliyor",
                aktif_on_uc_m_);
  }
  double on_x = aktif_odom.x + aktif_on_uc_m_ * std::cos(aktif_odom.yaw);
  double on_y = aktif_odom.y + aktif_on_uc_m_ * std::sin(aktif_odom.yaw);

  kara_tahta->set(anahtar::LOK_ASAMA, lok.lok_asama);
  kara_tahta->set(anahtar::KONUM_TAZE, konum_taze);
  kara_tahta->set(anahtar::KONUM_KAYNAK, konum_kaynak);
  kara_tahta->set(anahtar::KONUM_VARYANS_XY, aktif_odom.varyans_xy);
  kara_tahta->set(anahtar::KONUM_VARYANS_YAW, aktif_odom.varyans_yaw);
  kara_tahta->set(anahtar::ARAC_X, aktif_odom.x);
  kara_tahta->set(anahtar::ARAC_Y, aktif_odom.y);
  kara_tahta->set(anahtar::ARAC_YAW, aktif_odom.yaw);
  kara_tahta->set(anahtar::ARAC_ON_X, on_x);
  kara_tahta->set(anahtar::ARAC_ON_Y, on_y);

  // Hiz: kopru tazeyse kopruden, degilse aktif odometriden
  double hiz = kopru_taze ? kopru_hiz_ms_ : aktif_odom.hiz_x;
  kara_tahta->set(anahtar::HIZ_MS, hiz);
  kara_tahta->set(anahtar::KOPRU_MOD, kopru_taze ? kopru_mod_ : std::string("yok"));

  // 2) Algi (vision_msgs oncelikli, zaman asimi kontrolu ile; eski basit topicler yedek)
  AlgiEsikAyarlari algi_ayar;
  algi_ayar.min_score = ayarlar_.algi_min_score;
  algi_ayar.isik_yanal_sinir_m = ayarlar_.algi_yanal_sinir_m;
  algi_ayar.levha_yanal_sinir_m = ayarlar_.levha_yanal_sinir_m;
  algi_ayar.engel_yanal_sinir_m = ayarlar_.algi_yanal_sinir_m;
  algi_ayar.zaman_asimi_s = ayarlar_.algi_zaman_asimi_s;

  bool levha_taze = tazeMi(levha_alindi_, levha_zamani_s_, ayarlar_.algi_zaman_asimi_s, sim_zaman_s);
  bool levha_m_taze = tazeMi(levha_mesafe_alindi_, levha_mesafe_zamani_s_,
                             ayarlar_.algi_zaman_asimi_s, sim_zaman_s);
  bool isik_taze = tazeMi(isik_alindi_, isik_zamani_s_, ayarlar_.algi_zaman_asimi_s, sim_zaman_s);
  bool engel_taze = tazeMi(engel_alindi_, engel_zamani_s_, ayarlar_.algi_zaman_asimi_s, sim_zaman_s);
  bool yaya_taze = tazeMi(yaya_alindi_, yaya_zamani_s_, ayarlar_.algi_zaman_asimi_s, sim_zaman_s);

  std::string aktif_levha = levha_taze ? levha_ : std::string("yok");
  double aktif_levha_mesafe = (levha_taze && levha_m_taze) ? levha_mesafe_m_ : sonsuzMesafe();
  if (son_levhalar_msg_) {
    const auto lv = levhaTespitiSec(*son_levhalar_msg_, aktif_on_uc_m_, algi_ayar, sim_zaman_s);
    if (lv.taze) {
      aktif_levha = lv.gecerli ? lv.levha : std::string("yok");
      aktif_levha_mesafe = lv.gecerli ? lv.mesafe_m : sonsuzMesafe();
    }
  }

  std::string aktif_isik = isik_taze ? isik_ : std::string("yok");
  double aktif_isik_mesafe = sonsuzMesafe();
  if (son_isiklar_msg_) {
    const auto is = isikTespitiSec(*son_isiklar_msg_, aktif_on_uc_m_, algi_ayar, sim_zaman_s);
    if (is.taze) {
      aktif_isik = is.gecerli ? is.isik : std::string("yok");
      aktif_isik_mesafe = is.gecerli ? is.mesafe_m : sonsuzMesafe();
    }
  }

  double aktif_engel_mesafe = engel_taze ? engel_mesafe_m_ : sonsuzMesafe();
  double aktif_statik_mesafe = aktif_engel_mesafe;
  double aktif_koridor_mesafe = engel_taze ? engel_mesafe_m_ : sonsuzMesafe();
  bool aktif_koridor_etkin = false;
  bool aktif_dinamik_var = false;
  std::string aktif_dinamik_tur = "yok";
  double aktif_dinamik_mesafe = sonsuzMesafe();
  bool aktif_yaya_var = yaya_taze ? yaya_var_ : false;

  const bool yerel_plan_taze =
      yerel_plan_hazir_ && tazeMi(true, yerel_plan_zamani_s_, ayarlar_.algi_zaman_asimi_s * 1.5, sim_zaman_s);
  const bool kuresel_daha_yeni =
      plan_hazir_ && (!yerel_plan_taze || plan_zamani_s_ > yerel_plan_zamani_s_ + 0.05);
  const std::vector<PlanNoktasi>& koridor_yolu =
      kuresel_daha_yeni ? plan_noktalari_ : yerel_plan_noktalari_;
  const double koridor_yari_m = aktif_arac_genislik_m_ * 0.5 + ayarlar_.yerel_koridor_pay_m;

  if (son_engeller_msg_) {
    const auto en = engelTespitiSec(*son_engeller_msg_, aktif_on_uc_m_, algi_ayar, sim_zaman_s);
    if (en.taze) {
      aktif_engel_mesafe = en.en_yakin_mesafe_m;
      aktif_statik_mesafe = en.statik_mesafe_m;
      aktif_dinamik_var = en.dinamik_var;
      aktif_dinamik_tur = en.dinamik_tur;
      aktif_dinamik_mesafe = en.dinamik_mesafe_m;
      aktif_yaya_var = false;
      aktif_koridor_etkin = true;
      aktif_koridor_mesafe = yerelKoridordaStatikEngelSec(
          *son_engeller_msg_, aktif_on_uc_m_, koridor_yolu,
          aktif_odom.x, aktif_odom.y, aktif_odom.yaw,
          koridor_yari_m, algi_ayar, sim_zaman_s);
    }
  }

  // Park yeri secimi / carpisma denetimi icin taze engelleri map cercevesinde kutu listesine cevir
  std::vector<EngelKutusu2D> engel_kutulari;
  if (son_engeller_msg_) {
    const double msg_t = mesajDamgaSaniye(son_engeller_msg_->header);
    const double yas = sim_zaman_s - msg_t;
    if (msg_t >= 0.0 && yas >= -0.05 && yas <= ayarlar_.algi_zaman_asimi_s) {
      const bool map_mi = (kucukHarf(son_engeller_msg_->header.frame_id) == "map");
      const double c_a = std::cos(aktif_odom.yaw);
      const double s_a = std::sin(aktif_odom.yaw);
      for (const auto& det : son_engeller_msg_->detections) {
        double en_iyi_sc = -1.0;
        const geometry_msgs::msg::Pose* en_iyi_poz = nullptr;
        for (const auto& res : det.results) {
          const double sc = res.hypothesis.score;
          if (!std::isfinite(sc) || sc < algi_ayar.min_score || res.hypothesis.class_id.empty()) {
            continue;
          }
          if (sc > en_iyi_sc) {
            en_iyi_sc = sc;
            en_iyi_poz = &res.pose.pose;
          }
        }
        if (!en_iyi_poz) continue;
        const auto* poz = en_iyi_poz;
        if (std::abs(poz->position.x) < 1e-6 && std::abs(poz->position.y) < 1e-6 &&
            std::abs(poz->position.z) < 1e-6) {
          poz = &det.bbox.center;
        }
        if (!std::isfinite(poz->position.x) || !std::isfinite(poz->position.y)) continue;
        tf2::Quaternion q_det;
        tf2::fromMsg(poz->orientation, q_det);
        double rr = 0.0, pp = 0.0, det_yaw = 0.0;
        tf2::Matrix3x3(q_det).getRPY(rr, pp, det_yaw);

        EngelKutusu2D ek;
        if (map_mi) {
          ek.x = poz->position.x;
          ek.y = poz->position.y;
          ek.yaw = det_yaw;
        } else {
          ek.x = aktif_odom.x + c_a * poz->position.x - s_a * poz->position.y;
          ek.y = aktif_odom.y + s_a * poz->position.x + c_a * poz->position.y;
          ek.yaw = aciSarRad(aktif_odom.yaw + det_yaw);
        }
        ek.sx = (det.bbox.size.x > 0.05) ? det.bbox.size.x : 0.8;
        ek.sy = (det.bbox.size.y > 0.05) ? det.bbox.size.y : 0.8;
        engel_kutulari.push_back(ek);
      }
    }
  }
  kara_tahta->set(anahtar::ENGEL_KUTULARI, engel_kutulari);
  kara_tahta->set(anahtar::ARAC_ON_UC_M, aktif_on_uc_m_);
  kara_tahta->set(anahtar::ARAC_DINGIL_M, aktif_dingil_m_);
  kara_tahta->set(anahtar::ARAC_UZUNLUK_M, aktif_arac_uzunluk_m_);
  kara_tahta->set(anahtar::ARAC_GENISLIK_M, aktif_arac_genislik_m_);
  kara_tahta->set(anahtar::ARAC_IZ_M, aktif_iz_m_);
  kara_tahta->set(anahtar::PARK_YERLERI, park_yerleri_);
  kara_tahta->set(anahtar::PARK_YERLERI_HAZIR, park_yerleri_hazir_);

  const bool yerel_durum_taze =
      tazeMi(yerel_durum_alindi_, yerel_durum_zamani_s_, ayarlar_.algi_zaman_asimi_s * 1.5, sim_zaman_s);
  kara_tahta->set(anahtar::YEREL_DURUM, yerel_durum_taze ? yerel_durum_ : std::string("serbest"));
  kara_tahta->set(anahtar::YEREL_TARAF, yerel_durum_taze ? yerel_taraf_ : std::string("yok"));
  kara_tahta->set(anahtar::YEREL_KAYDIRMA_M, yerel_durum_taze ? yerel_kaydirma_m_ : 0.0);
  kara_tahta->set(anahtar::YEREL_ENGEL_S_M, yerel_durum_taze ? yerel_engel_s_m_ : sonsuzMesafe());
  kara_tahta->set(anahtar::YEREL_PLAN_HAZIR, yerel_plan_taze);
  kara_tahta->set(anahtar::YEREL_PLAN_NOKTALARI, yerel_plan_noktalari_);

  kara_tahta->set(anahtar::LEVHA, aktif_levha);
  kara_tahta->set(anahtar::LEVHA_MESAFE_M, aktif_levha_mesafe);
  kara_tahta->set(anahtar::ISIK, aktif_isik);
  kara_tahta->set(anahtar::ISIK_MESAFE_M, aktif_isik_mesafe);
  kara_tahta->set(anahtar::ENGEL_MESAFE_M, aktif_engel_mesafe);
  kara_tahta->set(anahtar::STATIK_ENGEL_MESAFE_M, aktif_statik_mesafe);
  kara_tahta->set(anahtar::STATIK_KORIDOR_ETKIN, aktif_koridor_etkin);
  kara_tahta->set(anahtar::STATIK_KORIDOR_ENGEL_MESAFE_M, aktif_koridor_mesafe);
  kara_tahta->set(anahtar::DINAMIK_ENGEL_VAR, aktif_dinamik_var);
  kara_tahta->set(anahtar::DINAMIK_ENGEL_TUR, aktif_dinamik_tur);
  kara_tahta->set(anahtar::DINAMIK_ENGEL_MESAFE_M, aktif_dinamik_mesafe);
  kara_tahta->set(anahtar::YAYA_VAR, aktif_yaya_var);
  kara_tahta->set(anahtar::SON_YESIL_KALKIS_S, yesil_olcer_.sonKalkisS());

  // 3) Gorevler ve front_tip mesafeleri
  int gorev_idx = 0;
  kara_tahta->get(anahtar::GOREV_INDEKSI, gorev_idx);
  if (gorev_idx < 0) gorev_idx = 0;

  int toplam = static_cast<int>(gorev_listesi_.size());
  bool hedefler_hazir = goals_alindi_ && (toplam > 0 || park_var_);

  std::string mevcut_adi = "yok";
  std::string mevcut_turu = "yok";
  double mevcut_mesafe = -1.0;

  int takip_indeksi = -1;
  std::string takip_adi = "yok";
  double takip_x = 0.0;
  double takip_y = 0.0;
  bool takip_konum_hazir = false;

  if (hedefler_hazir && gorev_idx < toplam) {
    const auto& g = gorev_listesi_[static_cast<size_t>(gorev_idx)];
    mevcut_adi = g.ad;
    mevcut_turu = g.tur;
    takip_indeksi = gorev_idx;
    takip_adi = g.ad;
    takip_x = g.x;
    takip_y = g.y;
    takip_konum_hazir = g.konum_hazir;
    if (konum_taze && g.konum_hazir) {
      mevcut_mesafe = mesafe2D(on_x, on_y, g.x, g.y);
    }
  } else if (hedefler_hazir && park_var_) {
    takip_indeksi = toplam;
    takip_adi = park_noktasi_.ad;
    takip_x = park_noktasi_.x;
    takip_y = park_noktasi_.y;
    takip_konum_hazir = park_noktasi_.konum_hazir;
  }

  double park_mesafe = -1.0;
  if (hedefler_hazir && park_var_ && konum_taze && park_noktasi_.konum_hazir) {
    park_mesafe = mesafe2D(on_x, on_y, park_noktasi_.x, park_noktasi_.y);
  }

  const bool izlenebilir =
      (lok.lok_asama == "hazir") && hedefler_hazir && konum_taze && takip_konum_hazir;
  const bool kacirma_etkin = hedefler_hazir && (gorev_idx < toplam);
  auto iz = hedef_takibi_.guncelle(takip_indeksi, takip_adi, izlenebilir,
                                   on_x, on_y, aktif_odom.yaw, takip_x, takip_y, kacirma_etkin);

  std::vector<GorevBilgisi> tum_hedefler = gorev_listesi_;
  if (park_var_) tum_hedefler.push_back(park_noktasi_);

  kara_tahta->set(anahtar::HEDEFLER_HAZIR, hedefler_hazir);
  kara_tahta->set(anahtar::GOREV_INDEKSI, gorev_idx);
  kara_tahta->set(anahtar::TOPLAM_GOREV, toplam);
  kara_tahta->set(anahtar::MEVCUT_GOREV_ADI, mevcut_adi);
  kara_tahta->set(anahtar::MEVCUT_GOREV_TURU, mevcut_turu);
  kara_tahta->set(anahtar::MEVCUT_GOREV_MESAFE_M, mevcut_mesafe);
  kara_tahta->set(anahtar::PARK_VAR, park_var_);
  kara_tahta->set(anahtar::PARK_MESAFE_M, park_mesafe);
  kara_tahta->set(anahtar::GOREV_NOKTALARI, tum_hedefler);
  kara_tahta->set(anahtar::HEDEF_GECILDI, iz.gecildi);
  kara_tahta->set(anahtar::HEDEF_KACIRILDI, iz.kacirildi);
  kara_tahta->set(anahtar::HEDEF_EN_YAKIN_M, iz.en_yakin_m);
  kara_tahta->set(anahtar::HEDEF_ILERI_MESAFE_M, iz.ileri_mesafe_m);
  kara_tahta->set(anahtar::HEDEF_YANAL_MESAFE_M, iz.yanal_mesafe_m);
  kara_tahta->set(anahtar::YANAL_SINIR_M, ayarlar_.yanal_sinir_m);
  kara_tahta->set(anahtar::GECIS_YANAL_SINIR_M, ayarlar_.gecis_yanal_sinir_m);

  // 4) Plan ve yeniden planlama durumlari
  kara_tahta->set(anahtar::PLAN_HAZIR, plan_hazir_);
  kara_tahta->set(anahtar::PLAN_SURUM, plan_surum_);
  kara_tahta->set(anahtar::PLAN_NOKTALARI, plan_noktalari_);
  if (plan_hazir_ && konum_taze) {
    const auto sapma = planSapmaHesapla(plan_noktalari_, aktif_odom.x, aktif_odom.y, aktif_odom.yaw);
    kara_tahta->set(anahtar::PLAN_YANAL_MESAFE_M, sapma.gecerli ? sapma.yanal_mesafe_m : -1.0);
    kara_tahta->set(anahtar::PLAN_YON_FARK_DEG, sapma.gecerli ? sapma.yon_fark_deg : 0.0);
  } else {
    kara_tahta->set(anahtar::PLAN_YANAL_MESAFE_M, -1.0);
    kara_tahta->set(anahtar::PLAN_YON_FARK_DEG, 0.0);
  }
  kara_tahta->set(anahtar::YENIDEN_PLAN_BEKLEME_DEVAM, yeniden_plan_istek_devam_ediyor_);
  kara_tahta->set(anahtar::SON_YENIDEN_PLAN_ZAMAN_S, son_yeniden_plan_zaman_s_);
  kara_tahta->set(anahtar::SON_YENIDEN_PLAN_BASARILI, son_yeniden_plan_basarili_);
  kara_tahta->set(anahtar::SON_YENIDEN_PLAN_MESAJ, son_yeniden_plan_mesaj_);
}

void DunyaDurumu::yesilKalkisGuncelle(const BT::Blackboard::Ptr& kara_tahta, double sim_zaman_s) {
  if (!kara_tahta) return;
  std::string isik = "yok";
  std::string mod = "dur";
  double komut_hiz = 0.0;
  std::string neden;
  double hiz = 0.0;
  kara_tahta->get(anahtar::ISIK, isik);
  kara_tahta->get(anahtar::KOMUT_MOD, mod);
  kara_tahta->get(anahtar::KOMUT_HIZ, komut_hiz);
  kara_tahta->get(anahtar::KOMUT_NEDEN, neden);
  kara_tahta->get(anahtar::HIZ_MS, hiz);

  const auto durum = yesil_olcer_.guncelle(sim_zaman_s, isik, mod, komut_hiz, neden, hiz);
  kara_tahta->set(anahtar::SON_YESIL_KALKIS_S, durum.son_kalkis_s);
  if (durum.olcum_tamam) {
    if (durum.son_kalkis_s <= 5.0) {
      RCLCPP_INFO(dugum_->get_logger(),
                  "Yesil isikta kalkis suresi: komut=%.2f s | hareket=%.2f s (<= 5.0 s hedefi saglandi)",
                  durum.son_komut_gecikme_s, durum.son_kalkis_s);
    } else {
      RCLCPP_WARN(dugum_->get_logger(),
                  "Yesil isikta kalkis suresi YAVAS: komut=%.2f s | hareket=%.2f s (> 5.0 s)",
                  durum.son_komut_gecikme_s, durum.son_kalkis_s);
    }
  }
}

void DunyaDurumu::takilmaGunlugeYaz(const BT::Blackboard::Ptr& kara_tahta) {
  if (!kara_tahta) return;
  int sayac = 0;
  kara_tahta->get(anahtar::TAKILMA_SAYISI, sayac);
  if (sayac == son_takilma_sayisi_) return;
  son_takilma_sayisi_ = sayac;

  bool kurtarma_yapildi = false;
  double hiz = 0.0;
  std::string neden;
  kara_tahta->get(anahtar::KURTARMA_YAPILDI, kurtarma_yapildi);
  kara_tahta->get(anahtar::HIZ_MS, hiz);
  kara_tahta->get(anahtar::KOMUT_NEDEN, neden);
  RCLCPP_WARN(dugum_->get_logger(),
              "Arac takildi! takilma_sayisi=%d | hiz=%.2f m/s | neden=%s | kurtarma_yapildi=%s",
              sayac, hiz, neden.c_str(), kurtarma_yapildi ? "true" : "false");
}

void DunyaDurumu::parkDurumGunlugeYaz(const BT::Blackboard::Ptr& kara_tahta, double sim_zaman_s) {
  if (!kara_tahta) return;
  std::string park_durum = "bekliyor";
  int park_yeri = -1;
  int puan = 0;
  int icerde = 0;
  std::string sonuc;
  kara_tahta->get(anahtar::PARK_DURUM, park_durum);
  kara_tahta->get(anahtar::PARK_YERI, park_yeri);
  kara_tahta->get(anahtar::PARK_PUAN, puan);
  kara_tahta->get(anahtar::PARK_ICERDE_TEKER, icerde);
  kara_tahta->get(anahtar::PARK_SONUCU, sonuc);

  if (park_durum == "alan_dolu" && (sim_zaman_s - son_alan_dolu_log_s_) >= 5.0) {
    son_alan_dolu_log_s_ = sim_zaman_s;
    RCLCPP_WARN(dugum_->get_logger(), "Park alani dolu, bos yer bekleniyor...");
  }

  if (park_durum == son_log_park_durum_ && park_yeri == son_log_park_yeri_) {
    return;
  }
  son_log_park_durum_ = park_durum;
  son_log_park_yeri_ = park_yeri;

  if (park_durum == "secildi" || park_durum == "manevra") {
    RCLCPP_INFO(dugum_->get_logger(), "Park yeri secildi: #%d (durum=%s)", park_yeri, park_durum.c_str());
  } else if (park_durum == "duzeltme") {
    RCLCPP_INFO(dugum_->get_logger(), "Park hizalanma duzeltmesi baslatildi (yer=#%d)", park_yeri);
  } else if (park_durum == "park_zaman_asimi") {
    RCLCPP_ERROR(dugum_->get_logger(), "Park zaman asimi (>180 s)! Arac durduruldu.");
  } else if (!sonuc.empty()) {
    RCLCPP_INFO(dugum_->get_logger(),
                "Park tamamlandi: yer=#%d | park_sonucu=%s | teker_icerde=%d/4 | puan=%d",
                park_yeri, sonuc.c_str(), icerde, puan);
  }
}

void DunyaDurumu::sonGorevGunlugeYaz(const BT::Blackboard::Ptr& kara_tahta) {
  if (!kara_tahta) return;
  int sayac = 0;
  kara_tahta->get(anahtar::SON_GOREV_KAYIT_SAYACI, sayac);
  if (sayac == son_kaydedilen_gorev_sayaci_) return;
  son_kaydedilen_gorev_sayaci_ = sayac;

  std::string ad = "yok";
  std::string durum = "tamamlandi";
  double durus_m = -1.0;
  double ileri_m = sonsuzMesafe();
  double yanal_m = 0.0;
  bool tolerans_icinde = false;
  double en_yakin_m = -1.0;
  int puan = 0;
  static_cast<void>(kara_tahta->get(anahtar::SON_GOREV_ADI, ad));
  static_cast<void>(kara_tahta->get(anahtar::SON_GOREV_DURUM, durum));
  static_cast<void>(kara_tahta->get(anahtar::SON_GOREV_DURUS_MESAFE_M, durus_m));
  static_cast<void>(kara_tahta->get(anahtar::SON_GOREV_ILERI_MESAFE_M, ileri_m));
  static_cast<void>(kara_tahta->get(anahtar::SON_GOREV_YANAL_MESAFE_M, yanal_m));
  static_cast<void>(kara_tahta->get(anahtar::SON_GOREV_TOLERANS_ICINDE, tolerans_icinde));
  static_cast<void>(kara_tahta->get(anahtar::HEDEF_EN_YAKIN_M, en_yakin_m));
  static_cast<void>(kara_tahta->get(anahtar::SON_GOREV_PUAN, puan));

  if (durum == "kacirildi") {
    RCLCPP_WARN(dugum_->get_logger(),
                "Gorev kacirildi (yandan gecildi, atlandi, puan=0): ad=%s | mesafe=%.2f m | "
                "ileri=%.2f m | yanal=%.2f m",
                ad.c_str(), durus_m, ileri_m, yanal_m);
  } else {
    RCLCPP_INFO(dugum_->get_logger(),
                "Gorev tamamlandi: ad=%s | durus_mesafe=%.2f m | ileri=%.2f m | yanal=%.2f m | "
                "en_yakin=%.2f m | tolerans_icinde=%s | puan=%d",
                ad.c_str(), durus_m, ileri_m, yanal_m, en_yakin_m,
                tolerans_icinde ? "true" : "false", puan);
  }
}

std::string DunyaDurumu::ozetJsonOlustur(const BT::Blackboard::Ptr& kara_tahta,
                                         double sim_zaman_s,
                                         const std::string& agac_durumu,
                                         const std::string& etkin_yol) const {
  auto metinAl = [&](const char* k, const std::string& v) {
    std::string val = v;
    kara_tahta->get(k, val);
    return val;
  };
  auto sayiAl = [&](const char* k, double v) {
    double val = v;
    kara_tahta->get(k, val);
    return val;
  };
  auto mantikAl = [&](const char* k, bool v) {
    bool val = v;
    kara_tahta->get(k, val);
    return val;
  };
  auto tamAl = [&](const char* k, int v) {
    int val = v;
    kara_tahta->get(k, val);
    return val;
  };

  auto jsonSayi = [](std::ostringstream& oss, double x) {
    if (std::isfinite(x)) {
      oss << std::fixed << std::setprecision(2) << x;
    } else {
      oss << "null";
    }
  };

  std::string komut_mod = metinAl(anahtar::KOMUT_MOD, "dur");
  double komut_hiz = sayiAl(anahtar::KOMUT_HIZ, 0.0);
  std::string komut_neden = metinAl(anahtar::KOMUT_NEDEN, "");
  std::string etkin_eylem = metinAl(anahtar::ETKIN_EYLEM, "");

  bool konum_taze = mantikAl(anahtar::KONUM_TAZE, false);
  std::string konum_kaynak = metinAl(anahtar::KONUM_KAYNAK, "yok");
  std::string lok_asama = metinAl(anahtar::LOK_ASAMA, "bekleme");
  bool gecerli_kaynak = (konum_kaynak == "global" || konum_kaynak == "local");
  double varyans_xy = sayiAl(anahtar::KONUM_VARYANS_XY, 0.0);
  double varyans_yaw = sayiAl(anahtar::KONUM_VARYANS_YAW, 0.0);
  bool konum_guvenilir = gecerli_kaynak && konum_taze && std::isfinite(varyans_xy) &&
                         varyans_xy >= 0.0 && varyans_xy <= 4.0 &&
                         std::isfinite(varyans_yaw) && varyans_yaw >= 0.0 &&
                         varyans_yaw <= 0.5;

  std::ostringstream oss;
  oss << "{";
  oss << "\"zaman_s\":"; jsonSayi(oss, sim_zaman_s);
  oss << ",\"agac_durum\":\"" << jsonMetinKacis(agac_durumu) << "\"";
  oss << ",\"etkin_dugum\":\"" << jsonMetinKacis(etkin_yol) << "\"";
  oss << ",\"etkin_eylem\":\"" << jsonMetinKacis(etkin_eylem) << "\"";
  oss << ",\"neden\":\"" << jsonMetinKacis(komut_neden) << "\"";
  oss << ",\"komut\":{\"mod\":\"" << jsonMetinKacis(komut_mod) << "\",\"hedef_hiz\":";
  jsonSayi(oss, komut_hiz);
  oss << "}";

  oss << ",\"kara_tahta\":{";
  oss << "\"konum_guvenilir\":" << (konum_guvenilir ? "true" : "false");
  oss << ",\"konum_kaynak\":\"" << jsonMetinKacis(konum_kaynak) << "\"";
  oss << ",\"lok_asama\":\"" << jsonMetinKacis(lok_asama) << "\"";
  oss << ",\"hiz_ms\":"; jsonSayi(oss, sayiAl(anahtar::HIZ_MS, 0.0));
  oss << ",\"hiz_siniri_ms\":"; jsonSayi(oss, sayiAl(anahtar::HIZ_SINIRI_MS, sonsuzMesafe()));
  oss << ",\"gorev_indeksi\":" << tamAl(anahtar::GOREV_INDEKSI, 0);
  oss << ",\"toplam_gorev\":" << tamAl(anahtar::TOPLAM_GOREV, 0);
  oss << ",\"mevcut_gorev\":\"" << jsonMetinKacis(metinAl(anahtar::MEVCUT_GOREV_ADI, "yok")) << "\"";
  oss << ",\"hedef_mesafe_m\":"; jsonSayi(oss, sayiAl(anahtar::MEVCUT_GOREV_MESAFE_M, -1.0));
  oss << ",\"hedef_gecildi\":" << (mantikAl(anahtar::HEDEF_GECILDI, false) ? "true" : "false");
  oss << ",\"hedef_kacirildi\":" << (mantikAl(anahtar::HEDEF_KACIRILDI, false) ? "true" : "false");
  oss << ",\"hedef_en_yakin_m\":"; jsonSayi(oss, sayiAl(anahtar::HEDEF_EN_YAKIN_M, -1.0));
  oss << ",\"hedef_ileri_mesafe_m\":"; jsonSayi(oss, sayiAl(anahtar::HEDEF_ILERI_MESAFE_M, sonsuzMesafe()));
  oss << ",\"hedef_yanal_mesafe_m\":"; jsonSayi(oss, sayiAl(anahtar::HEDEF_YANAL_MESAFE_M, sonsuzMesafe()));
  oss << ",\"park_mesafe_m\":"; jsonSayi(oss, sayiAl(anahtar::PARK_MESAFE_M, -1.0));
  oss << ",\"levha\":\"" << jsonMetinKacis(metinAl(anahtar::LEVHA, "yok")) << "\"";
  oss << ",\"levha_mesafe_m\":"; jsonSayi(oss, sayiAl(anahtar::LEVHA_MESAFE_M, sonsuzMesafe()));
  oss << ",\"isik\":\"" << jsonMetinKacis(metinAl(anahtar::ISIK, "yok")) << "\"";
  oss << ",\"isik_mesafe_m\":"; jsonSayi(oss, sayiAl(anahtar::ISIK_MESAFE_M, sonsuzMesafe()));
  oss << ",\"son_yesil_kalkis_s\":"; jsonSayi(oss, sayiAl(anahtar::SON_YESIL_KALKIS_S, -1.0));
  oss << ",\"engel_mesafe_m\":"; jsonSayi(oss, sayiAl(anahtar::ENGEL_MESAFE_M, sonsuzMesafe()));
  oss << ",\"dinamik_engel_var\":" << (mantikAl(anahtar::DINAMIK_ENGEL_VAR, false) ? "true" : "false");
  oss << ",\"dinamik_engel_tur\":\"" << jsonMetinKacis(metinAl(anahtar::DINAMIK_ENGEL_TUR, "yok")) << "\"";
  oss << ",\"dinamik_engel_mesafe_m\":"; jsonSayi(oss, sayiAl(anahtar::DINAMIK_ENGEL_MESAFE_M, sonsuzMesafe()));
  oss << ",\"statik_engel_mesafe_m\":"; jsonSayi(oss, sayiAl(anahtar::STATIK_ENGEL_MESAFE_M, sonsuzMesafe()));
  oss << ",\"yaya_var\":" << (mantikAl(anahtar::YAYA_VAR, false) ? "true" : "false");
  oss << ",\"kopru_mod\":\"" << jsonMetinKacis(metinAl(anahtar::KOPRU_MOD, "yok")) << "\"";
  oss << ",\"plan_yanal_mesafe_m\":"; jsonSayi(oss, sayiAl(anahtar::PLAN_YANAL_MESAFE_M, -1.0));
  oss << ",\"yeniden_plan_sayisi\":" << tamAl(anahtar::YENIDEN_PLAN_SAYISI, 0);
  oss << ",\"yerel_durum\":\"" << jsonMetinKacis(metinAl(anahtar::YEREL_DURUM, "serbest")) << "\"";
  oss << ",\"yerel_taraf\":\"" << jsonMetinKacis(metinAl(anahtar::YEREL_TARAF, "yok")) << "\"";
  const std::string park_durum = metinAl(anahtar::PARK_DURUM, "bekliyor");
  const std::string park_sonucu = metinAl(anahtar::PARK_SONUCU, "");
  const int park_yeri = tamAl(anahtar::PARK_YERI, -1);
  const int park_puan = tamAl(anahtar::PARK_PUAN, 0);
  const int park_icerde = tamAl(anahtar::PARK_ICERDE_TEKER, 0);
  const double park_giris_t = sayiAl(anahtar::PARK_GIRIS_ZAMANI_S, -1.0);
  const double park_kalan_s = (park_giris_t >= 0.0) ? std::max(0.0, 180.0 - (sim_zaman_s - park_giris_t))
                                                    : std::numeric_limits<double>::quiet_NaN();
  std::vector<int> park_dolu;
  kara_tahta->get(anahtar::PARK_DOLU_YERLER, park_dolu);

  oss << ",\"yerel_kaydirma_m\":"; jsonSayi(oss, sayiAl(anahtar::YEREL_KAYDIRMA_M, 0.0));
  oss << ",\"takilma_sayisi\":" << tamAl(anahtar::TAKILMA_SAYISI, 0);
  oss << ",\"park_yeri\":" << (park_yeri >= 0 ? std::to_string(park_yeri) : std::string("null"));
  oss << ",\"park_durum\":\"" << jsonMetinKacis(park_durum) << "\"";
  oss << ",\"park_sonucu\":" << (park_sonucu.empty() ? std::string("null")
                                                    : ("\"" + jsonMetinKacis(park_sonucu) + "\""));
  oss << "}";

  oss << ",\"park_yeri\":" << (park_yeri >= 0 ? std::to_string(park_yeri) : std::string("null"));
  oss << ",\"park_durum\":\"" << jsonMetinKacis(park_durum) << "\"";
  oss << ",\"park_sonucu\":" << (park_sonucu.empty() ? std::string("null")
                                                    : ("\"" + jsonMetinKacis(park_sonucu) + "\""));
  oss << ",\"park_puan\":" << park_puan;
  oss << ",\"park_icerde_teker\":" << park_icerde;
  oss << ",\"park_kalan_sure_s\":"; jsonSayi(oss, park_kalan_s);
  oss << ",\"park_dolu_yerler\":[";
  for (size_t i = 0; i < park_dolu.size(); ++i) {
    if (i > 0) oss << ",";
    oss << park_dolu[i];
  }
  oss << "]";

  oss << ",\"takilma_sayisi\":" << tamAl(anahtar::TAKILMA_SAYISI, 0);
  const int yp_sayisi = tamAl(anahtar::YENIDEN_PLAN_SAYISI, 0);
  const double yp_zaman = sayiAl(anahtar::SON_YENIDEN_PLAN_ZAMAN_S, -1.0);
  const bool yp_basarili = mantikAl(anahtar::SON_YENIDEN_PLAN_BASARILI, false);
  const std::string yp_mesaj = metinAl(anahtar::SON_YENIDEN_PLAN_MESAJ, "");
  oss << ",\"yeniden_plan_sayisi\":" << yp_sayisi;
  oss << ",\"son_yeniden_plan\":";
  if (yp_zaman >= 0.0) {
    oss << "{\"zaman_s\":"; jsonSayi(oss, yp_zaman);
    oss << ",\"basarili\":" << (yp_basarili ? "true" : "false");
    oss << ",\"mesaj\":\"" << jsonMetinKacis(yp_mesaj) << "\"}";
  } else {
    oss << "null";
  }

  oss << ",\"son_gorev_sonucu\":";
  if (mantikAl(anahtar::SON_GOREV_VAR, false)) {
    oss << "{\"ad\":\"" << jsonMetinKacis(metinAl(anahtar::SON_GOREV_ADI, "yok")) << "\"";
    oss << ",\"durum\":\"" << jsonMetinKacis(metinAl(anahtar::SON_GOREV_DURUM, "tamamlandi")) << "\"";
    oss << ",\"durus_mesafe_m\":"; jsonSayi(oss, sayiAl(anahtar::SON_GOREV_DURUS_MESAFE_M, -1.0));
    oss << ",\"ileri_mesafe_m\":"; jsonSayi(oss, sayiAl(anahtar::SON_GOREV_ILERI_MESAFE_M, sonsuzMesafe()));
    oss << ",\"yanal_mesafe_m\":"; jsonSayi(oss, sayiAl(anahtar::SON_GOREV_YANAL_MESAFE_M, 0.0));
    oss << ",\"tolerans_icinde\":"
        << (mantikAl(anahtar::SON_GOREV_TOLERANS_ICINDE, false) ? "true" : "false");
    oss << ",\"puan\":" << tamAl(anahtar::SON_GOREV_PUAN, 0) << "}";
  } else {
    oss << "null";
  }
  oss << "}";
  return oss.str();
}

}  // namespace mergen_davranis
