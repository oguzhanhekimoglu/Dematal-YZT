#include <ament_index_cpp/get_package_share_directory.hpp>
#include <behaviortree_cpp/bt_factory.h>
#include <behaviortree_cpp/loggers/groot2_publisher.h>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

#include <chrono>
#include <cmath>
#include <iomanip>
#include <memory>
#include <sstream>
#include <string>
#include <thread>

#include "mergen_davranis/basit_json.hpp"
#include "mergen_davranis/dugumler/dugum_kayit.hpp"
#include "mergen_davranis/dunya_durumu.hpp"
#include "mergen_davranis/kara_tahta_anahtarlari.hpp"

namespace {

const char* durumMetni(BT::NodeStatus s) {
  switch (s) {
    case BT::NodeStatus::IDLE: return "IDLE";
    case BT::NodeStatus::RUNNING: return "RUNNING";
    case BT::NodeStatus::SUCCESS: return "SUCCESS";
    case BT::NodeStatus::FAILURE: return "FAILURE";
    case BT::NodeStatus::SKIPPED: return "SKIPPED";
    default: return "UNKNOWN";
  }
}

std::string etkinYolBul(const BT::Tree& agac, const BT::Blackboard::Ptr& kara_tahta) {
  std::string calisan_yol;
  agac.applyVisitor([&calisan_yol](const BT::TreeNode* dugum) {
    if (dugum->status() == BT::NodeStatus::RUNNING &&
        dugum->type() == BT::NodeType::ACTION) {
      calisan_yol = dugum->fullPath();
    }
  });
  if (!calisan_yol.empty()) {
    return calisan_yol;
  }
  std::string eylem_yolu;
  kara_tahta->get(mergen_davranis::anahtar::ETKIN_DUGUM, eylem_yolu);
  return eylem_yolu;
}

}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);

  auto dugum = std::make_shared<rclcpp::Node>("davranis_agaci");

  std::string varsayilan_agac;
  try {
    varsayilan_agac = ament_index_cpp::get_package_share_directory("mergen_davranis") +
                      "/agaclar/yarisma.xml";
  } catch (const std::exception& e) {
    RCLCPP_WARN(dugum->get_logger(), "Paylasim dizini bulunamadi: %s", e.what());
  }

  dugum->declare_parameter<std::string>("agac_dosyasi", varsayilan_agac);
  dugum->declare_parameter<std::string>("geojson", "");
  rcl_interfaces::msg::ParameterDescriptor on_uc_tanim;
  on_uc_tanim.dynamic_typing = true;
  dugum->declare_parameter("on_uc_ofset_m", rclcpp::ParameterValue("auto"), on_uc_tanim);
  dugum->declare_parameter<double>("algi_zaman_asimi_s", 1.0);
  dugum->declare_parameter<double>("konum_zaman_asimi_s", 1.0);
  dugum->declare_parameter<double>("baslangic_bekleme_s", 12.0);
  dugum->declare_parameter<bool>("gps_kullan", true);
  dugum->declare_parameter<double>("yaklasma_m", 4.0);
  dugum->declare_parameter<double>("gecme_payi_m", 0.3);
  dugum->declare_parameter<double>("yanal_sinir_m", 1.75);
  dugum->declare_parameter<double>("gecis_yanal_sinir_m", 5.0);
  dugum->declare_parameter<double>("kacirma_ileri_esigi_m", 2.0);
  dugum->declare_parameter<std::string>("algi_kaynagi", "gercek");
  dugum->declare_parameter<double>("algi_min_score", 0.5);
  dugum->declare_parameter<double>("algi_yanal_sinir_m", 1.75);
  dugum->declare_parameter<double>("levha_yanal_sinir_m", 3.5);
  dugum->declare_parameter<double>("arac_genislik_m", 1.22);
  dugum->declare_parameter<double>("yerel_koridor_pay_m", 0.3);
  dugum->declare_parameter<std::string>("surus_modu", "waypoint");
  dugum->declare_parameter<std::string>("uygulayici", "ortak");
  dugum->declare_parameter<std::string>("rota_adi", "");
  dugum->declare_parameter<std::string>("gorev_turleri", "");
  dugum->declare_parameter<std::string>("varsayilan_gorev_turu", "yolcu");
  dugum->declare_parameter<bool>("tum_gorevler_gecis", false);
  dugum->declare_parameter<double>("tick_hz", 10.0);
  dugum->declare_parameter<bool>("groot_etkin", true);
  dugum->declare_parameter<int>("groot_port", 1667);

  std::string agac_dosyasi = dugum->get_parameter("agac_dosyasi").as_string();
  std::string uygulayici = dugum->get_parameter("uygulayici").as_string();
  if (uygulayici != "kopru" && uygulayici != "ortak") {
    RCLCPP_ERROR(dugum->get_logger(),
                 "Gecersiz uygulayici parametresi: '%s' (beklenen: kopru | ortak)",
                 uygulayici.c_str());
    rclcpp::shutdown();
    return 1;
  }
  double tick_hz = std::max(1.0, dugum->get_parameter("tick_hz").as_double());
  bool groot_etkin = dugum->get_parameter("groot_etkin").as_bool();
  int groot_port = dugum->get_parameter("groot_port").as_int();

  mergen_davranis::DunyaDurumu::Ayarlar dunya_ayarlari;
  dunya_ayarlari.geojson_yolu = dugum->get_parameter("geojson").as_string();
  dunya_ayarlari.surus_modu = dugum->get_parameter("surus_modu").as_string();
  dunya_ayarlari.rota_adi = dugum->get_parameter("rota_adi").as_string();
  dunya_ayarlari.gorev_turleri = dugum->get_parameter("gorev_turleri").as_string();
  dunya_ayarlari.varsayilan_gorev_turu = dugum->get_parameter("varsayilan_gorev_turu").as_string();
  dunya_ayarlari.tum_gorevler_gecis = dugum->get_parameter("tum_gorevler_gecis").as_bool();
  {
    const rclcpp::Parameter on_uc_param = dugum->get_parameter("on_uc_ofset_m");
    if (on_uc_param.get_type() == rclcpp::ParameterType::PARAMETER_STRING) {
      dunya_ayarlari.on_uc_ofset_m = on_uc_param.as_string();
    } else if (on_uc_param.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE) {
      dunya_ayarlari.on_uc_ofset_m = std::to_string(on_uc_param.as_double());
    } else if (on_uc_param.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER) {
      dunya_ayarlari.on_uc_ofset_m = std::to_string(on_uc_param.as_int());
    }
  }
  dunya_ayarlari.algi_zaman_asimi_s = dugum->get_parameter("algi_zaman_asimi_s").as_double();
  dunya_ayarlari.konum_zaman_asimi_s = dugum->get_parameter("konum_zaman_asimi_s").as_double();
  dunya_ayarlari.baslangic_bekleme_s = dugum->get_parameter("baslangic_bekleme_s").as_double();
  dunya_ayarlari.gps_kullan = dugum->get_parameter("gps_kullan").as_bool();
  dunya_ayarlari.yaklasma_m = dugum->get_parameter("yaklasma_m").as_double();
  dunya_ayarlari.gecme_payi_m = dugum->get_parameter("gecme_payi_m").as_double();
  dunya_ayarlari.yanal_sinir_m = dugum->get_parameter("yanal_sinir_m").as_double();
  dunya_ayarlari.gecis_yanal_sinir_m = dugum->get_parameter("gecis_yanal_sinir_m").as_double();
  dunya_ayarlari.kacirma_ileri_esigi_m = dugum->get_parameter("kacirma_ileri_esigi_m").as_double();
  dunya_ayarlari.algi_kaynagi = dugum->get_parameter("algi_kaynagi").as_string();
  dunya_ayarlari.algi_min_score = dugum->get_parameter("algi_min_score").as_double();
  dunya_ayarlari.algi_yanal_sinir_m = dugum->get_parameter("algi_yanal_sinir_m").as_double();
  dunya_ayarlari.levha_yanal_sinir_m = dugum->get_parameter("levha_yanal_sinir_m").as_double();
  dunya_ayarlari.arac_genislik_m = dugum->get_parameter("arac_genislik_m").as_double();
  dunya_ayarlari.yerel_koridor_pay_m = dugum->get_parameter("yerel_koridor_pay_m").as_double();
  if (dunya_ayarlari.algi_kaynagi != "gercek" && dunya_ayarlari.algi_kaynagi != "gt") {
    RCLCPP_ERROR(dugum->get_logger(),
                 "Gecersiz algi_kaynagi parametresi: '%s' (beklenen: gercek | gt)",
                 dunya_ayarlari.algi_kaynagi.c_str());
    rclcpp::shutdown();
    return 1;
  }

  if (agac_dosyasi.empty()) {
    RCLCPP_ERROR(dugum->get_logger(), "agac_dosyasi parametresi bos!");
    rclcpp::shutdown();
    return 1;
  }

  auto pub_mod = dugum->create_publisher<std_msgs::msg::String>("/demetal/surus_modu_istek", 10);
  auto pub_ayar = dugum->create_publisher<std_msgs::msg::String>("/demetal/surus_ayar", 10);
  auto pub_komut = dugum->create_publisher<std_msgs::msg::String>("/karar/komut", 10);
  auto pub_durum = dugum->create_publisher<std_msgs::msg::String>("/karar/durum", 10);

  mergen_davranis::DunyaDurumu dunya(dugum.get(), dunya_ayarlari);

  BT::BehaviorTreeFactory fabrika;
  mergen_davranis::dugumleriKaydet(fabrika);

  auto kara_tahta = BT::Blackboard::create();
  kara_tahta->set(mergen_davranis::anahtar::LOK_ASAMA, std::string("bekleme"));
  kara_tahta->set(mergen_davranis::anahtar::KONUM_KAYNAK, std::string("yok"));
  kara_tahta->set(mergen_davranis::anahtar::KONUM_TAZE, false);
  kara_tahta->set(mergen_davranis::anahtar::GOREV_INDEKSI, 0);
  kara_tahta->set(mergen_davranis::anahtar::SON_BEKLEME_BITIS_S, -1.0);
  kara_tahta->set(mergen_davranis::anahtar::SON_DUR_LEVHASI_BITIS_S, -1.0);
  kara_tahta->set(mergen_davranis::anahtar::DUR_LEVHASI_KILIT, false);
  kara_tahta->set(mergen_davranis::anahtar::KOMUT_MOD, std::string("dur"));
  kara_tahta->set(mergen_davranis::anahtar::KOMUT_HIZ, 0.0);
  kara_tahta->set(mergen_davranis::anahtar::KOMUT_NEDEN, std::string("baslangic"));
  kara_tahta->set(mergen_davranis::anahtar::ETKIN_EYLEM, std::string(""));
  kara_tahta->set(mergen_davranis::anahtar::ETKIN_DUGUM, std::string(""));
  kara_tahta->set(mergen_davranis::anahtar::PARK_TAMAMLANDI, false);
  kara_tahta->set(mergen_davranis::anahtar::ARAC_ON_UC_M, dunya_ayarlari.varsayilan_on_uc_ofset_m);
  kara_tahta->set(mergen_davranis::anahtar::ARAC_DINGIL_M, 1.50);
  kara_tahta->set(mergen_davranis::anahtar::ARAC_UZUNLUK_M, 2.08);
  kara_tahta->set(mergen_davranis::anahtar::ARAC_GENISLIK_M, dunya_ayarlari.arac_genislik_m);
  kara_tahta->set(mergen_davranis::anahtar::ARAC_IZ_M, 1.30);
  kara_tahta->set(mergen_davranis::anahtar::PARK_YERLERI_HAZIR, false);
  kara_tahta->set(mergen_davranis::anahtar::PARK_GIRIS_ULASILDI, false);
  kara_tahta->set(mergen_davranis::anahtar::PARK_GIRIS_ZAMANI_S, -1.0);
  kara_tahta->set(mergen_davranis::anahtar::PARK_AKTIF, false);
  kara_tahta->set(mergen_davranis::anahtar::PARK_SECILI_ID, -1);
  kara_tahta->set(mergen_davranis::anahtar::PARK_YERI, -1);
  kara_tahta->set(mergen_davranis::anahtar::PARK_DURUM, std::string("bekliyor"));
  kara_tahta->set(mergen_davranis::anahtar::PARK_SONUCU, std::string(""));
  kara_tahta->set(mergen_davranis::anahtar::PARK_PUAN, 0);
  kara_tahta->set(mergen_davranis::anahtar::PARK_ICERDE_TEKER, 0);
  kara_tahta->set(mergen_davranis::anahtar::PARK_DUZELTME_YAPILDI, false);
  kara_tahta->set(mergen_davranis::anahtar::PARK_PLANI_ISTENDI_ID, -1);
  kara_tahta->set(mergen_davranis::anahtar::HEDEF_GECILDI, false);
  kara_tahta->set(mergen_davranis::anahtar::HEDEF_KACIRILDI, false);
  kara_tahta->set(mergen_davranis::anahtar::HEDEF_EN_YAKIN_M, -1.0);
  kara_tahta->set(mergen_davranis::anahtar::HEDEF_ILERI_MESAFE_M, mergen_davranis::sonsuzMesafe());
  kara_tahta->set(mergen_davranis::anahtar::HEDEF_YANAL_MESAFE_M, mergen_davranis::sonsuzMesafe());
  kara_tahta->set(mergen_davranis::anahtar::YANAL_SINIR_M, dunya_ayarlari.yanal_sinir_m);
  kara_tahta->set(mergen_davranis::anahtar::GECIS_YANAL_SINIR_M, dunya_ayarlari.gecis_yanal_sinir_m);
  kara_tahta->set(mergen_davranis::anahtar::SON_GOREV_VAR, false);
  kara_tahta->set(mergen_davranis::anahtar::SON_GOREV_ADI, std::string(""));
  kara_tahta->set(mergen_davranis::anahtar::SON_GOREV_DURUS_MESAFE_M, -1.0);
  kara_tahta->set(mergen_davranis::anahtar::SON_GOREV_ILERI_MESAFE_M, mergen_davranis::sonsuzMesafe());
  kara_tahta->set(mergen_davranis::anahtar::SON_GOREV_YANAL_MESAFE_M, 0.0);
  kara_tahta->set(mergen_davranis::anahtar::SON_GOREV_TOLERANS_ICINDE, false);
  kara_tahta->set(mergen_davranis::anahtar::SON_GOREV_DURUM, std::string(""));
  kara_tahta->set(mergen_davranis::anahtar::SON_GOREV_PUAN, 0);
  kara_tahta->set(mergen_davranis::anahtar::SON_GOREV_KAYIT_SAYACI, 0);
  kara_tahta->set(mergen_davranis::anahtar::ISIK_MESAFE_M, mergen_davranis::sonsuzMesafe());
  kara_tahta->set(mergen_davranis::anahtar::SON_YESIL_KALKIS_S, -1.0);
  kara_tahta->set(mergen_davranis::anahtar::DINAMIK_ENGEL_VAR, false);
  kara_tahta->set(mergen_davranis::anahtar::DINAMIK_ENGEL_TUR, std::string("yok"));
  kara_tahta->set(mergen_davranis::anahtar::DINAMIK_ENGEL_MESAFE_M, mergen_davranis::sonsuzMesafe());
  kara_tahta->set(mergen_davranis::anahtar::STATIK_ENGEL_MESAFE_M, mergen_davranis::sonsuzMesafe());
  kara_tahta->set(mergen_davranis::anahtar::STATIK_KORIDOR_ETKIN, false);
  kara_tahta->set(mergen_davranis::anahtar::STATIK_KORIDOR_ENGEL_MESAFE_M, mergen_davranis::sonsuzMesafe());
  kara_tahta->set(mergen_davranis::anahtar::YEREL_DURUM, std::string("serbest"));
  kara_tahta->set(mergen_davranis::anahtar::YEREL_TARAF, std::string("yok"));
  kara_tahta->set(mergen_davranis::anahtar::YEREL_KAYDIRMA_M, 0.0);
  kara_tahta->set(mergen_davranis::anahtar::YEREL_ENGEL_S_M, mergen_davranis::sonsuzMesafe());
  kara_tahta->set(mergen_davranis::anahtar::YEREL_PLAN_HAZIR, false);
  kara_tahta->set(mergen_davranis::anahtar::TAKILMA_SAYISI, 0);
  kara_tahta->set(mergen_davranis::anahtar::KURTARMA_YAPILDI, false);
  kara_tahta->set(mergen_davranis::anahtar::TAKILMA_AKTIF, false);
  kara_tahta->set(mergen_davranis::anahtar::TAKILMA_KILIT, false);
  kara_tahta->set(mergen_davranis::anahtar::PLAN_HAZIR, false);
  kara_tahta->set(mergen_davranis::anahtar::PLAN_SURUM, 0);
  kara_tahta->set(mergen_davranis::anahtar::PLAN_YANAL_MESAFE_M, -1.0);
  kara_tahta->set(mergen_davranis::anahtar::PLAN_YON_FARK_DEG, 0.0);
  kara_tahta->set(mergen_davranis::anahtar::YENIDEN_PLAN_BEKLEME_DEVAM, false);
  kara_tahta->set(mergen_davranis::anahtar::YENIDEN_PLAN_SAYISI, 0);
  kara_tahta->set(mergen_davranis::anahtar::SON_YENIDEN_PLAN_ZAMAN_S, -1.0);
  kara_tahta->set(mergen_davranis::anahtar::SON_YENIDEN_PLAN_BASARILI, false);
  kara_tahta->set(mergen_davranis::anahtar::SON_YENIDEN_PLAN_MESAJ, std::string(""));
  kara_tahta->set(mergen_davranis::anahtar::SON_YENIDEN_PLAN_TETIK_S, -1.0);
  kara_tahta->set(mergen_davranis::anahtar::YAYINLANAN_YASAK_SAYISI, 0);
  kara_tahta->set(mergen_davranis::anahtar::SON_GIRILMEZ_YASAK_ZAMAN_S, -1.0);
  kara_tahta->set(mergen_davranis::anahtar::SON_GIRILMEZ_YASAK_PLAN_SURUM, -1);
  dunya.karaTahtayaGeriCagrilariYaz(kara_tahta);

  BT::Tree agac;
  try {
    agac = fabrika.createTreeFromFile(agac_dosyasi, kara_tahta);
  } catch (const std::exception& e) {
    RCLCPP_ERROR(dugum->get_logger(), "Agac XML yuklenemedi (%s): %s",
                 agac_dosyasi.c_str(), e.what());
    rclcpp::shutdown();
    return 1;
  }

  std::unique_ptr<BT::Groot2Publisher> groot_yayinci;
  if (groot_etkin) {
    groot_yayinci = std::make_unique<BT::Groot2Publisher>(agac, static_cast<unsigned>(groot_port));
    RCLCPP_INFO(dugum->get_logger(), "Groot2Publisher aktif (port %d)", groot_port);
  }

  RCLCPP_INFO(dugum->get_logger(),
              "davranis_agaci hazir: XML=%s | uygulayici=%s | surus_modu=%s | rota_adi=%s | gorev_turleri=%s | "
              "varsayilan_tur=%s | tum_gorevler_gecis=%s | on_uc=%s | baslangic_bekleme=%.1f s | gps_kullan=%s | %.1f Hz",
              agac_dosyasi.c_str(), uygulayici.c_str(), dunya_ayarlari.surus_modu.c_str(),
              dunya_ayarlari.rota_adi.empty() ? "(yok)" : dunya_ayarlari.rota_adi.c_str(),
              dunya_ayarlari.gorev_turleri.empty() ? "(yok)" : dunya_ayarlari.gorev_turleri.c_str(),
              dunya_ayarlari.varsayilan_gorev_turu.c_str(),
              dunya_ayarlari.tum_gorevler_gecis ? "true" : "false",
              dunya_ayarlari.on_uc_ofset_m.c_str(), dunya_ayarlari.baslangic_bekleme_s,
              dunya_ayarlari.gps_kullan ? "true" : "false", tick_hz);

  // ROS aboneliklerini ayri thread'de dondur; agac ana dongude calissin.
  rclcpp::executors::SingleThreadedExecutor yurutucu;
  yurutucu.add_node(dugum);
  std::thread ros_thread([&yurutucu]() { yurutucu.spin(); });

  bool komut_gonderildi = false;
  bool ortak_mod_gonderildi = false;
  double son_mod_tazele_s = -1.0;
  std::string son_mod;
  double son_hiz = -1.0;
  std::string son_neden;
  double son_komut_zamani_s = -1.0;
  bool saat_uyarisi_yazildi = false;

  const double dt_s = 1.0 / tick_hz;
  const rclcpp::Duration tick_periyodu = rclcpp::Duration::from_seconds(dt_s);

  while (rclcpp::ok()) {
    rclcpp::Time sim_simdi = dugum->now();
    if (sim_simdi.nanoseconds() == 0) {
      if (!saat_uyarisi_yazildi) {
        RCLCPP_INFO(dugum->get_logger(), "Sim saati (/clock) bekleniyor...");
        saat_uyarisi_yazildi = true;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
      continue;
    }

    double zaman_s = sim_simdi.seconds();
    dunya.karaTahtayiGuncelle(kara_tahta, zaman_s);

    BT::NodeStatus agac_durum = agac.tickOnce();
    dunya.yesilKalkisGuncelle(kara_tahta, zaman_s);
    dunya.sonGorevGunlugeYaz(kara_tahta);
    dunya.takilmaGunlugeYaz(kara_tahta);
    dunya.parkDurumGunlugeYaz(kara_tahta, zaman_s);
    std::string etkin_yol = etkinYolBul(agac, kara_tahta);

    // Eylem ciktisini oku; yalniz degisince veya 1 Hz tazeleme suresi dolunca gonder.
    std::string mod = "dur";
    double hiz = 0.0;
    std::string neden;
    kara_tahta->get(mergen_davranis::anahtar::KOMUT_MOD, mod);
    kara_tahta->get(mergen_davranis::anahtar::KOMUT_HIZ, hiz);
    kara_tahta->get(mergen_davranis::anahtar::KOMUT_NEDEN, neden);

    if (uygulayici == "ortak") {
      bool mod_tazele = !ortak_mod_gonderildi ||
                        (zaman_s - son_mod_tazele_s) >= 1.0 ||
                        (zaman_s < son_mod_tazele_s);
      if (mod_tazele) {
        std_msgs::msg::String mod_msg;
        mod_msg.data = "ortak";
        pub_mod->publish(mod_msg);
        ortak_mod_gonderildi = true;
        son_mod_tazele_s = zaman_s;
      }
    }

    bool degisti = !komut_gonderildi || (mod != son_mod) ||
                   (std::abs(hiz - son_hiz) > 0.05) || (neden != son_neden);
    bool tazele = (zaman_s - son_komut_zamani_s) >= 1.0 || (zaman_s < son_komut_zamani_s);

    if (degisti || tazele) {
      if (uygulayici == "kopru") {
        std::string istek_mod = mod;
        if (!dunya_ayarlari.rota_adi.empty() && (mod == "waypoint" || mod == "hibrit")) {
          istek_mod += ":" + dunya_ayarlari.rota_adi;
        }
        std_msgs::msg::String mod_msg;
        mod_msg.data = istek_mod;
        pub_mod->publish(mod_msg);

        std::ostringstream ayar_oss;
        ayar_oss << "{\"hedef_hiz\":" << std::fixed << std::setprecision(2) << hiz << "}";
        std_msgs::msg::String ayar_msg;
        ayar_msg.data = ayar_oss.str();
        pub_ayar->publish(ayar_msg);
      }

      std::ostringstream komut_oss;
      komut_oss << "{\"mod\":\"" << mergen_davranis::jsonMetinKacis(mod)
                << "\",\"hedef_hiz\":" << std::fixed << std::setprecision(2) << hiz
                << ",\"neden\":\"" << mergen_davranis::jsonMetinKacis(neden) << "\"}";
      std_msgs::msg::String komut_msg;
      komut_msg.data = komut_oss.str();
      pub_komut->publish(komut_msg);

      son_mod = mod;
      son_hiz = hiz;
      son_neden = neden;
      son_komut_zamani_s = zaman_s;
      komut_gonderildi = true;
    }

    // /karar/durum her tick'te yayinlanir (kokpit ve izleme icin).
    std_msgs::msg::String durum_msg;
    durum_msg.data = dunya.ozetJsonOlustur(kara_tahta, zaman_s, durumMetni(agac_durum), etkin_yol);
    pub_durum->publish(durum_msg);

    dugum->get_clock()->sleep_for(tick_periyodu);
  }

  groot_yayinci.reset();
  yurutucu.cancel();
  if (ros_thread.joinable()) {
    ros_thread.join();
  }
  rclcpp::shutdown();
  return 0;
}
