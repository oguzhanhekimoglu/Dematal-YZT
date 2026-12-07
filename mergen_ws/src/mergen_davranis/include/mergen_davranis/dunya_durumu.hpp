#pragma once

#include <behaviortree_cpp/blackboard.h>
#include <geometry_msgs/msg/pose_array.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <vision_msgs/msg/detection3_d_array.hpp>

#include <map>
#include <mutex>
#include <string>
#include <vector>

#include "mergen_davranis/algi_isleyici.hpp"
#include "mergen_davranis/arac_olculeri.hpp"
#include "mergen_davranis/gorev_turu.hpp"
#include "mergen_davranis/hedef_takibi.hpp"
#include "mergen_davranis/kara_tahta_anahtarlari.hpp"
#include "mergen_davranis/lokalizasyon_asama.hpp"
#include "mergen_davranis/park_geometri.hpp"

namespace mergen_davranis {

// ROS 2 topiclerinden gelen dunya durumunu dinleyen ve her tick oncesinde
// mutex altinda guvenli bir anlik goruntuyu BehaviorTree kara tahtasina yazan sinif.
class DunyaDurumu {
 public:
  struct Ayarlar {
    std::string geojson_yolu;
    std::string surus_modu = "waypoint";
    std::string rota_adi;
    std::string gorev_turleri;
    std::string varsayilan_gorev_turu = "yolcu";
    bool tum_gorevler_gecis = false;
    std::string on_uc_ofset_m = "auto";
    double varsayilan_on_uc_ofset_m = 2.10;
    double algi_zaman_asimi_s = 1.0;
    double konum_zaman_asimi_s = 1.0;
    double baslangic_bekleme_s = 12.0;
    bool gps_kullan = true;
    double yaklasma_m = 4.0;
    double gecme_payi_m = 0.3;
    double yanal_sinir_m = 1.75;
    double gecis_yanal_sinir_m = 5.0;
    double kacirma_ileri_esigi_m = 2.0;
    std::string algi_kaynagi = "gercek";  // "gercek" (/algi/*) | "gt" (/algi/gt/*)
    double algi_min_score = 0.5;
    double algi_yanal_sinir_m = 1.75;
    double levha_yanal_sinir_m = 3.5;
    double arac_genislik_m = 1.22;
    double yerel_koridor_pay_m = 0.3;
  };

  DunyaDurumu(rclcpp::Node* dugum, const Ayarlar& ayarlar);

  // Ana dongude her tick oncesi cagrilir; taze verileri ve hesaplanan
  // front_tip/hedef mesafelerini kara tahtaya aktarir.
  void karaTahtayiGuncelle(const BT::Blackboard::Ptr& kara_tahta, double sim_zaman_s);

  // Tick sonrasinda yesil isik kalkis suresini olcer ve loglar.
  void yesilKalkisGuncelle(const BT::Blackboard::Ptr& kara_tahta, double sim_zaman_s);

  // Asenkron /planlama/yeniden_planla ve /planlama/yasak geri cagrilarini kara tahtaya yazar.
  void karaTahtayaGeriCagrilariYaz(const BT::Blackboard::Ptr& kara_tahta);

  // /karar/durum ozeti icin mevcut kara tahta durumundan JSON metni uretir.
  std::string ozetJsonOlustur(const BT::Blackboard::Ptr& kara_tahta,
                              double sim_zaman_s,
                              const std::string& agac_durumu,
                              const std::string& etkin_yol) const;

  // SonucuKaydet dugumu yeni bir gorev sonucu yazdiginda RCLCPP_INFO ile gunluge yazar.
  void sonGorevGunlugeYaz(const BT::Blackboard::Ptr& kara_tahta);

  // Takilma sayaci arttiginda RCLCPP_WARN ile gunluge yazar.
  void takilmaGunlugeYaz(const BT::Blackboard::Ptr& kara_tahta);

  // Park secimi, alan dolu, zaman asimi ve park sonucu degisince gunluge yazar.
  void parkDurumGunlugeYaz(const BT::Blackboard::Ptr& kara_tahta, double sim_zaman_s);

 private:
  using OdometriKaydi = OdometriDurumu;

  void geojsonYukle(const std::string& yol);
  void hedefleriYenidenDuzenleLocked();

  void onOdomGlobal(const nav_msgs::msg::Odometry::SharedPtr msg);
  void onOdomLocal(const nav_msgs::msg::Odometry::SharedPtr msg);
  void onOdomGps(const nav_msgs::msg::Odometry::SharedPtr msg);
  void onGoals(const geometry_msgs::msg::PoseArray::SharedPtr msg);
  void onPlan(const nav_msgs::msg::Path::SharedPtr msg);
  void onYerelPlan(const nav_msgs::msg::Path::SharedPtr msg);
  void onYerelDurum(const std_msgs::msg::String::SharedPtr msg);
  void onIsiklar(const vision_msgs::msg::Detection3DArray::SharedPtr msg);
  void onLevhalar(const vision_msgs::msg::Detection3DArray::SharedPtr msg);
  void onEngeller(const vision_msgs::msg::Detection3DArray::SharedPtr msg);
  void onLevha(const std_msgs::msg::String::SharedPtr msg);
  void onLevhaMesafe(const std_msgs::msg::Float32::SharedPtr msg);
  void onIsik(const std_msgs::msg::String::SharedPtr msg);
  void onEngelMesafe(const std_msgs::msg::Float32::SharedPtr msg);
  void onYaya(const std_msgs::msg::Bool::SharedPtr msg);
  void onSurusDurum(const std_msgs::msg::String::SharedPtr msg);
  void onAracOlculeri(const std_msgs::msg::String::SharedPtr msg);
  void onParkAlani(const std_msgs::msg::String::SharedPtr msg);

  bool yenidenPlanIstegiGonder(double sim_zaman_s);
  void yasakYayinla(const std::string& tur, double x, double y);
  void parkPlaniIste(int yer_id);

  static OdometriKaydi odometriCoz(const nav_msgs::msg::Odometry& msg, double sim_zaman_s);
  bool tazeMi(bool alindi, double son_zaman_s, double zaman_asimi_s, double sim_zaman_s) const;

  rclcpp::Node* dugum_;
  Ayarlar ayarlar_;
  mutable std::mutex mutex_;

  OdometriKaydi odom_global_;
  OdometriKaydi odom_local_;
  LokalizasyonTakibi lok_takibi_;
  HedefTakibi hedef_takibi_;
  std::string son_lok_asama_;
  int son_kaydedilen_gorev_sayaci_ = 0;

  std::map<std::string, std::string> gorev_turleri_haritasi_;
  std::string varsayilan_gorev_turu_ = "yolcu";
  std::vector<GorevBilgisi> ham_noktalar_;
  std::vector<GorevBilgisi> gorev_listesi_;
  GorevBilgisi park_noktasi_;
  bool park_var_ = false;
  bool goals_alindi_ = false;

  // Algi durumlari (vision_msgs oncelikli, eski basit topicler geriye donuk uyum icin)
  vision_msgs::msg::Detection3DArray::SharedPtr son_isiklar_msg_;
  vision_msgs::msg::Detection3DArray::SharedPtr son_levhalar_msg_;
  vision_msgs::msg::Detection3DArray::SharedPtr son_engeller_msg_;
  YesilKalkisOlcer yesil_olcer_;

  bool levha_alindi_ = false;
  double levha_zamani_s_ = -1.0;
  std::string levha_ = "yok";

  bool levha_mesafe_alindi_ = false;
  double levha_mesafe_zamani_s_ = -1.0;
  double levha_mesafe_m_ = sonsuzMesafe();

  bool isik_alindi_ = false;
  double isik_zamani_s_ = -1.0;
  std::string isik_ = "yok";

  bool engel_alindi_ = false;
  double engel_zamani_s_ = -1.0;
  double engel_mesafe_m_ = sonsuzMesafe();

  bool yaya_alindi_ = false;
  double yaya_zamani_s_ = -1.0;
  bool yaya_var_ = false;

  // Kopru durumu (/demetal/surus_durum) ve arac olculeri (/demetal/arac_olculeri)
  bool kopru_durum_alindi_ = false;
  double kopru_durum_zamani_s_ = -1.0;
  double kopru_hiz_ms_ = 0.0;
  std::string kopru_mod_ = "bilinmiyor";

  bool on_uc_otomatik_ = true;
  double aktif_on_uc_m_ = 2.10;
  double aktif_dingil_m_ = 1.50;
  double aktif_arac_uzunluk_m_ = 2.08;
  double aktif_arac_genislik_m_ = 1.22;
  double aktif_iz_m_ = 1.30;
  bool arac_olculeri_alindi_ = false;
  double arac_olculeri_on_uc_m_ = 0.0;
  bool on_uc_uyarisi_yazildi_ = false;
  double ilk_kara_tahta_s_ = -1.0;

  std::vector<ParkYeriBilgisi> park_yerleri_;
  bool park_yerleri_hazir_ = false;
  std::string son_log_park_durum_;
  int son_log_park_yeri_ = -1;
  double son_alan_dolu_log_s_ = -10.0;

  // Plan, yerel plan ve yeniden planlama / yasak durumlari
  bool plan_hazir_ = false;
  int plan_surum_ = 0;
  double plan_zamani_s_ = -1.0;
  std::vector<PlanNoktasi> plan_noktalari_;
  bool yerel_plan_hazir_ = false;
  double yerel_plan_zamani_s_ = -1.0;
  std::vector<PlanNoktasi> yerel_plan_noktalari_;
  bool yerel_durum_alindi_ = false;
  double yerel_durum_zamani_s_ = -1.0;
  std::string yerel_durum_ = "serbest";
  std::string yerel_taraf_ = "yok";
  double yerel_kaydirma_m_ = 0.0;
  double yerel_engel_s_m_ = sonsuzMesafe();
  int son_takilma_sayisi_ = 0;
  bool yeniden_plan_istek_devam_ediyor_ = false;
  double son_yeniden_plan_zaman_s_ = -1.0;
  bool son_yeniden_plan_basarili_ = false;
  std::string son_yeniden_plan_mesaj_;

  // Abonelikler, yayinci ve servis istemcisi
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_odom_global_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_odom_local_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_odom_gps_;
  rclcpp::Subscription<geometry_msgs::msg::PoseArray>::SharedPtr sub_goals_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr sub_plan_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr sub_yerel_plan_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_yerel_durum_;
  rclcpp::Subscription<vision_msgs::msg::Detection3DArray>::SharedPtr sub_isiklar_;
  rclcpp::Subscription<vision_msgs::msg::Detection3DArray>::SharedPtr sub_levhalar_;
  rclcpp::Subscription<vision_msgs::msg::Detection3DArray>::SharedPtr sub_engeller_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_levha_;
  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr sub_levha_mesafe_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_isik_;
  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr sub_engel_mesafe_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr sub_yaya_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_surus_durum_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_arac_olculeri_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_park_alani_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_yasak_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_park_plani_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr cli_yeniden_planla_;
};

}  // namespace mergen_davranis
