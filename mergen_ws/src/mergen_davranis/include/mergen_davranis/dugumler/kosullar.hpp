#pragma once

#include <behaviortree_cpp/bt_factory.h>
#include <behaviortree_cpp/condition_node.h>

#include <string>

namespace mergen_davranis {

// Aracin on ucunun (front_tip) hedef noktaya tolerans_m icinde ulasip ulasmadigini denetler.
// Sartname: "Gorev Noktalarina Ulasmak" ve "Dogru Yolcu Alma/Indirme" (+-1 m ileri/geri, yanal sinir icinde).
class HedefeVardiMi : public BT::ConditionNode {
 public:
  HedefeVardiMi(const std::string& ad, const BT::NodeConfig& ayar);
  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;
};

// Aracin on ucunun (front_tip) hedef noktaya tolerans_m icinde ulasip ulasmadigini
// veya yanal sinir icinde yaklasma penceresine girdikten sonra hedefi gecip gecmedigini denetler.
class HedefeVardiVeyaGectiMi : public BT::ConditionNode {
 public:
  HedefeVardiVeyaGectiMi(const std::string& ad, const BT::NodeConfig& ayar);
  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;
};

// Yandan gecilen hedef "kacirildi" olarak isaretlendiyse SUCCESS doner.
class HedefKacirildiMi : public BT::ConditionNode {
 public:
  HedefKacirildiMi(const std::string& ad, const BT::NodeConfig& ayar);
  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;
};

// Hedef onundeyken aracin hizina gore durma mesafesi (v^2 / (2a) + pay_m) icine
// girip girmedigini denetler; erken fren komutu vererek durakta kaymayi onler.
class FrenMesafesindeMi : public BT::ConditionNode {
 public:
  FrenMesafesindeMi(const std::string& ad, const BT::NodeConfig& ayar);
  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;
};

// Mevcut gorev noktasinin turunun (durak | gecis) istenen turla eslesip eslesmedigini denetler.
class HedefTuru : public BT::ConditionNode {
 public:
  HedefTuru(const std::string& ad, const BT::NodeConfig& ayar);
  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;
};

// Aracin on ucunun hedef noktaya mesafe_m yaklasma esigine girip girmedigini denetler.
// Sartname: Durak ve park girisine kontrollu yavaslama icin yaklasim mesafesi kontrolu.
class HedefeYakinMi : public BT::ConditionNode {
 public:
  HedefeYakinMi(const std::string& ad, const BT::NodeConfig& ayar);
  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;
};

// Algilanan levhanin istenen tur ile eslesip mesafe_m icinde olup olmadigini denetler.
// Sartname: "Trafik Isaret ve Isaretcilerine Uymak" (dur, hiz siniri, yaya gecidi, girilmez).
class LevhaVarMi : public BT::ConditionNode {
 public:
  LevhaVarMi(const std::string& ad, const BT::NodeConfig& ayar);
  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;
};

// Trafik isiginin kirmizi olup olmadigini denetler.
// Sartname: "Isik Kurallarina Uyum" (kirmizida durma +60 puan, gecme -30 puan).
class IsikKirmiziMi : public BT::ConditionNode {
 public:
  IsikKirmiziMi(const std::string& ad, const BT::NodeConfig& ayar);
  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;
};

// Trafik isiginin sari olup olmadigini ve ikilem bolgesi disinda durulmasi gerekip gerekmedigini denetler.
// Sartname: "Isik Kurallarina Uyum" (sari isikta guvenli durus, durma mesafesi yetmiyorsa gec).
class IsikSariMi : public BT::ConditionNode {
 public:
  IsikSariMi(const std::string& ad, const BT::NodeConfig& ayar);
  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;
};

// Kirmizi/sari isikta durma penceresine (0-5 m, hedef 2.5 m) veya fren mesafesine girildiginde SUCCESS doner.
class IsikDurmaliMi : public BT::ConditionNode {
 public:
  IsikDurmaliMi(const std::string& ad, const BT::NodeConfig& ayar);
  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;
};

// Yolumuzda dinamik engel (yaya/arac) algilandiginda SUCCESS doner.
class DinamikEngelVarMi : public BT::ConditionNode {
 public:
  DinamikEngelVarMi(const std::string& ad, const BT::NodeConfig& ayar);
  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;
};

// Dinamik engel mesafesi < fren mesafesi + pay_m ise SUCCESS doner.
class DinamikEngelDurmaliMi : public BT::ConditionNode {
 public:
  DinamikEngelDurmaliMi(const std::string& ad, const BT::NodeConfig& ayar);
  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;
};

// Radar/algidan gelen en yakin engel mesafesinin mesafe_m altinda olup olmadigini denetler.
// Sartname: "Statik Engelden Sakinmak" ve "Dinamik Engele Carpmamak" (carpma = diskalifiye).
class EngelYakinMi : public BT::ConditionNode {
 public:
  EngelYakinMi(const std::string& ad, const BT::NodeConfig& ayar);
  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;
};

// Yolda veya yaya gecidinde yaya algilanip algilanmadigini denetler.
// Sartname: "Dinamik Engele Carpmamak" ve "Yaya Gecidi" kurallari.
class YayaVarMi : public BT::ConditionNode {
 public:
  YayaVarMi(const std::string& ad, const BT::NodeConfig& ayar);
  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;
};

// EKF odometrisinin taze ve konum/yon kovaryansinin guvenilir sinirlar icinde oldugunu denetler.
// Sartname: "Genel Guvenlik Kurallari" ve +-1 m konum dogrulugu gereksinimi.
class KonumGuvenilirMi : public BT::ConditionNode {
 public:
  KonumGuvenilirMi(const std::string& ad, const BT::NodeConfig& ayar);
  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;
};

// Tum yolcu/gecis gorevlerinin tamamlanip park asamasina gecilip gecilmedigini denetler.
// Sartname: "Yarisma Turlari" (tum gorev noktalarindan sonra park bolgesine gidis).
class TumGorevlerBittiMi : public BT::ConditionNode {
 public:
  TumGorevlerBittiMi(const std::string& ad, const BT::NodeConfig& ayar);
  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;
};

// Baslangic lokalizasyon asamasinin "bekleme" (IMU bias + duran GPS ortalamasi) olup olmadigini denetler.
class LokalizasyonBekliyorMu : public BT::ConditionNode {
 public:
  LokalizasyonBekliyorMu(const std::string& ad, const BT::NodeConfig& ayar);
  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;
};

// Baslangic lokalizasyon asamasinin "yon_arama" (gps_heading icin 15 m duz surus) olup olmadigini denetler.
class YonAraniyorMu : public BT::ConditionNode {
 public:
  YonAraniyorMu(const std::string& ad, const BT::NodeConfig& ayar);
  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;
};

// base_link konumunun /plan'a en yakin parcasindan esik_m'yi sure_s boyunca asmasini veya
// ters yone (> ters_yon_deg) gitmesini denetler (yalniz lok_asama=="hazir" ve konum guvenilirken).
class RotadanSaptiMi : public BT::ConditionNode {
 public:
  RotadanSaptiMi(const std::string& ad, const BT::NodeConfig& ayar);
  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;

 private:
  double sapma_baslangic_s_ = -1.0;
  int son_plan_surum_ = -1;
};

// Girilmez levhasinda mevcut /plan'in yasaklanan yola girip girmedigini denetler.
// Yasak bildirimi yeni yapildiysa yeni /plan gelene kadar bekleme_s boyunca bekler.
class GirilmezPlanaGiriyorMu : public BT::ConditionNode {
 public:
  GirilmezPlanaGiriyorMu(const std::string& ad, const BT::NodeConfig& ayar);
  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;
};

// Yerel planlayici durumunun (/planlama/yerel_durum) beklenen degerle eslesip eslesmedigini denetler.
class YerelDurumMi : public BT::ConditionNode {
 public:
  YerelDurumMi(const std::string& ad, const BT::NodeConfig& ayar);
  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;
};

// Yol kapali iken statik engele fren mesafesi icinde durulup durulmayacagini denetler.
class StatikEngelKapaliDurmaliMi : public BT::ConditionNode {
 public:
  StatikEngelKapaliDurmaliMi(const std::string& ad, const BT::NodeConfig& ayar);
  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;
};

// Hedef hiz > hedef_hiz_esigi_ms iken hiz < hiz_esigi_ms ve bilinclidurma yokken > sure_s takilmayi algilar.
class TakildiMi : public BT::ConditionNode {
 public:
  TakildiMi(const std::string& ad, const BT::NodeConfig& ayar);
  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;

 private:
  double baslangic_s_ = -1.0;
};

// Takilma kurtarma (1 kez geri vites + yeniden planlama) hakkinin kalip kalmadigini denetler.
class KurtarmaHakkiVarMi : public BT::ConditionNode {
 public:
  KurtarmaHakkiVarMi(const std::string& ad, const BT::NodeConfig& ayar);
  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;
};

// /planlama/park_alani ile tanimli park yerlerinin gelip gelmedigini denetler.
class ParkAlaniVarMi : public BT::ConditionNode {
 public:
  ParkAlaniVarMi(const std::string& ad, const BT::NodeConfig& ayar);
  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;
};

// Park isleminin tamamlanip tamamlanmadigini (tam|eksik|uygun_degil|park_zaman_asimi) denetler.
class ParkBittiMi : public BT::ConditionNode {
 public:
  ParkBittiMi(const std::string& ad, const BT::NodeConfig& ayar);
  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;
};

// park_giris noktasina varildigini veya gecildigini bir kez latch'ler ve 3 dk sayacini baslatir.
class ParkGirisineUlasildiMi : public BT::ConditionNode {
 public:
  ParkGirisineUlasildiMi(const std::string& ad, const BT::NodeConfig& ayar);
  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;
};

// park_giris anindan itibaren sure_s (varsayilan 180 s = 3 dk) asilip asilmadigini denetler.
class ParkZamanAsimiMi : public BT::ConditionNode {
 public:
  ParkZamanAsimiMi(const std::string& ad, const BT::NodeConfig& ayar);
  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;
};

}  // namespace mergen_davranis
