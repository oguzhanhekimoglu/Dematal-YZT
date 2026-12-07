#pragma once

#include <behaviortree_cpp/action_node.h>
#include <behaviortree_cpp/bt_factory.h>

#include <string>
#include <vector>

namespace mergen_davranis {

// Kopruye veya dis uygulayiciya aktif rota surus modu ve hiz sinirli hedef hiz komutu yazar.
// Sartname: "Yarisma Gorevi" (serit/rota uzerinde yuruyus hizindan hizli guvenli ilerleme).
class RotaSur : public BT::SyncActionNode {
 public:
  RotaSur(const std::string& ad, const BT::NodeConfig& ayar);
  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;
};

// Araci normal surus durusu olarak 'dur' moduna ve 0 m/s hiza alir.
// Sartname: "Isik Kurallarina Uyum", "Yolcu Alma/Indirme" duraklamasi, trafik isaretleri.
class Dur : public BT::SyncActionNode {
 public:
  Dur(const std::string& ad, const BT::NodeConfig& ayar);
  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;
};

// Aracin hizi hiz_esigi_ms (varsayilan 0.05 m/s) altina dusene kadar 'dur' komutuyla RUNNING bekler.
class TamDurBekle : public BT::StatefulActionNode {
 public:
  TamDurBekle(const std::string& ad, const BT::NodeConfig& ayar);
  static BT::PortsList providedPorts();
  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override;

 private:
  BT::NodeStatus kontrolEt();
};

// Durakta duruldugunda mevcut gorevin adini, gercek durus mesafesini ve tolerans
// icinde olup olmadigini kara tahtaya kaydeder (/karar/durum ve RCLCPP_INFO icin).
class SonucuKaydet : public BT::SyncActionNode {
 public:
  SonucuKaydet(const std::string& ad, const BT::NodeConfig& ayar);
  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;
};

// Yandan gecilen (kacirilan) gorevi puan=0 ile kaydeder ve loglanmasini saglar.
class KacirilanGoreviKaydet : public BT::SyncActionNode {
 public:
  KacirilanGoreviKaydet(const std::string& ad, const BT::NodeConfig& ayar);
  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;
};

// Sim saati (kara tahtadaki zaman_s) uzerinden sure_s boyunca araci durur halde bekletir.
// Sartname: "Dogru Yolcu Alma/Indirme Yapilmasi" (15-20 s duraklama) ve DUR levhasi beklemesi.
class Bekle : public BT::StatefulActionNode {
 public:
  Bekle(const std::string& ad, const BT::NodeConfig& ayar);
  static BT::PortsList providedPorts();
  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override;

 private:
  double baslangic_s_ = 0.0;
};

// Kara tahtaya ust hiz siniri yazar; ayni tick icindeki RotaSur min(hedef, sinir) uygular.
// Sartname: "Trafik Isaret ve Isaretcilerine Uymak" (hiz siniri ve yaya gecidi yavaslamasi).
class HizSinirla : public BT::SyncActionNode {
 public:
  HizSinirla(const std::string& ad, const BT::NodeConfig& ayar);
  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;
};

// Kirmizi/sari isikta durma noktasina (2.5 m) yumusak fren hiz profili uygular.
class IsikHizSinirla : public BT::SyncActionNode {
 public:
  IsikHizSinirla(const std::string& ad, const BT::NodeConfig& ayar);
  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;
};

// Dinamik engele carpmayacak sekilde mesafeye gore ust hiz siniri uygular.
class DinamikEngelHizSinirla : public BT::SyncActionNode {
 public:
  DinamikEngelHizSinirla(const std::string& ad, const BT::NodeConfig& ayar);
  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;
};

// Tamamlanan gorevden sonraki gorev noktasina gecmek icin kara tahtadaki gorev indeksini ilerletir.
// Sartname: "Yarisma Turlari" (sirali yolcu indirme/bindirme ve park bolgesi akisi).
class SiradakiGorev : public BT::SyncActionNode {
 public:
  SiradakiGorev(const std::string& ad, const BT::NodeConfig& ayar);
  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;
};

// YER TUTUCU: Park girisine yavas yaklasir ve giris noktasina varinca durur (park yeri algisi yok).
// Sartname: "Park Bolgesi Noktasina Ulasilmasi" (+20 puan) ve "Park Gorevini Tamamlamasi".
class ParkEt : public BT::SyncActionNode {
 public:
  ParkEt(const std::string& ad, const BT::NodeConfig& ayar);
  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;
};

// Konum kaybi, yaya veya kritik guvenlik ihlalinde araci acil durdurur ve nedenini kaydeder.
// Sartname: "Genel Guvenlik Kurallari" ve "Dinamik Engele Carpmamak".
class AcilDur : public BT::SyncActionNode {
 public:
  AcilDur(const std::string& ad, const BT::NodeConfig& ayar);
  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;
};

// Rotadan sapma algilandiginda /planlama/yeniden_planla servisini asenkron cagirir (cooldown bekleme_s).
class YenidenPlanla : public BT::SyncActionNode {
 public:
  YenidenPlanla(const std::string& ad, const BT::NodeConfig& ayar);
  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;
};

// sola_donulmez / saga_donulmez / girilmez levhalari mesafe_m icinde gorulunce
// her levha icin bir kez /planlama/yasak yayinlar.
class YasakBildir : public BT::SyncActionNode {
 public:
  YasakBildir(const std::string& ad, const BT::NodeConfig& ayar);
  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;

 private:
  struct YayinlananYasak {
    std::string tur;
    double x = 0.0;
    double y = 0.0;
  };
  std::vector<YayinlananYasak> yayinlananlar_;
};

// Takilma kurtarma: 1 kez geri vites (-0.8 m/s, direksiyon 0, 1.5 m geri) ardindan yeniden planlama.
class TakilmaKurtar : public BT::StatefulActionNode {
 public:
  TakilmaKurtar(const std::string& ad, const BT::NodeConfig& ayar);
  static BT::PortsList providedPorts();
  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override;

 private:
  BT::NodeStatus kontrolEt();
  double bas_x_ = 0.0;
  double bas_y_ = 0.0;
  double bas_t_ = 0.0;
};

// D2: park alanindan levha=="park" ve engelsiz en yakin yeri secer; yoksa FAILURE (alan dolu).
class ParkYeriSec : public BT::SyncActionNode {
 public:
  ParkYeriSec(const std::string& ad, const BT::NodeConfig& ayar);
  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;
};

// D3: secilen park yerine yavas yaklasir, gerekirse max 1 kez geri+ileri duzeltme yapar,
// durunca 4 teker kontroluyle park_sonucu (tam | eksik | uygun_degil) hesaplar.
class ParkManevrasi : public BT::StatefulActionNode {
 public:
  ParkManevrasi(const std::string& ad, const BT::NodeConfig& ayar);
  static BT::PortsList providedPorts();
  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override;

 private:
  enum class Asama { ILERLE, DUR_KONTROL, DUZELTME_GERI, GERI_DUR_BEKLE };
  BT::NodeStatus adim();
  Asama asama_ = Asama::ILERLE;
  double geri_bas_x_ = 0.0;
  double geri_bas_y_ = 0.0;
  double geri_bas_t_ = 0.0;
  double geri_dur_bas_t_ = 0.0;
};

}  // namespace mergen_davranis
