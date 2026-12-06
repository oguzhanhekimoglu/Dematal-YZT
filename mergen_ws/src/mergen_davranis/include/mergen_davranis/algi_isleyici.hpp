#pragma once

#include <std_msgs/msg/header.hpp>
#include <vision_msgs/msg/detection3_d_array.hpp>

#include <string>
#include <vector>

#include "mergen_davranis/kara_tahta_anahtarlari.hpp"

namespace mergen_davranis {

struct AlgiEsikAyarlari {
  double min_score = 0.5;
  double isik_yanal_sinir_m = 1.75;
  double levha_yanal_sinir_m = 3.5;
  double engel_yanal_sinir_m = 1.75;
  double zaman_asimi_s = 1.0;
};

struct IsikAlgiSonucu {
  bool taze = false;
  bool gecerli = false;
  std::string isik = "yok";
  double mesafe_m = sonsuzMesafe();
  double x = 0.0;
  double y = 0.0;
  double score = 0.0;
};

struct LevhaAlgiSonucu {
  bool taze = false;
  bool gecerli = false;
  std::string levha = "yok";
  double mesafe_m = sonsuzMesafe();
  double x = 0.0;
  double y = 0.0;
  double score = 0.0;
};

struct EngelAlgiSonucu {
  bool taze = false;
  bool dinamik_var = false;
  std::string dinamik_tur = "yok";
  double dinamik_mesafe_m = sonsuzMesafe();
  bool statik_var = false;
  double statik_mesafe_m = sonsuzMesafe();
  double en_yakin_mesafe_m = sonsuzMesafe();
};

// Header zaman damgasini saniye cinsinden dondurur; damga yoksa (0,0) -1.0 doner.
double mesajDamgaSaniye(const std_msgs::msg::Header& header);

// Algi mesajinin sim_zaman_s'e gore zaman asimina ugrayip ugramadigini kontrol eder.
bool algiTazeMi(double sim_zaman_s, double msg_zaman_s, double zaman_asimi_s);

// /algi/isiklar (vision_msgs/Detection3DArray, base_link) icinden yolumuzdaki en yakin isigi secer.
IsikAlgiSonucu isikTespitiSec(const vision_msgs::msg::Detection3DArray& msg,
                               double on_uc_m,
                               const AlgiEsikAyarlari& ayar,
                               double sim_zaman_s);

// /algi/levhalar (vision_msgs/Detection3DArray, base_link) icinden yolumuzdaki en yakin levhayi secer.
LevhaAlgiSonucu levhaTespitiSec(const vision_msgs::msg::Detection3DArray& msg,
                                 double on_uc_m,
                                 const AlgiEsikAyarlari& ayar,
                                 double sim_zaman_s);

// Detection3D.id icinden istege bagli hiz (m/s) degerini ('v=...' veya 'vx=...,vy=...') cozer.
bool engelHizCoz(const std::string& det_id, double& hiz_out);

// /algi/engeller (vision_msgs/Detection3DArray, base_link) icinden yolumuzdaki en yakin
// dinamik (yaya/arac) ve statik/bilinmeyen engelleri secer.
EngelAlgiSonucu engelTespitiSec(const vision_msgs::msg::Detection3DArray& msg,
                                 double on_uc_m,
                                 const AlgiEsikAyarlari& ayar,
                                 double sim_zaman_s);

// Uzerinde gidilen yerel yol (yoksa kuresel yol, yoksa base_link duz koridoru) uzerinde
// |yanal| < koridor_yari_genislik_m icindeki en yakin statik engel mesafesini (m) dondurur.
double yerelKoridordaStatikEngelSec(const vision_msgs::msg::Detection3DArray& msg,
                                    double on_uc_m,
                                    const std::vector<PlanNoktasi>& aktif_yol,
                                    double arac_x,
                                    double arac_y,
                                    double arac_yaw,
                                    double koridor_yari_genislik_m,
                                    const AlgiEsikAyarlari& ayar,
                                    double sim_zaman_s);

// C3: Yol kapali iken statik engele fren mesafesi (v^2/(2a) + pay_m) icinde durulup durulmayacagi.
bool statikEngelKapaliDurmaliMi(double mesafe_m,
                                 double hiz_ms,
                                 double fren_ivme_ms2 = 2.0,
                                 double pay_m = 1.5);

// B3: Sari isikta mevcut hiz ve max fren ivmesiyle durma cizgisinden once durulamiyorsa true (gec).
bool sariIkilemGecilmeliMi(double mesafe_m, double hiz_ms, double max_fren_ivme_ms2 = 3.0);

// B3: Kirmizi/sari isikta hedef durma noktasina (2.5 m) yumusak fren hiz profili (m/s).
double isikYavaslamaHizSiniri(double mesafe_m,
                              double hedef_mesafe_m = 2.5,
                              double konfor_ivme_ms2 = 1.5);

// B3: Kirmizi/sari isikta tam durus komutu verilip verilmeyecegini belirler.
// Mesafe bilinmiyorsa (inf) eski davranis geregi true doner.
bool isikDurmaliMi(const std::string& isik,
                   double mesafe_m,
                   double hiz_ms,
                   const std::string& beklenen,
                   double hedef_mesafe_m = 2.5,
                   double dur_pencere_m = 5.0,
                   double max_fren_ivme_ms2 = 3.0);

// C2b: Dinamik engel icin durma esigi (v^2 / (2a) + pay_m).
double dinamikEngelDurmaEsigiM(double hiz_ms, double fren_ivme_ms2 = 2.0, double pay_m = 3.0);

// C2b: Dinamik engele carpmayacak guvenli yaklasim hizi (m/s).
double dinamikEngelGuvenliHiz(double mesafe_m, double pay_m = 3.0, double konfor_ivme_ms2 = 1.0);

// B3: Kirmizi/sari isikta durduktan sonra yesile donunce harekete gecis suresini olcer.
class YesilKalkisOlcer {
 public:
  struct Durum {
    bool olcum_tamam = false;
    double son_komut_gecikme_s = -1.0;
    double son_kalkis_s = -1.0;
  };

  Durum guncelle(double sim_zaman_s,
                 const std::string& aktif_isik,
                 const std::string& komut_mod,
                 double komut_hiz,
                 const std::string& komut_neden,
                 double arac_hiz_ms);

  double sonKalkisS() const { return son_kalkis_s_; }
  double sonKomutGecikmeS() const { return son_komut_gecikme_s_; }

 private:
  std::string onceki_isik_ = "yok";
  bool isikte_durdu_ = false;
  bool olculuyor_ = false;
  double yesil_donus_s_ = -1.0;
  double komut_gecikme_s_ = -1.0;
  double son_komut_gecikme_s_ = -1.0;
  double son_kalkis_s_ = -1.0;
};

}  // namespace mergen_davranis
