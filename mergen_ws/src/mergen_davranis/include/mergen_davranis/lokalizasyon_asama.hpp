#pragma once

#include <string>

namespace mergen_davranis {

// DunyaDurumu ve birim testler icin ROS'tan bagimsiz odometri anlik kaydi.
struct OdometriDurumu {
  bool alindi = false;
  double son_zaman_s = -1.0;
  double x = 0.0;
  double y = 0.0;
  double yaw = 0.0;
  double hiz_x = 0.0;
  double varyans_xy = 0.0;
  double varyans_yaw = 0.0;
};

// Baslangic asamasi (bekleme -> yon_arama -> hazir) ve konum kaynagi secimi.
// Pure C++ olarak ayrilmistir; hem DunyaDurumu hem ROS'suz GTest kullanabilir.
class LokalizasyonTakibi {
 public:
  struct Ayarlar {
    double baslangic_bekleme_s = 12.0;
    bool gps_kullan = true;
  };

  struct Sonuc {
    std::string lok_asama = "bekleme";     // "bekleme" | "yon_arama" | "hazir"
    std::string konum_kaynak = "yok";      // "global" | "local" | "yok"
    bool konum_taze = false;
    OdometriDurumu aktif_odom;
  };

  LokalizasyonTakibi() = default;
  explicit LokalizasyonTakibi(const Ayarlar& ayarlar);

  // /odometry/gps'ten en az bir mesaj geldiginde cagrilir (navsat datum kuruldu).
  void datumKuruldu();
  bool datumKurulduMu() const { return gps_datum_kuruldu_; }
  double durarakGecenSure() const { return durarak_gecen_s_; }

  // Sim saati, tazelik ve hiz bilgisine gore lok_asama ile aktif konum kaynagini uretir.
  Sonuc guncelle(double sim_zaman_s,
                 bool global_taze,
                 const OdometriDurumu& global_odom,
                 bool local_taze,
                 const OdometriDurumu& local_odom,
                 bool kopru_taze,
                 double kopru_hiz_ms);

 private:
  Ayarlar ayarlar_;
  bool ilk_konum_alindi_ = false;
  double durarak_gecen_s_ = 0.0;
  double son_zaman_s_ = -1.0;
  bool bekleme_tamam_ = false;
  bool gps_datum_kuruldu_ = false;
};

}  // namespace mergen_davranis
