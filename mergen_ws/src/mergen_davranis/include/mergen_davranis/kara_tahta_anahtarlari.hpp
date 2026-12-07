#pragma once

#include <functional>
#include <limits>
#include <string>
#include <vector>

namespace mergen_davranis {

// Kara tahta (blackboard) anahtarlari.
// Tum dugumler ve DunyaDurumu bu sabitleri kullanir.
namespace anahtar {

// Zaman (sim veya ROS saati, saniye)
inline constexpr const char* ZAMAN_S = "zaman_s";

// Konum ve hiz
inline constexpr const char* LOK_ASAMA = "lok_asama";  // "bekleme" | "yon_arama" | "hazir"
inline constexpr const char* KONUM_TAZE = "konum_taze";
inline constexpr const char* KONUM_KAYNAK = "konum_kaynak";  // "global" | "local" | "yok"
inline constexpr const char* KONUM_VARYANS_XY = "konum_varyans_xy";
inline constexpr const char* KONUM_VARYANS_YAW = "konum_varyans_yaw";
inline constexpr const char* ARAC_X = "arac_x";
inline constexpr const char* ARAC_Y = "arac_y";
inline constexpr const char* ARAC_YAW = "arac_yaw";
inline constexpr const char* ARAC_ON_X = "arac_on_x";
inline constexpr const char* ARAC_ON_Y = "arac_on_y";
inline constexpr const char* HIZ_MS = "hiz_ms";
inline constexpr const char* KOPRU_MOD = "kopru_mod";

// Gorev ve hedefler
inline constexpr const char* HEDEFLER_HAZIR = "hedefler_hazir";
inline constexpr const char* GOREV_INDEKSI = "gorev_indeksi";
inline constexpr const char* TOPLAM_GOREV = "toplam_gorev";
inline constexpr const char* MEVCUT_GOREV_ADI = "mevcut_gorev_adi";
inline constexpr const char* MEVCUT_GOREV_TURU = "mevcut_gorev_turu";  // "yolcu" | "gecis" | "yok"
inline constexpr const char* MEVCUT_GOREV_MESAFE_M = "mevcut_gorev_mesafe_m";
inline constexpr const char* PARK_VAR = "park_var";
inline constexpr const char* PARK_MESAFE_M = "park_mesafe_m";
inline constexpr const char* GOREV_NOKTALARI = "gorev_noktalari";

// Hedefe yaklasma ve gecme izi (DunyaDurumu gunceller, SiradakiGorev sifirlar)
inline constexpr const char* HEDEF_GECILDI = "hedef_gecildi";
inline constexpr const char* HEDEF_KACIRILDI = "hedef_kacirildi";
inline constexpr const char* HEDEF_EN_YAKIN_M = "hedef_en_yakin_m";
inline constexpr const char* HEDEF_ILERI_MESAFE_M = "hedef_ileri_mesafe_m";
inline constexpr const char* HEDEF_YANAL_MESAFE_M = "hedef_yanal_mesafe_m";
inline constexpr const char* YANAL_SINIR_M = "yanal_sinir_m";
inline constexpr const char* GECIS_YANAL_SINIR_M = "gecis_yanal_sinir_m";

// Son tamamlanan durak gorevi sonucu (SonucuKaydet yazar, /karar/durum yayinlar)
inline constexpr const char* SON_GOREV_VAR = "son_gorev_var";
inline constexpr const char* SON_GOREV_ADI = "son_gorev_adi";
inline constexpr const char* SON_GOREV_DURUS_MESAFE_M = "son_gorev_durus_mesafe_m";
inline constexpr const char* SON_GOREV_ILERI_MESAFE_M = "son_gorev_ileri_mesafe_m";
inline constexpr const char* SON_GOREV_YANAL_MESAFE_M = "son_gorev_yanal_mesafe_m";
inline constexpr const char* SON_GOREV_TOLERANS_ICINDE = "son_gorev_tolerans_icinde";
inline constexpr const char* SON_GOREV_DURUM = "son_gorev_durum";  // "tamamlandi" | "kacirildi"
inline constexpr const char* SON_GOREV_PUAN = "son_gorev_puan";
inline constexpr const char* SON_GOREV_KAYIT_SAYACI = "son_gorev_kayit_sayaci";

// Algi girdileri (zaman asimi uygulanmis)
inline constexpr const char* LEVHA = "levha";
inline constexpr const char* LEVHA_MESAFE_M = "levha_mesafe_m";
inline constexpr const char* ISIK = "isik";
inline constexpr const char* ISIK_MESAFE_M = "isik_mesafe_m";
inline constexpr const char* SON_YESIL_KALKIS_S = "son_yesil_kalkis_s";
inline constexpr const char* ENGEL_MESAFE_M = "engel_mesafe_m";
inline constexpr const char* DINAMIK_ENGEL_VAR = "dinamik_engel_var";
inline constexpr const char* DINAMIK_ENGEL_TUR = "dinamik_engel_tur";  // "yaya" | "arac" | "yok"
inline constexpr const char* DINAMIK_ENGEL_MESAFE_M = "dinamik_engel_mesafe_m";
inline constexpr const char* STATIK_ENGEL_MESAFE_M = "statik_engel_mesafe_m";
inline constexpr const char* STATIK_KORIDOR_ETKIN = "statik_koridor_etkin";
inline constexpr const char* STATIK_KORIDOR_ENGEL_MESAFE_M = "statik_koridor_engel_mesafe_m";
inline constexpr const char* YAYA_VAR = "yaya_var";

// Yerel planlama (/plan_yerel ve /planlama/yerel_durum)
inline constexpr const char* YEREL_DURUM = "yerel_durum";  // "serbest" | "sakiniyor" | "kapali"
inline constexpr const char* YEREL_TARAF = "yerel_taraf";  // "yok" | "sol" | "sag"
inline constexpr const char* YEREL_KAYDIRMA_M = "yerel_kaydirma_m";
inline constexpr const char* YEREL_ENGEL_S_M = "yerel_engel_s_m";
inline constexpr const char* YEREL_PLAN_HAZIR = "yerel_plan_hazir";
inline constexpr const char* YEREL_PLAN_NOKTALARI = "yerel_plan_noktalari";

// Takilma algilama ve kurtarma
inline constexpr const char* TAKILMA_SAYISI = "takilma_sayisi";
inline constexpr const char* KURTARMA_YAPILDI = "kurtarma_yapildi";
inline constexpr const char* TAKILMA_AKTIF = "takilma_aktif";
inline constexpr const char* TAKILMA_KILIT = "takilma_kilit";

// Planlama, rotadan sapma ve yasak bildirimi
inline constexpr const char* PLAN_HAZIR = "plan_hazir";
inline constexpr const char* PLAN_NOKTALARI = "plan_noktalari";
inline constexpr const char* PLAN_SURUM = "plan_surum";
inline constexpr const char* PLAN_YANAL_MESAFE_M = "plan_yanal_mesafe_m";
inline constexpr const char* PLAN_YON_FARK_DEG = "plan_yon_fark_deg";

inline constexpr const char* YENIDEN_PLAN_ISTEK_CB = "yeniden_plan_istek_cb";
inline constexpr const char* YENIDEN_PLAN_BEKLEME_DEVAM = "yeniden_plan_bekleme_devam";
inline constexpr const char* YENIDEN_PLAN_SAYISI = "yeniden_plan_sayisi";
inline constexpr const char* SON_YENIDEN_PLAN_ZAMAN_S = "son_yeniden_plan_zaman_s";
inline constexpr const char* SON_YENIDEN_PLAN_BASARILI = "son_yeniden_plan_basarili";
inline constexpr const char* SON_YENIDEN_PLAN_MESAJ = "son_yeniden_plan_mesaj";
inline constexpr const char* SON_YENIDEN_PLAN_TETIK_S = "son_yeniden_plan_tetik_s";

inline constexpr const char* YASAK_YAYINLA_CB = "yasak_yayinla_cb";
inline constexpr const char* YAYINLANAN_YASAK_SAYISI = "yayinlanan_yasak_sayisi";
inline constexpr const char* SON_GIRILMEZ_YASAK_ZAMAN_S = "son_girilmez_yasak_zaman_s";
inline constexpr const char* SON_GIRILMEZ_YASAK_PLAN_SURUM = "son_girilmez_yasak_plan_surum";

// Surus parametreleri ve hiz siniri
inline constexpr const char* SURUS_MODU_ISTENEN = "surus_modu_istenen";  // "waypoint" | "hibrit"
inline constexpr const char* HIZ_SINIRI_MS = "hiz_siniri_ms";
inline constexpr const char* SON_BEKLEME_BITIS_S = "son_bekleme_bitis_s";
inline constexpr const char* SON_DUR_LEVHASI_BITIS_S = "son_dur_levhasi_bitis_s";
inline constexpr const char* DUR_LEVHASI_KILIT = "dur_levhasi_kilit";

// Eylem ciktilari (davranis agacindan kopruye / /karar/komut'a)
inline constexpr const char* KOMUT_MOD = "komut_mod";        // "waypoint" | "hibrit" | "dur" | "geri"
inline constexpr const char* KOMUT_HIZ = "komut_hiz";        // m/s
inline constexpr const char* KOMUT_NEDEN = "komut_neden";    // okunabilir sebep
inline constexpr const char* ETKIN_EYLEM = "etkin_eylem";    // son calisan eylem adi
inline constexpr const char* ETKIN_DUGUM = "etkin_dugum";    // dugum fullPath
inline constexpr const char* PARK_TAMAMLANDI = "park_tamamlandi";

// Arac olculeri ve park (D2-D3)
inline constexpr const char* ARAC_ON_UC_M = "arac_on_uc_m";
inline constexpr const char* ARAC_DINGIL_M = "arac_dingil_m";
inline constexpr const char* ARAC_UZUNLUK_M = "arac_uzunluk_m";
inline constexpr const char* ARAC_GENISLIK_M = "arac_genislik_m";
inline constexpr const char* ARAC_IZ_M = "arac_iz_m";
inline constexpr const char* ENGEL_KUTULARI = "engel_kutulari";
inline constexpr const char* PARK_YERLERI_HAZIR = "park_yerleri_hazir";
inline constexpr const char* PARK_YERLERI = "park_yerleri";
inline constexpr const char* PARK_GIRIS_ULASILDI = "park_giris_ulasildi";
inline constexpr const char* PARK_GIRIS_ZAMANI_S = "park_giris_zamani_s";
inline constexpr const char* PARK_AKTIF = "park_aktif";
inline constexpr const char* PARK_SECILI_ID = "park_secili_id";
inline constexpr const char* PARK_YERI = "park_yeri";
inline constexpr const char* PARK_DURUM = "park_durum";
inline constexpr const char* PARK_SONUCU = "park_sonucu";
inline constexpr const char* PARK_PUAN = "park_puan";
inline constexpr const char* PARK_ICERDE_TEKER = "park_icerde_teker";
inline constexpr const char* PARK_DOLU_YERLER = "park_dolu_yerler";
inline constexpr const char* PARK_DUZELTME_YAPILDI = "park_duzeltme_yapildi";
inline constexpr const char* PARK_PLANI_ISTENDI_ID = "park_plani_istendi_id";
inline constexpr const char* PARK_PLANI_ISTEK_CB = "park_plani_istek_cb";

}  // namespace anahtar

// Tek bir GEOJSON / /goals gorev noktasi ozeti (kara tahtada tasinir)
struct GorevBilgisi {
  std::string ad;
  std::string tur;  // "yolcu" | "gecis" | "park_giris" | "park_alani" | "start" | "datum"
  double x = 0.0;
  double y = 0.0;
  bool konum_hazir = false;
};

// /plan uzerindeki bir poz (map cercevesinde)
struct PlanNoktasi {
  double x = 0.0;
  double y = 0.0;
  double yaw = 0.0;
  bool yaw_var = false;
};

using YenidenPlanIstekCb = std::function<bool(double sim_zaman_s)>;
using YasakYayinlaCb = std::function<void(const std::string& tur, double x, double y)>;
using ParkPlaniIstekCb = std::function<void(int yer_id)>;

inline double sonsuzMesafe() {
  return std::numeric_limits<double>::infinity();
}

}  // namespace mergen_davranis
