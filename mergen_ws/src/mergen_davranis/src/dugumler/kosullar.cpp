#include "mergen_davranis/dugumler/kosullar.hpp"

#include <cmath>
#include <vector>

#include "mergen_davranis/kara_tahta_anahtarlari.hpp"

namespace mergen_davranis {

namespace {

// Kara tahtadan guvenli deger okuma yardimcisi (anahtar yoksa varsayilani korur).
template <typename T>
T karaTahtadanAl(const BT::Blackboard::Ptr& bb, const char* anahtar_adi, T varsayilan) {
  T deger = std::move(varsayilan);
  if (bb) {
    bb->get(anahtar_adi, deger);
  }
  return deger;
}

// "durak" eski XML/test adini "yolcu" ile esler.
std::string gorevTuruEsle(const std::string& tur) {
  return (tur == "durak") ? std::string("yolcu") : tur;
}

// "mevcut", "yolcu" (veya "durak"), "gecis", "park_giris" veya ozel nokta adina gore on uc (front_tip)
// mesafesini cozer ve hedef_gecildi/hedef_ileri_mesafe_m izinin bu hedefe ait olup
// olmadigini bildirir. Eslesme yoksa false doner.
bool aktifHedefBilgisiBul(const BT::Blackboard::Ptr& bb,
                          const std::string& hedef,
                          double& mesafe_out,
                          bool& aktif_iz_hedefi_out) {
  aktif_iz_hedefi_out = false;
  if (!bb) return false;
  if (!karaTahtadanAl(bb, anahtar::HEDEFLER_HAZIR, false)) return false;

  int idx = karaTahtadanAl(bb, anahtar::GOREV_INDEKSI, 0);
  int toplam = karaTahtadanAl(bb, anahtar::TOPLAM_GOREV, 0);
  std::string mevcut_adi = karaTahtadanAl(bb, anahtar::MEVCUT_GOREV_ADI, std::string("yok"));
  std::string mevcut_tur = gorevTuruEsle(
      karaTahtadanAl(bb, anahtar::MEVCUT_GOREV_TURU, std::string("yok")));
  double mevcut_mesafe = karaTahtadanAl(bb, anahtar::MEVCUT_GOREV_MESAFE_M, -1.0);

  if (hedef == "mevcut") {
    if (idx < toplam && mevcut_mesafe >= 0.0) {
      mesafe_out = mevcut_mesafe;
      aktif_iz_hedefi_out = true;
      return true;
    }
    return false;
  }
  if (hedef == "yolcu" || hedef == "durak") {
    if (idx < toplam && mevcut_tur == "yolcu" && mevcut_mesafe >= 0.0) {
      mesafe_out = mevcut_mesafe;
      aktif_iz_hedefi_out = true;
      return true;
    }
    return false;
  }
  if (hedef == "gecis") {
    if (idx < toplam && mevcut_tur == "gecis" && mevcut_mesafe >= 0.0) {
      mesafe_out = mevcut_mesafe;
      aktif_iz_hedefi_out = true;
      return true;
    }
    return false;
  }
  if (hedef == "park_giris") {
    bool park_var = karaTahtadanAl(bb, anahtar::PARK_VAR, false);
    double park_mesafe = karaTahtadanAl(bb, anahtar::PARK_MESAFE_M, -1.0);
    if (park_var && park_mesafe >= 0.0) {
      mesafe_out = park_mesafe;
      aktif_iz_hedefi_out = (idx >= toplam);
      return true;
    }
    return false;
  }

  // Ozel nokta adi ile arama (or. "gorev_1", "park_1")
  if (!karaTahtadanAl(bb, anahtar::KONUM_TAZE, false)) return false;
  std::vector<GorevBilgisi> noktalar;
  if (!bb->get(anahtar::GOREV_NOKTALARI, noktalar)) return false;
  double on_x = karaTahtadanAl(bb, anahtar::ARAC_ON_X, 0.0);
  double on_y = karaTahtadanAl(bb, anahtar::ARAC_ON_Y, 0.0);
  for (const auto& g : noktalar) {
    if (g.ad == hedef && g.konum_hazir) {
      mesafe_out = std::hypot(on_x - g.x, on_y - g.y);
      aktif_iz_hedefi_out =
          (idx < toplam && g.ad == mevcut_adi) || (idx >= toplam && g.tur == "park_giris");
      return true;
    }
  }
  return false;
}

bool hedefMesafesiniBul(const BT::Blackboard::Ptr& bb,
                        const std::string& hedef,
                        double& mesafe_out) {
  bool aktif_iz = false;
  return aktifHedefBilgisiBul(bb, hedef, mesafe_out, aktif_iz);
}

}  // namespace

// --------------------------------------------------------------------------- HedefeVardiMi
HedefeVardiMi::HedefeVardiMi(const std::string& ad, const BT::NodeConfig& ayar)
    : BT::ConditionNode(ad, ayar) {}

BT::PortsList HedefeVardiMi::providedPorts() {
  return {
      BT::InputPort<std::string>("hedef", "mevcut", "Hedef secimi: mevcut|yolcu|gecis|park_giris|ad"),
      BT::InputPort<double>("tolerans_m", 1.0, "On uc varis toleransi (m), sartname +-1 m"),
  };
}

BT::NodeStatus HedefeVardiMi::tick() {
  std::string hedef = "mevcut";
  double tolerans_m = 1.0;
  if (auto h = getInput<std::string>("hedef")) hedef = h.value();
  if (auto t = getInput<double>("tolerans_m")) tolerans_m = t.value();

  double mesafe = -1.0;
  if (hedefMesafesiniBul(config().blackboard, hedef, mesafe) && mesafe <= tolerans_m) {
    return BT::NodeStatus::SUCCESS;
  }
  return BT::NodeStatus::FAILURE;
}

// --------------------------------------------------------------------------- HedefeVardiVeyaGectiMi
HedefeVardiVeyaGectiMi::HedefeVardiVeyaGectiMi(const std::string& ad, const BT::NodeConfig& ayar)
    : BT::ConditionNode(ad, ayar) {}

BT::PortsList HedefeVardiVeyaGectiMi::providedPorts() {
  return {
      BT::InputPort<std::string>("hedef", "mevcut", "Hedef secimi: mevcut|yolcu|gecis|park_giris|ad"),
      BT::InputPort<double>("tolerans_m", 1.0, "On uc varis toleransi (m), sartname +-1 m"),
      BT::InputPort<double>("varis_hiz_esigi_ms", -1.0,
                            ">=0 ise tolerans_m icinde varis yalniz |hiz| < esik iken gecerli (fren durusu erken kesmesin)"),
  };
}

BT::NodeStatus HedefeVardiVeyaGectiMi::tick() {
  std::string hedef = "mevcut";
  double tolerans_m = 1.0;
  double varis_hiz_esigi = -1.0;
  if (auto h = getInput<std::string>("hedef")) hedef = h.value();
  if (auto t = getInput<double>("tolerans_m")) tolerans_m = t.value();
  if (auto v = getInput<double>("varis_hiz_esigi_ms")) varis_hiz_esigi = v.value();

  const auto& bb = config().blackboard;
  double mesafe = -1.0;
  bool aktif_iz = false;
  if (!aktifHedefBilgisiBul(bb, hedef, mesafe, aktif_iz)) {
    return BT::NodeStatus::FAILURE;
  }
  if (mesafe <= tolerans_m) {
    if (varis_hiz_esigi < 0.0) {
      return BT::NodeStatus::SUCCESS;
    }
    double hiz = std::abs(karaTahtadanAl(bb, anahtar::HIZ_MS, 0.0));
    if (std::isfinite(hiz) && hiz < varis_hiz_esigi) {
      return BT::NodeStatus::SUCCESS;
    }
  }
  if (aktif_iz && karaTahtadanAl(bb, anahtar::HEDEF_GECILDI, false)) {
    return BT::NodeStatus::SUCCESS;
  }
  return BT::NodeStatus::FAILURE;
}

// --------------------------------------------------------------------------- FrenMesafesindeMi
FrenMesafesindeMi::FrenMesafesindeMi(const std::string& ad, const BT::NodeConfig& ayar)
    : BT::ConditionNode(ad, ayar) {}

BT::PortsList FrenMesafesindeMi::providedPorts() {
  return {
      BT::InputPort<std::string>("hedef", "mevcut", "Hedef secimi: mevcut|yolcu|gecis|park_giris|ad"),
      BT::InputPort<double>("fren_ivme_ms2", 2.0, "Fren ivmesi tahmini (m/s^2, CARLA'da olculecek)"),
      BT::InputPort<double>("pay_m", 0.0, "Fren mesafesine eklenen guvenlik payi (m)"),
  };
}

BT::NodeStatus FrenMesafesindeMi::tick() {
  std::string hedef = "mevcut";
  double fren_ivme = 2.0;
  double pay_m = 0.0;
  if (auto h = getInput<std::string>("hedef")) hedef = h.value();
  if (auto a = getInput<double>("fren_ivme_ms2")) fren_ivme = a.value();
  if (auto p = getInput<double>("pay_m")) pay_m = p.value();

  if (fren_ivme <= 0.0 || !std::isfinite(fren_ivme) || !std::isfinite(pay_m)) {
    return BT::NodeStatus::FAILURE;
  }

  const auto& bb = config().blackboard;
  double mesafe = -1.0;
  bool aktif_iz = false;
  if (!aktifHedefBilgisiBul(bb, hedef, mesafe, aktif_iz) || !aktif_iz) {
    return BT::NodeStatus::FAILURE;
  }

  double ileri_m = karaTahtadanAl(bb, anahtar::HEDEF_ILERI_MESAFE_M, sonsuzMesafe());
  double hiz = std::abs(karaTahtadanAl(bb, anahtar::HIZ_MS, 0.0));
  if (!std::isfinite(ileri_m) || !std::isfinite(hiz)) {
    return BT::NodeStatus::FAILURE;
  }

  double durma_mesafesi_m = (hiz * hiz) / (2.0 * fren_ivme) + pay_m;
  if (ileri_m >= 0.0 && ileri_m <= durma_mesafesi_m) {
    return BT::NodeStatus::SUCCESS;
  }
  return BT::NodeStatus::FAILURE;
}

// --------------------------------------------------------------------------- HedefTuru
HedefTuru::HedefTuru(const std::string& ad, const BT::NodeConfig& ayar)
    : BT::ConditionNode(ad, ayar) {}

BT::PortsList HedefTuru::providedPorts() {
  return {
      BT::InputPort<std::string>("tur", "yolcu", "Beklenen mevcut gorev turu: yolcu|gecis"),
  };
}

BT::NodeStatus HedefTuru::tick() {
  std::string istenen_tur = "yolcu";
  if (auto t = getInput<std::string>("tur")) istenen_tur = t.value();
  istenen_tur = gorevTuruEsle(istenen_tur);

  const auto& bb = config().blackboard;
  if (!karaTahtadanAl(bb, anahtar::HEDEFLER_HAZIR, false)) {
    return BT::NodeStatus::FAILURE;
  }
  int idx = karaTahtadanAl(bb, anahtar::GOREV_INDEKSI, 0);
  int toplam = karaTahtadanAl(bb, anahtar::TOPLAM_GOREV, 0);
  std::string mevcut_tur = gorevTuruEsle(
      karaTahtadanAl(bb, anahtar::MEVCUT_GOREV_TURU, std::string("yok")));
  return (idx < toplam && mevcut_tur == istenen_tur) ? BT::NodeStatus::SUCCESS
                                                     : BT::NodeStatus::FAILURE;
}

// --------------------------------------------------------------------------- HedefeYakinMi
HedefeYakinMi::HedefeYakinMi(const std::string& ad, const BT::NodeConfig& ayar)
    : BT::ConditionNode(ad, ayar) {}

BT::PortsList HedefeYakinMi::providedPorts() {
  return {
      BT::InputPort<std::string>("hedef", "mevcut", "Hedef secimi: mevcut|yolcu|gecis|park_giris|ad"),
      BT::InputPort<double>("mesafe_m", 8.0, "Yavaslama yaklasim esigi (m)"),
  };
}

BT::NodeStatus HedefeYakinMi::tick() {
  std::string hedef = "mevcut";
  double esik_m = 8.0;
  if (auto h = getInput<std::string>("hedef")) hedef = h.value();
  if (auto m = getInput<double>("mesafe_m")) esik_m = m.value();

  double mesafe = -1.0;
  if (hedefMesafesiniBul(config().blackboard, hedef, mesafe) && mesafe <= esik_m) {
    return BT::NodeStatus::SUCCESS;
  }
  return BT::NodeStatus::FAILURE;
}

// --------------------------------------------------------------------------- LevhaVarMi
LevhaVarMi::LevhaVarMi(const std::string& ad, const BT::NodeConfig& ayar)
    : BT::ConditionNode(ad, ayar) {}

BT::PortsList LevhaVarMi::providedPorts() {
  return {
      BT::InputPort<std::string>("tur", "yok", "Beklenen levha turu"),
      BT::InputPort<double>("mesafe_m", 15.0, "Levhanin etkili sayilacagi en uzak mesafe (m)"),
      BT::InputPort<double>("bekleme_sonrasi_yoksay_s", 0.0,
                            "DUR levhasi beklemesi tamamlandiktan sonra levhayi yoksayma suresi (s)"),
      BT::InputPort<std::string>("kilit_anahtari", "",
                                 "Levha gorulup durus baslayinca true yapilan kara tahta kilit anahtari"),
  };
}

BT::NodeStatus LevhaVarMi::tick() {
  std::string istenen_tur = "yok";
  double max_mesafe_m = 15.0;
  double yoksay_s = 0.0;
  std::string kilit_anahtari;
  if (auto t = getInput<std::string>("tur")) istenen_tur = t.value();
  if (auto m = getInput<double>("mesafe_m")) max_mesafe_m = m.value();
  if (auto y = getInput<double>("bekleme_sonrasi_yoksay_s")) yoksay_s = y.value();
  if (auto k = getInput<std::string>("kilit_anahtari")) kilit_anahtari = k.value();

  const auto& bb = config().blackboard;
  if (!kilit_anahtari.empty() && karaTahtadanAl(bb, kilit_anahtari.c_str(), false)) {
    return BT::NodeStatus::SUCCESS;
  }

  if (yoksay_s > 0.0) {
    double sim_t = karaTahtadanAl(bb, anahtar::ZAMAN_S, 0.0);
    double son_bekleme = karaTahtadanAl(bb, anahtar::SON_DUR_LEVHASI_BITIS_S, -1.0);
    if (son_bekleme >= 0.0 && (sim_t - son_bekleme) >= 0.0 && (sim_t - son_bekleme) < yoksay_s) {
      return BT::NodeStatus::FAILURE;
    }
  }

  std::string levha = karaTahtadanAl(bb, anahtar::LEVHA, std::string("yok"));
  double levha_mesafe = karaTahtadanAl(bb, anahtar::LEVHA_MESAFE_M, sonsuzMesafe());
  if (levha == istenen_tur && std::isfinite(levha_mesafe) &&
      levha_mesafe >= 0.0 && levha_mesafe <= max_mesafe_m) {
    if (!kilit_anahtari.empty() && bb) {
      bb->set(kilit_anahtari, true);
    }
    return BT::NodeStatus::SUCCESS;
  }
  return BT::NodeStatus::FAILURE;
}

// --------------------------------------------------------------------------- IsikKirmiziMi
IsikKirmiziMi::IsikKirmiziMi(const std::string& ad, const BT::NodeConfig& ayar)
    : BT::ConditionNode(ad, ayar) {}

BT::PortsList IsikKirmiziMi::providedPorts() {
  return {};
}

BT::NodeStatus IsikKirmiziMi::tick() {
  std::string isik = karaTahtadanAl(config().blackboard, anahtar::ISIK, std::string("yok"));
  return (isik == "kirmizi") ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
}

// --------------------------------------------------------------------------- IsikSariMi
IsikSariMi::IsikSariMi(const std::string& ad, const BT::NodeConfig& ayar)
    : BT::ConditionNode(ad, ayar) {}

BT::PortsList IsikSariMi::providedPorts() {
  return {};
}

BT::NodeStatus IsikSariMi::tick() {
  std::string isik = karaTahtadanAl(config().blackboard, anahtar::ISIK, std::string("yok"));
  return (isik == "sari") ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
}

// --------------------------------------------------------------------------- EngelYakinMi
EngelYakinMi::EngelYakinMi(const std::string& ad, const BT::NodeConfig& ayar)
    : BT::ConditionNode(ad, ayar) {}

BT::PortsList EngelYakinMi::providedPorts() {
  return {
      BT::InputPort<double>("mesafe_m", 6.0, "Engel durma mesafe esigi (m)"),
  };
}

BT::NodeStatus EngelYakinMi::tick() {
  double esik_m = 6.0;
  if (auto m = getInput<double>("mesafe_m")) esik_m = m.value();

  double engel_m = karaTahtadanAl(config().blackboard, anahtar::ENGEL_MESAFE_M, sonsuzMesafe());
  if (std::isfinite(engel_m) && engel_m >= 0.0 && engel_m <= esik_m) {
    return BT::NodeStatus::SUCCESS;
  }
  return BT::NodeStatus::FAILURE;
}

// --------------------------------------------------------------------------- YayaVarMi
YayaVarMi::YayaVarMi(const std::string& ad, const BT::NodeConfig& ayar)
    : BT::ConditionNode(ad, ayar) {}

BT::PortsList YayaVarMi::providedPorts() {
  return {};
}

BT::NodeStatus YayaVarMi::tick() {
  bool yaya = karaTahtadanAl(config().blackboard, anahtar::YAYA_VAR, false);
  return yaya ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
}

// --------------------------------------------------------------------------- KonumGuvenilirMi
KonumGuvenilirMi::KonumGuvenilirMi(const std::string& ad, const BT::NodeConfig& ayar)
    : BT::ConditionNode(ad, ayar) {}

BT::PortsList KonumGuvenilirMi::providedPorts() {
  return {
      BT::InputPort<double>("max_varyans_m2", 4.0, "En fazla x/y konum varyansi (m^2)"),
      BT::InputPort<double>("max_yaw_varyans_rad2", 0.5, "En fazla yaw varyansi (rad^2)"),
  };
}

BT::NodeStatus KonumGuvenilirMi::tick() {
  double max_xy = 4.0;
  double max_yaw = 0.5;
  if (auto v = getInput<double>("max_varyans_m2")) max_xy = v.value();
  if (auto y = getInput<double>("max_yaw_varyans_rad2")) max_yaw = y.value();

  const auto& bb = config().blackboard;
  std::string kaynak = karaTahtadanAl(bb, anahtar::KONUM_KAYNAK, std::string("yok"));
  bool gecerli_kaynak = (kaynak == "global" || kaynak == "local");
  bool taze = karaTahtadanAl(bb, anahtar::KONUM_TAZE, false);
  double v_xy = karaTahtadanAl(bb, anahtar::KONUM_VARYANS_XY, 0.0);
  double v_yaw = karaTahtadanAl(bb, anahtar::KONUM_VARYANS_YAW, 0.0);

  // Yerel EKF (odom) mutlak konum/yon almaz: kovaryansi suruklenmeyle surekli buyur (REP-105'te
  // odom kaymasi beklenen bir seydir). Bu yuzden yerel kaynakta yalniz tazelik denetlenir; varyans
  // esigi yalniz global EKF'e uygulanir. (CARLA testi 06.12: yerel yaw Q=0.06 rad^2/s -> ~8 s'de 0.5 asildi.)
  if (gecerli_kaynak && taze && kaynak == "local") {
    return BT::NodeStatus::SUCCESS;
  }
  if (gecerli_kaynak && taze && std::isfinite(v_xy) && v_xy >= 0.0 && v_xy <= max_xy &&
      std::isfinite(v_yaw) && v_yaw >= 0.0 && v_yaw <= max_yaw) {
    return BT::NodeStatus::SUCCESS;
  }
  return BT::NodeStatus::FAILURE;
}

// --------------------------------------------------------------------------- TumGorevlerBittiMi
TumGorevlerBittiMi::TumGorevlerBittiMi(const std::string& ad, const BT::NodeConfig& ayar)
    : BT::ConditionNode(ad, ayar) {}

BT::PortsList TumGorevlerBittiMi::providedPorts() {
  return {};
}

BT::NodeStatus TumGorevlerBittiMi::tick() {
  const auto& bb = config().blackboard;
  bool hazir = karaTahtadanAl(bb, anahtar::HEDEFLER_HAZIR, false);
  if (!hazir) return BT::NodeStatus::FAILURE;

  int idx = karaTahtadanAl(bb, anahtar::GOREV_INDEKSI, 0);
  int toplam = karaTahtadanAl(bb, anahtar::TOPLAM_GOREV, 0);
  return (idx >= toplam) ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
}

// --------------------------------------------------------------------------- LokalizasyonBekliyorMu
LokalizasyonBekliyorMu::LokalizasyonBekliyorMu(const std::string& ad, const BT::NodeConfig& ayar)
    : BT::ConditionNode(ad, ayar) {}

BT::PortsList LokalizasyonBekliyorMu::providedPorts() {
  return {};
}

BT::NodeStatus LokalizasyonBekliyorMu::tick() {
  std::string asama = karaTahtadanAl(config().blackboard, anahtar::LOK_ASAMA, std::string("bekleme"));
  return (asama == "bekleme") ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
}

// --------------------------------------------------------------------------- YonAraniyorMu
YonAraniyorMu::YonAraniyorMu(const std::string& ad, const BT::NodeConfig& ayar)
    : BT::ConditionNode(ad, ayar) {}

BT::PortsList YonAraniyorMu::providedPorts() {
  return {};
}

BT::NodeStatus YonAraniyorMu::tick() {
  std::string asama = karaTahtadanAl(config().blackboard, anahtar::LOK_ASAMA, std::string("bekleme"));
  return (asama == "yon_arama") ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
}

}  // namespace mergen_davranis
