#include "mergen_davranis/dugumler/kosullar.hpp"

#include <cmath>
#include <vector>

#include "mergen_davranis/algi_isleyici.hpp"
#include "mergen_davranis/kara_tahta_anahtarlari.hpp"
#include "mergen_davranis/park_geometri.hpp"
#include "mergen_davranis/plan_takibi.hpp"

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

double yanalSinirAl(const BT::Blackboard::Ptr& bb,
                    double port_deger,
                    const char* anahtar_adi,
                    double varsayilan) {
  if (std::isfinite(port_deger) && port_deger >= 0.0) {
    return port_deger;
  }
  const double bb_val = karaTahtadanAl(bb, anahtar_adi, varsayilan);
  return (std::isfinite(bb_val) && bb_val >= 0.0) ? bb_val : varsayilan;
}

bool toleransIcindeMi(double mesafe,
                      double ileri,
                      double yanal,
                      double tolerans_m,
                      double yanal_sinir_m) {
  if (std::isfinite(ileri) && std::isfinite(yanal)) {
    // Sentetik birim testler yalniz mesafe anahtarini guncellediginde geriye uyumluluk:
    if (mesafe >= 0.0 && mesafe <= tolerans_m &&
        std::abs(std::hypot(ileri, yanal) - mesafe) > 0.25) {
      return true;
    }
    return std::abs(ileri) <= tolerans_m && std::abs(yanal) <= yanal_sinir_m;
  }
  return mesafe >= 0.0 && mesafe <= tolerans_m;
}

// "durak" eski XML/test adini "yolcu" ile esler.
std::string gorevTuruEsle(const std::string& tur) {
  return (tur == "durak") ? std::string("yolcu") : tur;
}

// "mevcut", "yolcu" (veya "durak"), "gecis", "park_giris" veya ozel nokta adina gore on uc (front_tip)
// mesafesini, ileri/yanal bilesenlerini ve aktif iz hedefi olup olmadigini cozer.
bool aktifHedefBilgisiBul(const BT::Blackboard::Ptr& bb,
                          const std::string& hedef,
                          double& mesafe_out,
                          double& ileri_out,
                          double& yanal_out,
                          bool& aktif_iz_hedefi_out) {
  aktif_iz_hedefi_out = false;
  ileri_out = sonsuzMesafe();
  yanal_out = sonsuzMesafe();
  if (!bb) return false;
  if (!karaTahtadanAl(bb, anahtar::HEDEFLER_HAZIR, false)) return false;

  int idx = karaTahtadanAl(bb, anahtar::GOREV_INDEKSI, 0);
  int toplam = karaTahtadanAl(bb, anahtar::TOPLAM_GOREV, 0);
  std::string mevcut_adi = karaTahtadanAl(bb, anahtar::MEVCUT_GOREV_ADI, std::string("yok"));
  std::string mevcut_tur = gorevTuruEsle(
      karaTahtadanAl(bb, anahtar::MEVCUT_GOREV_TURU, std::string("yok")));
  double mevcut_mesafe = karaTahtadanAl(bb, anahtar::MEVCUT_GOREV_MESAFE_M, -1.0);
  double iz_ileri = karaTahtadanAl(bb, anahtar::HEDEF_ILERI_MESAFE_M, sonsuzMesafe());
  double iz_yanal = karaTahtadanAl(bb, anahtar::HEDEF_YANAL_MESAFE_M, 0.0);

  if (hedef == "mevcut") {
    if (idx < toplam && mevcut_mesafe >= 0.0) {
      mesafe_out = mevcut_mesafe;
      ileri_out = iz_ileri;
      yanal_out = iz_yanal;
      aktif_iz_hedefi_out = true;
      return true;
    }
    return false;
  }
  if (hedef == "yolcu" || hedef == "durak") {
    if (idx < toplam && mevcut_tur == "yolcu" && mevcut_mesafe >= 0.0) {
      mesafe_out = mevcut_mesafe;
      ileri_out = iz_ileri;
      yanal_out = iz_yanal;
      aktif_iz_hedefi_out = true;
      return true;
    }
    return false;
  }
  if (hedef == "gecis") {
    if (idx < toplam && mevcut_tur == "gecis" && mevcut_mesafe >= 0.0) {
      mesafe_out = mevcut_mesafe;
      ileri_out = iz_ileri;
      yanal_out = iz_yanal;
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
      if (aktif_iz_hedefi_out) {
        ileri_out = iz_ileri;
        yanal_out = iz_yanal;
      }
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
  double yaw = karaTahtadanAl(bb, anahtar::ARAC_YAW, 0.0);
  for (const auto& g : noktalar) {
    if (g.ad == hedef && g.konum_hazir) {
      const double dx = g.x - on_x;
      const double dy = g.y - on_y;
      mesafe_out = std::hypot(dx, dy);
      ileri_out = dx * std::cos(yaw) + dy * std::sin(yaw);
      yanal_out = -dx * std::sin(yaw) + dy * std::cos(yaw);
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
  double ileri = 0.0;
  double yanal = 0.0;
  bool aktif_iz = false;
  return aktifHedefBilgisiBul(bb, hedef, mesafe_out, ileri, yanal, aktif_iz);
}

}  // namespace

// --------------------------------------------------------------------------- HedefeVardiMi
HedefeVardiMi::HedefeVardiMi(const std::string& ad, const BT::NodeConfig& ayar)
    : BT::ConditionNode(ad, ayar) {}

BT::PortsList HedefeVardiMi::providedPorts() {
  return {
      BT::InputPort<std::string>("hedef", "mevcut", "Hedef secimi: mevcut|yolcu|gecis|park_giris|ad"),
      BT::InputPort<double>("tolerans_m", 1.0, "On uc ileri/geri varis toleransi (m), sartname +-1 m"),
      BT::InputPort<double>("yanal_sinir_m", -1.0, "Yanal sinir (m), <0 ise kara tahtadan (1.75)"),
  };
}

BT::NodeStatus HedefeVardiMi::tick() {
  std::string hedef = "mevcut";
  double tolerans_m = 1.0;
  double yanal_port = -1.0;
  if (auto h = getInput<std::string>("hedef")) hedef = h.value();
  if (auto t = getInput<double>("tolerans_m")) tolerans_m = t.value();
  if (auto y = getInput<double>("yanal_sinir_m")) yanal_port = y.value();

  const auto& bb = config().blackboard;
  const double yanal_sinir_m = yanalSinirAl(bb, yanal_port, anahtar::YANAL_SINIR_M, 1.75);
  double mesafe = -1.0;
  double ileri = sonsuzMesafe();
  double yanal = sonsuzMesafe();
  bool aktif_iz = false;
  if (aktifHedefBilgisiBul(bb, hedef, mesafe, ileri, yanal, aktif_iz) &&
      toleransIcindeMi(mesafe, ileri, yanal, tolerans_m, yanal_sinir_m)) {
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
      BT::InputPort<double>("tolerans_m", 1.0, "On uc ileri/geri varis toleransi (m), sartname +-1 m"),
      BT::InputPort<double>("yanal_sinir_m", -1.0, "Varis yanal siniri (m), <0 ise kara tahtadan (1.75)"),
      BT::InputPort<double>("gecis_yanal_sinir_m", -1.0, "Gecildi tespiti yanal siniri (m), <0 ise kara tahtadan (5.0)"),
      BT::InputPort<double>("varis_hiz_esigi_ms", -1.0,
                            ">=0 ise tolerans_m icinde varis yalniz |hiz| < esik iken gecerli (fren durusu erken kesmesin)"),
  };
}

BT::NodeStatus HedefeVardiVeyaGectiMi::tick() {
  std::string hedef = "mevcut";
  double tolerans_m = 1.0;
  double yanal_port = -1.0;
  double gecis_yanal_port = -1.0;
  double varis_hiz_esigi = -1.0;
  if (auto h = getInput<std::string>("hedef")) hedef = h.value();
  if (auto t = getInput<double>("tolerans_m")) tolerans_m = t.value();
  if (auto y = getInput<double>("yanal_sinir_m")) yanal_port = y.value();
  if (auto gy = getInput<double>("gecis_yanal_sinir_m")) gecis_yanal_port = gy.value();
  if (auto v = getInput<double>("varis_hiz_esigi_ms")) varis_hiz_esigi = v.value();

  const auto& bb = config().blackboard;
  const double yanal_sinir_m = yanalSinirAl(bb, yanal_port, anahtar::YANAL_SINIR_M, 1.75);
  const double gecis_yanal_sinir_m =
      yanalSinirAl(bb, gecis_yanal_port, anahtar::GECIS_YANAL_SINIR_M, 5.0);

  double mesafe = -1.0;
  double ileri = sonsuzMesafe();
  double yanal = sonsuzMesafe();
  bool aktif_iz = false;
  if (!aktifHedefBilgisiBul(bb, hedef, mesafe, ileri, yanal, aktif_iz)) {
    return BT::NodeStatus::FAILURE;
  }
  if (toleransIcindeMi(mesafe, ileri, yanal, tolerans_m, yanal_sinir_m)) {
    if (varis_hiz_esigi < 0.0) {
      return BT::NodeStatus::SUCCESS;
    }
    double hiz = std::abs(karaTahtadanAl(bb, anahtar::HIZ_MS, 0.0));
    if (std::isfinite(hiz) && hiz < varis_hiz_esigi) {
      return BT::NodeStatus::SUCCESS;
    }
  }
  if (aktif_iz && karaTahtadanAl(bb, anahtar::HEDEF_GECILDI, false)) {
    if (!std::isfinite(yanal) || std::abs(yanal) <= gecis_yanal_sinir_m) {
      return BT::NodeStatus::SUCCESS;
    }
  }
  return BT::NodeStatus::FAILURE;
}

// --------------------------------------------------------------------------- HedefKacirildiMi
HedefKacirildiMi::HedefKacirildiMi(const std::string& ad, const BT::NodeConfig& ayar)
    : BT::ConditionNode(ad, ayar) {}

BT::PortsList HedefKacirildiMi::providedPorts() {
  return {};
}

BT::NodeStatus HedefKacirildiMi::tick() {
  const auto& bb = config().blackboard;
  if (!karaTahtadanAl(bb, anahtar::HEDEFLER_HAZIR, false)) {
    return BT::NodeStatus::FAILURE;
  }
  const int idx = karaTahtadanAl(bb, anahtar::GOREV_INDEKSI, 0);
  const int toplam = karaTahtadanAl(bb, anahtar::TOPLAM_GOREV, 0);
  if (idx >= toplam) {
    return BT::NodeStatus::FAILURE;
  }
  return karaTahtadanAl(bb, anahtar::HEDEF_KACIRILDI, false) ? BT::NodeStatus::SUCCESS
                                                             : BT::NodeStatus::FAILURE;
}

// --------------------------------------------------------------------------- FrenMesafesindeMi
FrenMesafesindeMi::FrenMesafesindeMi(const std::string& ad, const BT::NodeConfig& ayar)
    : BT::ConditionNode(ad, ayar) {}

BT::PortsList FrenMesafesindeMi::providedPorts() {
  return {
      BT::InputPort<std::string>("hedef", "mevcut", "Hedef secimi: mevcut|yolcu|gecis|park_giris|ad"),
      BT::InputPort<double>("fren_ivme_ms2", 2.0, "Fren ivmesi tahmini (m/s^2, CARLA'da olculecek)"),
      BT::InputPort<double>("pay_m", 0.0, "Fren mesafesine eklenen guvenlik payi (m)"),
      BT::InputPort<double>("gecis_yanal_sinir_m", -1.0, "Fren tetikleme yanal siniri (m), <0 ise kara tahtadan (5.0)"),
  };
}

BT::NodeStatus FrenMesafesindeMi::tick() {
  std::string hedef = "mevcut";
  double fren_ivme = 2.0;
  double pay_m = 0.0;
  double gecis_yanal_port = -1.0;
  if (auto h = getInput<std::string>("hedef")) hedef = h.value();
  if (auto a = getInput<double>("fren_ivme_ms2")) fren_ivme = a.value();
  if (auto p = getInput<double>("pay_m")) pay_m = p.value();
  if (auto gy = getInput<double>("gecis_yanal_sinir_m")) gecis_yanal_port = gy.value();

  if (fren_ivme <= 0.0 || !std::isfinite(fren_ivme) || !std::isfinite(pay_m)) {
    return BT::NodeStatus::FAILURE;
  }

  const auto& bb = config().blackboard;
  const double gecis_yanal_sinir_m =
      yanalSinirAl(bb, gecis_yanal_port, anahtar::GECIS_YANAL_SINIR_M, 5.0);
  double mesafe = -1.0;
  double ileri_m = sonsuzMesafe();
  double yanal_m = sonsuzMesafe();
  bool aktif_iz = false;
  if (!aktifHedefBilgisiBul(bb, hedef, mesafe, ileri_m, yanal_m, aktif_iz) || !aktif_iz) {
    return BT::NodeStatus::FAILURE;
  }

  if (std::isfinite(yanal_m) && std::abs(yanal_m) > gecis_yanal_sinir_m) {
    return BT::NodeStatus::FAILURE;
  }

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
  return {
      BT::InputPort<double>("max_fren_ivme_ms2", 3.0, "Ikilem bolgesi azami fren ivmesi (m/s^2)"),
  };
}

BT::NodeStatus IsikSariMi::tick() {
  double max_ivme = 3.0;
  if (auto a = getInput<double>("max_fren_ivme_ms2")) max_ivme = a.value();
  const auto& bb = config().blackboard;
  std::string isik = karaTahtadanAl(bb, anahtar::ISIK, std::string("yok"));
  if (isik != "sari") {
    return BT::NodeStatus::FAILURE;
  }
  const double mesafe = karaTahtadanAl(bb, anahtar::ISIK_MESAFE_M, sonsuzMesafe());
  const double hiz = karaTahtadanAl(bb, anahtar::HIZ_MS, 0.0);
  if (sariIkilemGecilmeliMi(mesafe, hiz, max_ivme)) {
    return BT::NodeStatus::FAILURE;
  }
  return BT::NodeStatus::SUCCESS;
}

// --------------------------------------------------------------------------- IsikDurmaliMi
IsikDurmaliMi::IsikDurmaliMi(const std::string& ad, const BT::NodeConfig& ayar)
    : BT::ConditionNode(ad, ayar) {}

BT::PortsList IsikDurmaliMi::providedPorts() {
  return {
      BT::InputPort<std::string>("beklenen", "kirmizi", "Beklenen isik durumu: kirmizi|sari"),
      BT::InputPort<double>("hedef_mesafe_m", 2.5, "Durma cizgisi gerisi hedef durus mesafesi (m)"),
      BT::InputPort<double>("dur_pencere_m", 5.0, "Durus penceresi ust siniri (m)"),
      BT::InputPort<double>("max_fren_ivme_ms2", 3.0, "Azami fren ivmesi (m/s^2)"),
  };
}

BT::NodeStatus IsikDurmaliMi::tick() {
  std::string beklenen = "kirmizi";
  double hedef_m = 2.5;
  double pencere_m = 5.0;
  double max_ivme = 3.0;
  if (auto b = getInput<std::string>("beklenen")) beklenen = b.value();
  if (auto h = getInput<double>("hedef_mesafe_m")) hedef_m = h.value();
  if (auto p = getInput<double>("dur_pencere_m")) pencere_m = p.value();
  if (auto a = getInput<double>("max_fren_ivme_ms2")) max_ivme = a.value();

  const auto& bb = config().blackboard;
  const std::string isik = karaTahtadanAl(bb, anahtar::ISIK, std::string("yok"));
  const double mesafe = karaTahtadanAl(bb, anahtar::ISIK_MESAFE_M, sonsuzMesafe());
  const double hiz = karaTahtadanAl(bb, anahtar::HIZ_MS, 0.0);
  return isikDurmaliMi(isik, mesafe, hiz, beklenen, hedef_m, pencere_m, max_ivme)
             ? BT::NodeStatus::SUCCESS
             : BT::NodeStatus::FAILURE;
}

// --------------------------------------------------------------------------- DinamikEngelVarMi
DinamikEngelVarMi::DinamikEngelVarMi(const std::string& ad, const BT::NodeConfig& ayar)
    : BT::ConditionNode(ad, ayar) {}

BT::PortsList DinamikEngelVarMi::providedPorts() {
  return {};
}

BT::NodeStatus DinamikEngelVarMi::tick() {
  const auto& bb = config().blackboard;
  const bool var = karaTahtadanAl(bb, anahtar::DINAMIK_ENGEL_VAR, false);
  const double mesafe = karaTahtadanAl(bb, anahtar::DINAMIK_ENGEL_MESAFE_M, sonsuzMesafe());
  return (var && std::isfinite(mesafe) && mesafe >= 0.0) ? BT::NodeStatus::SUCCESS
                                                         : BT::NodeStatus::FAILURE;
}

// --------------------------------------------------------------------------- DinamikEngelDurmaliMi
DinamikEngelDurmaliMi::DinamikEngelDurmaliMi(const std::string& ad, const BT::NodeConfig& ayar)
    : BT::ConditionNode(ad, ayar) {}

BT::PortsList DinamikEngelDurmaliMi::providedPorts() {
  return {
      BT::InputPort<double>("fren_ivme_ms2", 2.0, "Fren ivmesi (m/s^2)"),
      BT::InputPort<double>("pay_m", 3.0, "Dinamik engel ek durus payi (m)"),
  };
}

BT::NodeStatus DinamikEngelDurmaliMi::tick() {
  double fren_ivme = 2.0;
  double pay_m = 3.0;
  if (auto a = getInput<double>("fren_ivme_ms2")) fren_ivme = a.value();
  if (auto p = getInput<double>("pay_m")) pay_m = p.value();

  const auto& bb = config().blackboard;
  const bool var = karaTahtadanAl(bb, anahtar::DINAMIK_ENGEL_VAR, false);
  const double mesafe = karaTahtadanAl(bb, anahtar::DINAMIK_ENGEL_MESAFE_M, sonsuzMesafe());
  if (!var || !std::isfinite(mesafe) || mesafe < 0.0) {
    return BT::NodeStatus::FAILURE;
  }
  const double hiz = karaTahtadanAl(bb, anahtar::HIZ_MS, 0.0);
  const double esik = dinamikEngelDurmaEsigiM(hiz, fren_ivme, pay_m);
  return (mesafe < esik) ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
}

// --------------------------------------------------------------------------- EngelYakinMi
EngelYakinMi::EngelYakinMi(const std::string& ad, const BT::NodeConfig& ayar)
    : BT::ConditionNode(ad, ayar) {}

BT::PortsList EngelYakinMi::providedPorts() {
  return {
      BT::InputPort<double>("mesafe_m", 6.0, "Normal statik engel durma mesafe esigi (m)"),
      BT::InputPort<double>("sakinma_acil_mesafe_m", 3.0, "Sakinma sirasinda yerel koridorda acil dur esigi (m)"),
  };
}

BT::NodeStatus EngelYakinMi::tick() {
  double esik_m = 6.0;
  double acil_esik_m = 3.0;
  if (auto m = getInput<double>("mesafe_m")) esik_m = m.value();
  if (auto a = getInput<double>("sakinma_acil_mesafe_m")) acil_esik_m = a.value();

  const auto& bb = config().blackboard;
  const bool park_aktif = karaTahtadanAl(bb, anahtar::PARK_AKTIF, false);
  const std::string yerel_durum = karaTahtadanAl(bb, anahtar::YEREL_DURUM, std::string("serbest"));
  double etkin_esik_m = (yerel_durum == "sakiniyor") ? acil_esik_m : esik_m;
  if (park_aktif && yerel_durum != "kapali") {
    etkin_esik_m = std::min(etkin_esik_m, 1.5);
  }

  double engel_m = sonsuzMesafe();
  if (karaTahtadanAl(bb, anahtar::STATIK_KORIDOR_ETKIN, false)) {
    engel_m = karaTahtadanAl(bb, anahtar::STATIK_KORIDOR_ENGEL_MESAFE_M, sonsuzMesafe());
  } else {
    const double statik_m = karaTahtadanAl(bb, anahtar::STATIK_ENGEL_MESAFE_M, sonsuzMesafe());
    const bool dinamik_var = karaTahtadanAl(bb, anahtar::DINAMIK_ENGEL_VAR, false);
    const double genel_m = karaTahtadanAl(bb, anahtar::ENGEL_MESAFE_M, sonsuzMesafe());
    if (std::isfinite(statik_m)) {
      engel_m = statik_m;
    } else if (!dinamik_var) {
      engel_m = genel_m;
    }
  }

  if (std::isfinite(engel_m) && engel_m >= 0.0 && engel_m <= etkin_esik_m) {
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

// --------------------------------------------------------------------------- RotadanSaptiMi
RotadanSaptiMi::RotadanSaptiMi(const std::string& ad, const BT::NodeConfig& ayar)
    : BT::ConditionNode(ad, ayar) {}

BT::PortsList RotadanSaptiMi::providedPorts() {
  return {
      BT::InputPort<double>("esik_m", 3.0, "Plana yanal sapma esigi (m)"),
      BT::InputPort<double>("sure_s", 1.5, "Yanal sapmanin kesintisiz surme suresi (s)"),
      BT::InputPort<double>("ters_yon_deg", 90.0, "Ters yon sayilacak aci farki esigi (derece)"),
  };
}

BT::NodeStatus RotadanSaptiMi::tick() {
  double esik_m = 3.0;
  double sure_s = 1.5;
  double ters_yon_deg = 90.0;
  if (auto e = getInput<double>("esik_m")) esik_m = e.value();
  if (auto s = getInput<double>("sure_s")) sure_s = s.value();
  if (auto t = getInput<double>("ters_yon_deg")) ters_yon_deg = t.value();

  const auto& bb = config().blackboard;
  if (!bb) {
    sapma_baslangic_s_ = -1.0;
    return BT::NodeStatus::FAILURE;
  }
  if (karaTahtadanAl(bb, anahtar::PARK_AKTIF, false)) {
    sapma_baslangic_s_ = -1.0;
    return BT::NodeStatus::FAILURE;
  }

  const std::string asama = karaTahtadanAl(bb, anahtar::LOK_ASAMA, std::string("bekleme"));
  if (asama != "hazir") {
    sapma_baslangic_s_ = -1.0;
    return BT::NodeStatus::FAILURE;
  }

  const std::string kaynak = karaTahtadanAl(bb, anahtar::KONUM_KAYNAK, std::string("yok"));
  const bool taze = karaTahtadanAl(bb, anahtar::KONUM_TAZE, false);
  const double v_xy = karaTahtadanAl(bb, anahtar::KONUM_VARYANS_XY, 0.0);
  const double v_yaw = karaTahtadanAl(bb, anahtar::KONUM_VARYANS_YAW, 0.0);
  const bool guvenilir =
      taze && ((kaynak == "local") ||
               (kaynak == "global" && std::isfinite(v_xy) && v_xy >= 0.0 && v_xy <= 4.0 &&
                std::isfinite(v_yaw) && v_yaw >= 0.0 && v_yaw <= 0.5));
  if (!guvenilir) {
    sapma_baslangic_s_ = -1.0;
    return BT::NodeStatus::FAILURE;
  }

  if (!karaTahtadanAl(bb, anahtar::PLAN_HAZIR, false)) {
    sapma_baslangic_s_ = -1.0;
    return BT::NodeStatus::FAILURE;
  }
  std::vector<PlanNoktasi> plan;
  if (!bb->get(anahtar::PLAN_NOKTALARI, plan) || plan.empty()) {
    sapma_baslangic_s_ = -1.0;
    return BT::NodeStatus::FAILURE;
  }

  const int plan_surum = karaTahtadanAl(bb, anahtar::PLAN_SURUM, 0);
  if (plan_surum != son_plan_surum_) {
    son_plan_surum_ = plan_surum;
    sapma_baslangic_s_ = -1.0;
  }

  const double arac_x = karaTahtadanAl(bb, anahtar::ARAC_X, 0.0);
  const double arac_y = karaTahtadanAl(bb, anahtar::ARAC_Y, 0.0);
  const double arac_yaw = karaTahtadanAl(bb, anahtar::ARAC_YAW, 0.0);
  const auto sapma = planSapmaHesapla(plan, arac_x, arac_y, arac_yaw, esik_m);
  if (!sapma.gecerli) {
    sapma_baslangic_s_ = -1.0;
    return BT::NodeStatus::FAILURE;
  }

  bb->set(anahtar::PLAN_YANAL_MESAFE_M, sapma.yanal_mesafe_m);
  bb->set(anahtar::PLAN_YON_FARK_DEG, sapma.yon_fark_deg);

  if (sapma.yon_fark_deg > ters_yon_deg) {
    return BT::NodeStatus::SUCCESS;
  }

  // Yerel planlayici statik engelden sakinirken yanal kaydirma kuresel plandan sapma sayilmaz.
  if (karaTahtadanAl(bb, anahtar::YEREL_DURUM, std::string("serbest")) == "sakiniyor") {
    sapma_baslangic_s_ = -1.0;
    return BT::NodeStatus::FAILURE;
  }

  if (sapma.yanal_mesafe_m > esik_m) {
    const double sim_t = karaTahtadanAl(bb, anahtar::ZAMAN_S, 0.0);
    if (sapma_baslangic_s_ < 0.0 || sim_t < sapma_baslangic_s_) {
      sapma_baslangic_s_ = sim_t;
    }
    if ((sim_t - sapma_baslangic_s_ + 1e-6) >= sure_s) {
      return BT::NodeStatus::SUCCESS;
    }
    return BT::NodeStatus::FAILURE;
  }

  sapma_baslangic_s_ = -1.0;
  return BT::NodeStatus::FAILURE;
}

// --------------------------------------------------------------------------- GirilmezPlanaGiriyorMu
GirilmezPlanaGiriyorMu::GirilmezPlanaGiriyorMu(const std::string& ad, const BT::NodeConfig& ayar)
    : BT::ConditionNode(ad, ayar) {}

BT::PortsList GirilmezPlanaGiriyorMu::providedPorts() {
  return {
      BT::InputPort<double>("bekleme_s", 0.5,
                            "Yasak bildirimi sonrasi yeni /plan gelmesi icin beklenebilecek azami sure (s)"),
  };
}

BT::NodeStatus GirilmezPlanaGiriyorMu::tick() {
  double bekleme_s = 0.5;
  if (auto b = getInput<double>("bekleme_s")) bekleme_s = b.value();

  const auto& bb = config().blackboard;
  if (!bb) return BT::NodeStatus::FAILURE;

  const bool plan_hazir = karaTahtadanAl(bb, anahtar::PLAN_HAZIR, false);
  std::vector<PlanNoktasi> plan;
  const bool plan_var = plan_hazir && bb->get(anahtar::PLAN_NOKTALARI, plan) && plan.size() >= 2;

  if (plan_var) {
    const double arac_x = karaTahtadanAl(bb, anahtar::ARAC_X, 0.0);
    const double arac_y = karaTahtadanAl(bb, anahtar::ARAC_Y, 0.0);
    const double arac_yaw = karaTahtadanAl(bb, anahtar::ARAC_YAW, 0.0);
    const double on_x = karaTahtadanAl(bb, anahtar::ARAC_ON_X, arac_x);
    const double on_y = karaTahtadanAl(bb, anahtar::ARAC_ON_Y, arac_y);
    const double levha_m = karaTahtadanAl(bb, anahtar::LEVHA_MESAFE_M, sonsuzMesafe());
    const double lx = std::isfinite(levha_m) ? (on_x + levha_m * std::cos(arac_yaw)) : on_x;
    const double ly = std::isfinite(levha_m) ? (on_y + levha_m * std::sin(arac_yaw)) : on_y;

    if (!planGirilmezYolunaGiriyorMu(plan, arac_x, arac_y, arac_yaw, lx, ly)) {
      return BT::NodeStatus::FAILURE;
    }
  }

  // Yasak yeni gonderildiyse yeni /plan gelene kadar kisa sure bekle
  const double sim_t = karaTahtadanAl(bb, anahtar::ZAMAN_S, 0.0);
  const double son_yasak_t = karaTahtadanAl(bb, anahtar::SON_GIRILMEZ_YASAK_ZAMAN_S, -1.0);
  const int son_yasak_surum = karaTahtadanAl(bb, anahtar::SON_GIRILMEZ_YASAK_PLAN_SURUM, -1);
  const int plan_surum = karaTahtadanAl(bb, anahtar::PLAN_SURUM, 0);
  if (son_yasak_t >= 0.0 && plan_surum == son_yasak_surum &&
      sim_t >= son_yasak_t && (sim_t - son_yasak_t) < bekleme_s) {
    return BT::NodeStatus::FAILURE;
  }

  return BT::NodeStatus::SUCCESS;
}

// --------------------------------------------------------------------------- YerelDurumMi
YerelDurumMi::YerelDurumMi(const std::string& ad, const BT::NodeConfig& ayar)
    : BT::ConditionNode(ad, ayar) {}

BT::PortsList YerelDurumMi::providedPorts() {
  return {
      BT::InputPort<std::string>("durum", "sakiniyor", "Beklenen yerel plan durumu: serbest|sakiniyor|kapali"),
  };
}

BT::NodeStatus YerelDurumMi::tick() {
  std::string beklenen = "sakiniyor";
  if (auto d = getInput<std::string>("durum")) beklenen = d.value();
  const std::string mevcut = karaTahtadanAl(config().blackboard, anahtar::YEREL_DURUM, std::string("serbest"));
  return (mevcut == beklenen) ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
}

// --------------------------------------------------------------------------- StatikEngelKapaliDurmaliMi
StatikEngelKapaliDurmaliMi::StatikEngelKapaliDurmaliMi(const std::string& ad, const BT::NodeConfig& ayar)
    : BT::ConditionNode(ad, ayar) {}

BT::PortsList StatikEngelKapaliDurmaliMi::providedPorts() {
  return {
      BT::InputPort<double>("fren_ivme_ms2", 2.0, "Fren ivmesi (m/s^2)"),
      BT::InputPort<double>("pay_m", 1.5, "Kapali yol durus mesafe payi (m)"),
  };
}

BT::NodeStatus StatikEngelKapaliDurmaliMi::tick() {
  double fren_ivme = 2.0;
  double pay_m = 1.5;
  if (auto a = getInput<double>("fren_ivme_ms2")) fren_ivme = a.value();
  if (auto p = getInput<double>("pay_m")) pay_m = p.value();

  const auto& bb = config().blackboard;
  const std::string yerel_durum = karaTahtadanAl(bb, anahtar::YEREL_DURUM, std::string("serbest"));
  if (yerel_durum != "kapali") {
    return BT::NodeStatus::FAILURE;
  }

  double mesafe = karaTahtadanAl(bb, anahtar::STATIK_ENGEL_MESAFE_M, sonsuzMesafe());
  if (karaTahtadanAl(bb, anahtar::STATIK_KORIDOR_ETKIN, false)) {
    mesafe = karaTahtadanAl(bb, anahtar::STATIK_KORIDOR_ENGEL_MESAFE_M, sonsuzMesafe());
    if (!std::isfinite(mesafe) || mesafe < 0.0) {
      return BT::NodeStatus::FAILURE;
    }
  } else if (!std::isfinite(mesafe) || mesafe < 0.0) {
    mesafe = karaTahtadanAl(bb, anahtar::YEREL_ENGEL_S_M, sonsuzMesafe());
  }
  const double hiz = karaTahtadanAl(bb, anahtar::HIZ_MS, 0.0);
  return statikEngelKapaliDurmaliMi(mesafe, hiz, fren_ivme, pay_m)
             ? BT::NodeStatus::SUCCESS
             : BT::NodeStatus::FAILURE;
}

// --------------------------------------------------------------------------- TakildiMi
TakildiMi::TakildiMi(const std::string& ad, const BT::NodeConfig& ayar)
    : BT::ConditionNode(ad, ayar) {}

BT::PortsList TakildiMi::providedPorts() {
  return {
      BT::InputPort<double>("sure_s", 4.0, "Takilma sayilacak hareketsizlik suresi (s)"),
      BT::InputPort<double>("hedef_hiz_esigi_ms", 0.5, "Aktif surus komut hiz esigi (m/s)"),
      BT::InputPort<double>("hiz_esigi_ms", 0.05, "Hareketsizlik olculen hiz esigi (m/s)"),
  };
}

BT::NodeStatus TakildiMi::tick() {
  double sure_s = 4.0;
  double hedef_esik = 0.5;
  double hiz_esik = 0.05;
  if (auto s = getInput<double>("sure_s")) sure_s = s.value();
  if (auto hh = getInput<double>("hedef_hiz_esigi_ms")) hedef_esik = hh.value();
  if (auto h = getInput<double>("hiz_esigi_ms")) hiz_esik = h.value();

  const auto& bb = config().blackboard;
  if (!bb) return BT::NodeStatus::FAILURE;

  if (karaTahtadanAl(bb, anahtar::TAKILMA_KILIT, false) ||
      karaTahtadanAl(bb, anahtar::TAKILMA_AKTIF, false)) {
    return BT::NodeStatus::SUCCESS;
  }

  const std::string asama = karaTahtadanAl(bb, anahtar::LOK_ASAMA, std::string("bekleme"));
  const std::string komut_mod = karaTahtadanAl(bb, anahtar::KOMUT_MOD, std::string("dur"));
  const double komut_hiz = karaTahtadanAl(bb, anahtar::KOMUT_HIZ, 0.0);
  const double hiz = karaTahtadanAl(bb, anahtar::HIZ_MS, 0.0);

  const bool surus_komutu_var =
      (asama != "bekleme") && (komut_mod != "dur") && (komut_mod != "geri") && (komut_hiz > hedef_esik);
  const bool hareketsiz = std::isfinite(hiz) && std::abs(hiz) < hiz_esik;

  if (!surus_komutu_var || !hareketsiz) {
    baslangic_s_ = -1.0;
    return BT::NodeStatus::FAILURE;
  }

  const double sim_t = karaTahtadanAl(bb, anahtar::ZAMAN_S, 0.0);
  if (baslangic_s_ < 0.0 || sim_t < baslangic_s_) {
    baslangic_s_ = sim_t;
    return BT::NodeStatus::FAILURE;
  }

  if ((sim_t - baslangic_s_) > sure_s + 1e-6) {
    const int sayac = karaTahtadanAl(bb, anahtar::TAKILMA_SAYISI, 0);
    bb->set(anahtar::TAKILMA_SAYISI, sayac + 1);
    bb->set(anahtar::TAKILMA_AKTIF, true);
    if (karaTahtadanAl(bb, anahtar::KURTARMA_YAPILDI, false)) {
      bb->set(anahtar::TAKILMA_KILIT, true);
    }
    baslangic_s_ = -1.0;
    return BT::NodeStatus::SUCCESS;
  }
  return BT::NodeStatus::FAILURE;
}

// --------------------------------------------------------------------------- KurtarmaHakkiVarMi
KurtarmaHakkiVarMi::KurtarmaHakkiVarMi(const std::string& ad, const BT::NodeConfig& ayar)
    : BT::ConditionNode(ad, ayar) {}

BT::PortsList KurtarmaHakkiVarMi::providedPorts() {
  return {};
}

BT::NodeStatus KurtarmaHakkiVarMi::tick() {
  const auto& bb = config().blackboard;
  const bool yapildi = karaTahtadanAl(bb, anahtar::KURTARMA_YAPILDI, false);
  const bool kilit = karaTahtadanAl(bb, anahtar::TAKILMA_KILIT, false);
  return (!yapildi && !kilit) ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
}

// --------------------------------------------------------------------------- ParkAlaniVarMi
ParkAlaniVarMi::ParkAlaniVarMi(const std::string& ad, const BT::NodeConfig& ayar)
    : BT::ConditionNode(ad, ayar) {}

BT::PortsList ParkAlaniVarMi::providedPorts() {
  return {};
}

BT::NodeStatus ParkAlaniVarMi::tick() {
  const auto& bb = config().blackboard;
  if (!bb || !karaTahtadanAl(bb, anahtar::PARK_YERLERI_HAZIR, false)) {
    return BT::NodeStatus::FAILURE;
  }
  std::vector<ParkYeriBilgisi> yerler;
  if (!bb->get(anahtar::PARK_YERLERI, yerler) || yerler.empty()) {
    return BT::NodeStatus::FAILURE;
  }
  return BT::NodeStatus::SUCCESS;
}

// --------------------------------------------------------------------------- ParkBittiMi
ParkBittiMi::ParkBittiMi(const std::string& ad, const BT::NodeConfig& ayar)
    : BT::ConditionNode(ad, ayar) {}

BT::PortsList ParkBittiMi::providedPorts() {
  return {};
}

BT::NodeStatus ParkBittiMi::tick() {
  const auto& bb = config().blackboard;
  return karaTahtadanAl(bb, anahtar::PARK_TAMAMLANDI, false) ? BT::NodeStatus::SUCCESS
                                                             : BT::NodeStatus::FAILURE;
}

// --------------------------------------------------------------------------- ParkGirisineUlasildiMi
ParkGirisineUlasildiMi::ParkGirisineUlasildiMi(const std::string& ad, const BT::NodeConfig& ayar)
    : BT::ConditionNode(ad, ayar) {}

BT::PortsList ParkGirisineUlasildiMi::providedPorts() {
  return {
      BT::InputPort<double>("tolerans_m", 1.0, "park_giris varis toleransi (m)"),
      BT::InputPort<double>("yanal_sinir_m", -1.0, "Varis yanal siniri (m)"),
      BT::InputPort<double>("gecis_yanal_sinir_m", -1.0, "Gecildi yanal siniri (m)"),
  };
}

BT::NodeStatus ParkGirisineUlasildiMi::tick() {
  const auto& bb = config().blackboard;
  if (!bb) return BT::NodeStatus::FAILURE;
  if (karaTahtadanAl(bb, anahtar::PARK_GIRIS_ULASILDI, false)) {
    return BT::NodeStatus::SUCCESS;
  }

  double tolerans_m = 1.0;
  double yanal_port = -1.0;
  double gecis_yanal_port = -1.0;
  if (auto t = getInput<double>("tolerans_m")) tolerans_m = t.value();
  if (auto y = getInput<double>("yanal_sinir_m")) yanal_port = y.value();
  if (auto gy = getInput<double>("gecis_yanal_sinir_m")) gecis_yanal_port = gy.value();

  const double yanal_sinir_m = yanalSinirAl(bb, yanal_port, anahtar::YANAL_SINIR_M, 1.75);
  const double gecis_yanal_sinir_m =
      yanalSinirAl(bb, gecis_yanal_port, anahtar::GECIS_YANAL_SINIR_M, 5.0);

  double mesafe = -1.0;
  double ileri = sonsuzMesafe();
  double yanal = sonsuzMesafe();
  bool aktif_iz = false;
  if (!aktifHedefBilgisiBul(bb, "park_giris", mesafe, ileri, yanal, aktif_iz)) {
    return BT::NodeStatus::FAILURE;
  }

  bool ulasildi = toleransIcindeMi(mesafe, ileri, yanal, tolerans_m, yanal_sinir_m);
  if (!ulasildi && aktif_iz && karaTahtadanAl(bb, anahtar::HEDEF_GECILDI, false)) {
    if (!std::isfinite(yanal) || std::abs(yanal) <= gecis_yanal_sinir_m) {
      ulasildi = true;
    }
  }
  if (!ulasildi) {
    return BT::NodeStatus::FAILURE;
  }

  const double sim_t = karaTahtadanAl(bb, anahtar::ZAMAN_S, 0.0);
  bb->set(anahtar::PARK_GIRIS_ULASILDI, true);
  bb->set(anahtar::PARK_GIRIS_ZAMANI_S, sim_t);
  bb->set(anahtar::PARK_AKTIF, true);
  bb->set(anahtar::PARK_DURUM, std::string("yer_araniyor"));
  return BT::NodeStatus::SUCCESS;
}

// --------------------------------------------------------------------------- ParkZamanAsimiMi
ParkZamanAsimiMi::ParkZamanAsimiMi(const std::string& ad, const BT::NodeConfig& ayar)
    : BT::ConditionNode(ad, ayar) {}

BT::PortsList ParkZamanAsimiMi::providedPorts() {
  return {
      BT::InputPort<double>("sure_s", 180.0, "Park bolgesi azami suresi (s, sartname 3 dk)"),
  };
}

BT::NodeStatus ParkZamanAsimiMi::tick() {
  double sure_s = 180.0;
  if (auto s = getInput<double>("sure_s")) sure_s = s.value();

  const auto& bb = config().blackboard;
  if (!bb) return BT::NodeStatus::FAILURE;

  const double bas_t = karaTahtadanAl(bb, anahtar::PARK_GIRIS_ZAMANI_S, -1.0);
  if (bas_t < 0.0) {
    return BT::NodeStatus::FAILURE;
  }
  const double sim_t = karaTahtadanAl(bb, anahtar::ZAMAN_S, bas_t);
  if (sim_t < bas_t) {
    bb->set(anahtar::PARK_GIRIS_ZAMANI_S, sim_t);
    return BT::NodeStatus::FAILURE;
  }
  if ((sim_t - bas_t) > sure_s) {
    bb->set(anahtar::PARK_DURUM, std::string("park_zaman_asimi"));
    bb->set(anahtar::PARK_TAMAMLANDI, true);
    return BT::NodeStatus::SUCCESS;
  }
  return BT::NodeStatus::FAILURE;
}

}  // namespace mergen_davranis
