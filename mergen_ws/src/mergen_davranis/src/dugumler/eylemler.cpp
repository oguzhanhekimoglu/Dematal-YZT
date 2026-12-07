#include "mergen_davranis/dugumler/eylemler.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

#include "mergen_davranis/algi_isleyici.hpp"
#include "mergen_davranis/kara_tahta_anahtarlari.hpp"
#include "mergen_davranis/park_geometri.hpp"

namespace mergen_davranis {

namespace {

template <typename T>
T karaTahtadanAl(const BT::Blackboard::Ptr& bb, const char* anahtar_adi, T varsayilan) {
  T deger = std::move(varsayilan);
  if (bb) {
    bb->get(anahtar_adi, deger);
  }
  return deger;
}

void komutYaz(const BT::TreeNode& dugum,
              const BT::Blackboard::Ptr& bb,
              const std::string& mod,
              double hiz,
              const std::string& neden,
              const std::string& eylem_adi) {
  if (!bb) return;
  bb->set(anahtar::KOMUT_MOD, mod);
  bb->set(anahtar::KOMUT_HIZ, hiz);
  bb->set(anahtar::KOMUT_NEDEN, neden);
  bb->set(anahtar::ETKIN_EYLEM, eylem_adi);
  bb->set(anahtar::ETKIN_DUGUM, std::string(dugum.fullPath()));
}

}  // namespace

// --------------------------------------------------------------------------- RotaSur
RotaSur::RotaSur(const std::string& ad, const BT::NodeConfig& ayar)
    : BT::SyncActionNode(ad, ayar) {}

BT::PortsList RotaSur::providedPorts() {
  return {
      BT::InputPort<double>("hedef_hiz", 3.0, "Istenen seyir hizi (m/s)"),
      BT::InputPort<std::string>("neden", "rota_sur", "Surus nedeni (durum mesajina yazilir)"),
  };
}

BT::NodeStatus RotaSur::tick() {
  const auto& bb = config().blackboard;
  bool hazir = karaTahtadanAl(bb, anahtar::HEDEFLER_HAZIR, false);
  int idx = karaTahtadanAl(bb, anahtar::GOREV_INDEKSI, 0);
  int toplam = karaTahtadanAl(bb, anahtar::TOPLAM_GOREV, 0);
  bool park_var = karaTahtadanAl(bb, anahtar::PARK_VAR, false);

  // Tum hedefler bitti ve park noktasi da yoksa surmeye devam etme; ParkEt durdurabilsin.
  if (hazir && idx >= toplam && !park_var) {
    return BT::NodeStatus::FAILURE;
  }

  double hedef_hiz = 3.0;
  std::string taban_neden = "rota_sur";
  if (auto h = getInput<double>("hedef_hiz")) hedef_hiz = h.value();
  if (auto n = getInput<std::string>("neden")) taban_neden = n.value();

  double hiz_siniri = karaTahtadanAl(bb, anahtar::HIZ_SINIRI_MS, sonsuzMesafe());
  double uygulanacak_hiz = std::max(0.0, std::min(hedef_hiz, hiz_siniri));
  std::string surus_modu = karaTahtadanAl(bb, anahtar::SURUS_MODU_ISTENEN, std::string("waypoint"));

  std::string neden = (std::isfinite(hiz_siniri) && hiz_siniri < hedef_hiz)
                          ? (taban_neden + "_hiz_sinirli")
                          : taban_neden;
  komutYaz(*this, bb, surus_modu, uygulanacak_hiz, neden, "RotaSur");
  return BT::NodeStatus::SUCCESS;
}

// --------------------------------------------------------------------------- Dur
Dur::Dur(const std::string& ad, const BT::NodeConfig& ayar)
    : BT::SyncActionNode(ad, ayar) {}

BT::PortsList Dur::providedPorts() {
  return {
      BT::InputPort<std::string>("neden", "dur", "Durus nedeni (durum mesajina yazilir)"),
  };
}

BT::NodeStatus Dur::tick() {
  std::string neden = "dur";
  if (auto n = getInput<std::string>("neden")) neden = n.value();

  komutYaz(*this, config().blackboard, "dur", 0.0, neden, "Dur");
  return BT::NodeStatus::SUCCESS;
}

// --------------------------------------------------------------------------- Bekle
Bekle::Bekle(const std::string& ad, const BT::NodeConfig& ayar)
    : BT::StatefulActionNode(ad, ayar) {}

BT::PortsList Bekle::providedPorts() {
  return {
      BT::InputPort<double>("sure_s", 3.0, "Sim saati cinsinden bekleme suresi (s)"),
      BT::InputPort<std::string>("neden", "bekleme", "Bekleme nedeni"),
      BT::InputPort<std::string>("bitis_anahtari", anahtar::SON_BEKLEME_BITIS_S,
                                 "Bekleme bitis zamaninin yazilacagi kara tahta anahtari"),
      BT::InputPort<std::string>("kilit_anahtari", "",
                                 "Bekleme tamamlaninca false yapilacak kilit anahtari"),
  };
}

BT::NodeStatus Bekle::onStart() {
  double sure_s = 3.0;
  std::string neden = "bekleme";
  std::string bitis_anahtari = anahtar::SON_BEKLEME_BITIS_S;
  std::string kilit_anahtari;
  if (auto s = getInput<double>("sure_s")) sure_s = s.value();
  if (auto n = getInput<std::string>("neden")) neden = n.value();
  if (auto b = getInput<std::string>("bitis_anahtari")) bitis_anahtari = b.value();
  if (auto k = getInput<std::string>("kilit_anahtari")) kilit_anahtari = k.value();

  const auto& bb = config().blackboard;
  baslangic_s_ = karaTahtadanAl(bb, anahtar::ZAMAN_S, 0.0);
  komutYaz(*this, bb, "dur", 0.0, neden, "Bekle");

  if (sure_s <= 0.0) {
    if (bb) {
      if (!bitis_anahtari.empty()) bb->set(bitis_anahtari, baslangic_s_);
      if (!kilit_anahtari.empty()) bb->set(kilit_anahtari, false);
    }
    return BT::NodeStatus::SUCCESS;
  }
  return BT::NodeStatus::RUNNING;
}

BT::NodeStatus Bekle::onRunning() {
  double sure_s = 3.0;
  std::string neden = "bekleme";
  std::string bitis_anahtari = anahtar::SON_BEKLEME_BITIS_S;
  std::string kilit_anahtari;
  if (auto s = getInput<double>("sure_s")) sure_s = s.value();
  if (auto n = getInput<std::string>("neden")) neden = n.value();
  if (auto b = getInput<std::string>("bitis_anahtari")) bitis_anahtari = b.value();
  if (auto k = getInput<std::string>("kilit_anahtari")) kilit_anahtari = k.value();

  const auto& bb = config().blackboard;
  double sim_t = karaTahtadanAl(bb, anahtar::ZAMAN_S, baslangic_s_);
  if (sim_t < baslangic_s_) {
    // Sim saati basa sarildiysa sayaci sifirla.
    baslangic_s_ = sim_t;
  }

  komutYaz(*this, bb, "dur", 0.0, neden, "Bekle");
  if ((sim_t - baslangic_s_) >= sure_s) {
    if (bb) {
      if (!bitis_anahtari.empty()) bb->set(bitis_anahtari, sim_t);
      if (!kilit_anahtari.empty()) bb->set(kilit_anahtari, false);
    }
    return BT::NodeStatus::SUCCESS;
  }
  return BT::NodeStatus::RUNNING;
}

void Bekle::onHalted() {
  baslangic_s_ = 0.0;
}

// --------------------------------------------------------------------------- TamDurBekle
TamDurBekle::TamDurBekle(const std::string& ad, const BT::NodeConfig& ayar)
    : BT::StatefulActionNode(ad, ayar) {}

BT::PortsList TamDurBekle::providedPorts() {
  return {
      BT::InputPort<double>("hiz_esigi_ms", 0.05, "Tam durus sayilacak azami hiz (m/s)"),
      BT::InputPort<std::string>("neden", "tam_dur_bekleme", "Bekleme nedeni"),
  };
}

BT::NodeStatus TamDurBekle::kontrolEt() {
  double esik_ms = 0.05;
  std::string neden = "tam_dur_bekleme";
  if (auto e = getInput<double>("hiz_esigi_ms")) esik_ms = e.value();
  if (auto n = getInput<std::string>("neden")) neden = n.value();

  const auto& bb = config().blackboard;
  komutYaz(*this, bb, "dur", 0.0, neden, "TamDurBekle");

  double hiz = karaTahtadanAl(bb, anahtar::HIZ_MS, 0.0);
  if (std::isfinite(hiz) && std::abs(hiz) < esik_ms) {
    return BT::NodeStatus::SUCCESS;
  }
  return BT::NodeStatus::RUNNING;
}

BT::NodeStatus TamDurBekle::onStart() {
  return kontrolEt();
}

BT::NodeStatus TamDurBekle::onRunning() {
  return kontrolEt();
}

void TamDurBekle::onHalted() {}

// --------------------------------------------------------------------------- SonucuKaydet
SonucuKaydet::SonucuKaydet(const std::string& ad, const BT::NodeConfig& ayar)
    : BT::SyncActionNode(ad, ayar) {}

BT::PortsList SonucuKaydet::providedPorts() {
  return {
      BT::InputPort<double>("tolerans_m", 1.0, "Sartname ileri/geri durus toleransi (m)"),
      BT::InputPort<double>("yanal_sinir_m", -1.0, "Yanal tolerans siniri (m), <0 ise kara tahtadan (1.75)"),
  };
}

BT::NodeStatus SonucuKaydet::tick() {
  const auto& bb = config().blackboard;
  if (!bb) return BT::NodeStatus::FAILURE;

  double tolerans_m = 1.0;
  double yanal_port = -1.0;
  if (auto t = getInput<double>("tolerans_m")) tolerans_m = t.value();
  if (auto y = getInput<double>("yanal_sinir_m")) yanal_port = y.value();

  double yanal_sinir_m = 1.75;
  if (std::isfinite(yanal_port) && yanal_port >= 0.0) {
    yanal_sinir_m = yanal_port;
  } else {
    yanal_sinir_m = karaTahtadanAl(bb, anahtar::YANAL_SINIR_M, 1.75);
  }

  std::string ad = karaTahtadanAl(bb, anahtar::MEVCUT_GOREV_ADI, std::string("yok"));
  std::string tur = karaTahtadanAl(bb, anahtar::MEVCUT_GOREV_TURU, std::string("yolcu"));
  double son_d = karaTahtadanAl(bb, anahtar::MEVCUT_GOREV_MESAFE_M, -1.0);
  double d_min = karaTahtadanAl(bb, anahtar::HEDEF_EN_YAKIN_M, -1.0);
  double ileri_m = karaTahtadanAl(bb, anahtar::HEDEF_ILERI_MESAFE_M, sonsuzMesafe());
  double yanal_m = karaTahtadanAl(bb, anahtar::HEDEF_YANAL_MESAFE_M, 0.0);
  double durus_mesafe_m = (std::isfinite(son_d) && son_d >= 0.0) ? son_d : d_min;

  bool tolerans_icinde = false;
  if (std::isfinite(ileri_m) && std::isfinite(yanal_m)) {
    tolerans_icinde = (std::abs(ileri_m) <= tolerans_m) && (std::abs(yanal_m) <= yanal_sinir_m);
  } else if (std::isfinite(durus_mesafe_m) && durus_mesafe_m >= 0.0) {
    tolerans_icinde = (durus_mesafe_m <= tolerans_m);
  }

  int puan = 0;
  if (tolerans_icinde) {
    puan = (tur == "gecis") ? 30 : 70;
  }

  int sayac = karaTahtadanAl(bb, anahtar::SON_GOREV_KAYIT_SAYACI, 0);
  bb->set(anahtar::SON_GOREV_VAR, true);
  bb->set(anahtar::SON_GOREV_ADI, ad);
  bb->set(anahtar::SON_GOREV_DURUS_MESAFE_M, durus_mesafe_m);
  bb->set(anahtar::SON_GOREV_ILERI_MESAFE_M, ileri_m);
  bb->set(anahtar::SON_GOREV_YANAL_MESAFE_M, yanal_m);
  bb->set(anahtar::SON_GOREV_TOLERANS_ICINDE, tolerans_icinde);
  bb->set(anahtar::SON_GOREV_DURUM, std::string("tamamlandi"));
  bb->set(anahtar::SON_GOREV_PUAN, puan);
  bb->set(anahtar::SON_GOREV_KAYIT_SAYACI, sayac + 1);
  return BT::NodeStatus::SUCCESS;
}

// --------------------------------------------------------------------------- KacirilanGoreviKaydet
KacirilanGoreviKaydet::KacirilanGoreviKaydet(const std::string& ad, const BT::NodeConfig& ayar)
    : BT::SyncActionNode(ad, ayar) {}

BT::PortsList KacirilanGoreviKaydet::providedPorts() {
  return {};
}

BT::NodeStatus KacirilanGoreviKaydet::tick() {
  const auto& bb = config().blackboard;
  if (!bb) return BT::NodeStatus::FAILURE;

  std::string ad = karaTahtadanAl(bb, anahtar::MEVCUT_GOREV_ADI, std::string("yok"));
  double d = karaTahtadanAl(bb, anahtar::MEVCUT_GOREV_MESAFE_M, -1.0);
  double ileri_m = karaTahtadanAl(bb, anahtar::HEDEF_ILERI_MESAFE_M, sonsuzMesafe());
  double yanal_m = karaTahtadanAl(bb, anahtar::HEDEF_YANAL_MESAFE_M, sonsuzMesafe());

  int sayac = karaTahtadanAl(bb, anahtar::SON_GOREV_KAYIT_SAYACI, 0);
  bb->set(anahtar::SON_GOREV_VAR, true);
  bb->set(anahtar::SON_GOREV_ADI, ad);
  bb->set(anahtar::SON_GOREV_DURUS_MESAFE_M, d);
  bb->set(anahtar::SON_GOREV_ILERI_MESAFE_M, ileri_m);
  bb->set(anahtar::SON_GOREV_YANAL_MESAFE_M, yanal_m);
  bb->set(anahtar::SON_GOREV_TOLERANS_ICINDE, false);
  bb->set(anahtar::SON_GOREV_DURUM, std::string("kacirildi"));
  bb->set(anahtar::SON_GOREV_PUAN, 0);
  bb->set(anahtar::SON_GOREV_KAYIT_SAYACI, sayac + 1);
  return BT::NodeStatus::SUCCESS;
}

// --------------------------------------------------------------------------- HizSinirla
HizSinirla::HizSinirla(const std::string& ad, const BT::NodeConfig& ayar)
    : BT::SyncActionNode(ad, ayar) {}

BT::PortsList HizSinirla::providedPorts() {
  return {
      BT::InputPort<double>("v", 5.55, "Ust hiz siniri (m/s)"),
  };
}

BT::NodeStatus HizSinirla::tick() {
  double v = 5.55;
  if (auto val = getInput<double>("v")) v = val.value();

  const auto& bb = config().blackboard;
  double mevcut_sinir = karaTahtadanAl(bb, anahtar::HIZ_SINIRI_MS, sonsuzMesafe());
  if (bb) {
    bb->set(anahtar::HIZ_SINIRI_MS, std::max(0.0, std::min(mevcut_sinir, v)));
  }
  return BT::NodeStatus::SUCCESS;
}

// --------------------------------------------------------------------------- IsikHizSinirla
IsikHizSinirla::IsikHizSinirla(const std::string& ad, const BT::NodeConfig& ayar)
    : BT::SyncActionNode(ad, ayar) {}

BT::PortsList IsikHizSinirla::providedPorts() {
  return {
      BT::InputPort<double>("hedef_mesafe_m", 2.5, "Isik durma cizgisi gerisi hedef mesafe (m)"),
      BT::InputPort<double>("konfor_ivme_ms2", 1.5, "Yumusak fren ivmesi (m/s^2, <= 3.0)"),
  };
}

BT::NodeStatus IsikHizSinirla::tick() {
  double hedef_m = 2.5;
  double konfor_ivme = 1.5;
  if (auto h = getInput<double>("hedef_mesafe_m")) hedef_m = h.value();
  if (auto a = getInput<double>("konfor_ivme_ms2")) konfor_ivme = a.value();

  const auto& bb = config().blackboard;
  const double mesafe = karaTahtadanAl(bb, anahtar::ISIK_MESAFE_M, sonsuzMesafe());
  if (bb && std::isfinite(mesafe) && mesafe >= 0.0) {
    const double v_sinir = isikYavaslamaHizSiniri(mesafe, hedef_m, konfor_ivme);
    const double mevcut_sinir = karaTahtadanAl(bb, anahtar::HIZ_SINIRI_MS, sonsuzMesafe());
    bb->set(anahtar::HIZ_SINIRI_MS, std::max(0.0, std::min(mevcut_sinir, v_sinir)));
  }
  return BT::NodeStatus::SUCCESS;
}

// --------------------------------------------------------------------------- DinamikEngelHizSinirla
DinamikEngelHizSinirla::DinamikEngelHizSinirla(const std::string& ad, const BT::NodeConfig& ayar)
    : BT::SyncActionNode(ad, ayar) {}

BT::PortsList DinamikEngelHizSinirla::providedPorts() {
  return {
      BT::InputPort<double>("pay_m", 3.0, "Dinamik engel onunde birakilacak mesafe payi (m)"),
      BT::InputPort<double>("konfor_ivme_ms2", 1.0, "Guvenli yaklasim fren ivmesi (m/s^2)"),
  };
}

BT::NodeStatus DinamikEngelHizSinirla::tick() {
  double pay_m = 3.0;
  double konfor_ivme = 1.0;
  if (auto p = getInput<double>("pay_m")) pay_m = p.value();
  if (auto a = getInput<double>("konfor_ivme_ms2")) konfor_ivme = a.value();

  const auto& bb = config().blackboard;
  const double mesafe = karaTahtadanAl(bb, anahtar::DINAMIK_ENGEL_MESAFE_M, sonsuzMesafe());
  if (bb && std::isfinite(mesafe) && mesafe >= 0.0) {
    const double v_sinir = dinamikEngelGuvenliHiz(mesafe, pay_m, konfor_ivme);
    const double mevcut_sinir = karaTahtadanAl(bb, anahtar::HIZ_SINIRI_MS, sonsuzMesafe());
    bb->set(anahtar::HIZ_SINIRI_MS, std::max(0.0, std::min(mevcut_sinir, v_sinir)));
  }
  return BT::NodeStatus::SUCCESS;
}

// --------------------------------------------------------------------------- SiradakiGorev
SiradakiGorev::SiradakiGorev(const std::string& ad, const BT::NodeConfig& ayar)
    : BT::SyncActionNode(ad, ayar) {}

BT::PortsList SiradakiGorev::providedPorts() {
  return {};
}

BT::NodeStatus SiradakiGorev::tick() {
  const auto& bb = config().blackboard;
  if (!bb) return BT::NodeStatus::FAILURE;

  int idx = karaTahtadanAl(bb, anahtar::GOREV_INDEKSI, 0);
  int toplam = karaTahtadanAl(bb, anahtar::TOPLAM_GOREV, 0);
  int yeni_idx = std::min(idx + 1, toplam);
  bb->set(anahtar::GOREV_INDEKSI, yeni_idx);
  bb->set(anahtar::HEDEF_GECILDI, false);
  bb->set(anahtar::HEDEF_KACIRILDI, false);
  bb->set(anahtar::HEDEF_EN_YAKIN_M, -1.0);

  double on_x = karaTahtadanAl(bb, anahtar::ARAC_ON_X, 0.0);
  double on_y = karaTahtadanAl(bb, anahtar::ARAC_ON_Y, 0.0);
  double yaw = karaTahtadanAl(bb, anahtar::ARAC_YAW, 0.0);
  std::vector<GorevBilgisi> noktalar;
  const bool noktalar_var = bb->get(anahtar::GOREV_NOKTALARI, noktalar);

  // ROS'suz birim testlerde de bir sonraki tick'te guncel hedefin gorunmesi icin ozeti yenile.
  if (yeni_idx < toplam) {
    if (noktalar_var && static_cast<size_t>(yeni_idx) < noktalar.size()) {
      const auto& g = noktalar[static_cast<size_t>(yeni_idx)];
      bb->set(anahtar::MEVCUT_GOREV_ADI, g.ad);
      bb->set(anahtar::MEVCUT_GOREV_TURU, g.tur);
      if (g.konum_hazir) {
        double dx = g.x - on_x;
        double dy = g.y - on_y;
        bb->set(anahtar::MEVCUT_GOREV_MESAFE_M, std::hypot(dx, dy));
        bb->set(anahtar::HEDEF_ILERI_MESAFE_M, dx * std::cos(yaw) + dy * std::sin(yaw));
        bb->set(anahtar::HEDEF_YANAL_MESAFE_M, -dx * std::sin(yaw) + dy * std::cos(yaw));
      } else {
        bb->set(anahtar::MEVCUT_GOREV_MESAFE_M, -1.0);
        bb->set(anahtar::HEDEF_ILERI_MESAFE_M, sonsuzMesafe());
        bb->set(anahtar::HEDEF_YANAL_MESAFE_M, sonsuzMesafe());
      }
    }
  } else {
    bb->set(anahtar::MEVCUT_GOREV_ADI, std::string("yok"));
    bb->set(anahtar::MEVCUT_GOREV_TURU, std::string("yok"));
    bb->set(anahtar::MEVCUT_GOREV_MESAFE_M, -1.0);
    double park_ileri = sonsuzMesafe();
    double park_yanal = sonsuzMesafe();
    if (noktalar_var && karaTahtadanAl(bb, anahtar::PARK_VAR, false)) {
      for (const auto& g : noktalar) {
        if ((g.tur == "park_giris" || g.tur == "park_alani") && g.konum_hazir) {
          const double dx = g.x - on_x;
          const double dy = g.y - on_y;
          park_ileri = dx * std::cos(yaw) + dy * std::sin(yaw);
          park_yanal = -dx * std::sin(yaw) + dy * std::cos(yaw);
          break;
        }
      }
    }
    bb->set(anahtar::HEDEF_ILERI_MESAFE_M, park_ileri);
    bb->set(anahtar::HEDEF_YANAL_MESAFE_M, park_yanal);
  }

  return BT::NodeStatus::SUCCESS;
}

// --------------------------------------------------------------------------- ParkEt
ParkEt::ParkEt(const std::string& ad, const BT::NodeConfig& ayar)
    : BT::SyncActionNode(ad, ayar) {}

BT::PortsList ParkEt::providedPorts() {
  return {
      BT::InputPort<double>("tolerans_m", 1.0, "Park girisi durma toleransi (m)"),
      BT::InputPort<double>("yaklasim_hizi", 1.5, "Park girisine yavas yaklasim hizi (m/s)"),
  };
}

BT::NodeStatus ParkEt::tick() {
  // YER TUTUCU: Gercek dik park manevrasi (park yeri algilama + geri/ileri manevra)
  // algi ekibi park cizgisi/bosluk tespiti saglayinca bu dugume eklenecektir.
  // Simdilik park girisine yavas yaklasir ve giriste durur.
  double tolerans_m = 1.0;
  double yaklasim_hizi = 1.5;
  if (auto t = getInput<double>("tolerans_m")) tolerans_m = t.value();
  if (auto v = getInput<double>("yaklasim_hizi")) yaklasim_hizi = v.value();

  const auto& bb = config().blackboard;
  bool park_var = karaTahtadanAl(bb, anahtar::PARK_VAR, false);
  double park_mesafe = karaTahtadanAl(bb, anahtar::PARK_MESAFE_M, -1.0);
  int idx = karaTahtadanAl(bb, anahtar::GOREV_INDEKSI, 0);
  int toplam = karaTahtadanAl(bb, anahtar::TOPLAM_GOREV, 0);
  bool park_gecildi = (idx >= toplam) && karaTahtadanAl(bb, anahtar::HEDEF_GECILDI, false);

  if (park_var && !park_gecildi && park_mesafe > tolerans_m) {
    double sinir = karaTahtadanAl(bb, anahtar::HIZ_SINIRI_MS, sonsuzMesafe());
    std::string surus_modu = karaTahtadanAl(bb, anahtar::SURUS_MODU_ISTENEN, std::string("waypoint"));
    komutYaz(*this, bb, surus_modu, std::min(yaklasim_hizi, sinir),
             "park_girisine_yaklasiliyor_yer_tutucu", "ParkEt");
    if (bb) bb->set(anahtar::PARK_TAMAMLANDI, false);
    return BT::NodeStatus::RUNNING;
  }

  komutYaz(*this, bb, "dur", 0.0, "park_tamam_yer_tutucu", "ParkEt");
  if (bb) bb->set(anahtar::PARK_TAMAMLANDI, true);
  return BT::NodeStatus::SUCCESS;
}

// --------------------------------------------------------------------------- AcilDur
AcilDur::AcilDur(const std::string& ad, const BT::NodeConfig& ayar)
    : BT::SyncActionNode(ad, ayar) {}

BT::PortsList AcilDur::providedPorts() {
  return {
      BT::InputPort<std::string>("neden", "acil_dur", "Acil durus sebebi"),
  };
}

BT::NodeStatus AcilDur::tick() {
  std::string neden = "acil_dur";
  if (auto n = getInput<std::string>("neden")) neden = n.value();

  komutYaz(*this, config().blackboard, "dur", 0.0, "acil: " + neden, "AcilDur");
  return BT::NodeStatus::SUCCESS;
}

// --------------------------------------------------------------------------- YenidenPlanla
YenidenPlanla::YenidenPlanla(const std::string& ad, const BT::NodeConfig& ayar)
    : BT::SyncActionNode(ad, ayar) {}

BT::PortsList YenidenPlanla::providedPorts() {
  return {
      BT::InputPort<double>("bekleme_s", 5.0, "Yeniden planlama istekleri arasi bekleme suresi (s)"),
  };
}

BT::NodeStatus YenidenPlanla::tick() {
  double bekleme_s = 5.0;
  if (auto b = getInput<double>("bekleme_s")) bekleme_s = b.value();

  const auto& bb = config().blackboard;
  if (!bb) return BT::NodeStatus::FAILURE;

  const bool devam = karaTahtadanAl(bb, anahtar::YENIDEN_PLAN_BEKLEME_DEVAM, false);
  if (devam) {
    // Asenkron servis cagrisi surerken yavaslamaya devam et
    return BT::NodeStatus::SUCCESS;
  }

  const double sim_t = karaTahtadanAl(bb, anahtar::ZAMAN_S, 0.0);
  const double son_tetik = karaTahtadanAl(bb, anahtar::SON_YENIDEN_PLAN_TETIK_S, -1.0);
  if (son_tetik >= 0.0 && sim_t >= son_tetik && (sim_t - son_tetik + 1e-6) < bekleme_s) {
    return BT::NodeStatus::FAILURE;
  }

  bb->set(anahtar::SON_YENIDEN_PLAN_TETIK_S, sim_t);
  const int sayac = karaTahtadanAl(bb, anahtar::YENIDEN_PLAN_SAYISI, 0);
  bb->set(anahtar::YENIDEN_PLAN_SAYISI, sayac + 1);

  YenidenPlanIstekCb cb;
  if (bb->get(anahtar::YENIDEN_PLAN_ISTEK_CB, cb) && cb) {
    if (!cb(sim_t)) {
      return BT::NodeStatus::FAILURE;
    }
  }
  return BT::NodeStatus::SUCCESS;
}

// --------------------------------------------------------------------------- YasakBildir
YasakBildir::YasakBildir(const std::string& ad, const BT::NodeConfig& ayar)
    : BT::SyncActionNode(ad, ayar) {}

BT::PortsList YasakBildir::providedPorts() {
  return {
      BT::InputPort<double>("mesafe_m", 15.0, "Yasak levhasinin bildirilecegi azami mesafe (m)"),
      BT::InputPort<double>("tekrar_yaricap_m", 8.0, "Ayni levhayi tekrar yayinlamama yaricapi (m)"),
  };
}

BT::NodeStatus YasakBildir::tick() {
  double mesafe_m = 15.0;
  double tekrar_yaricap_m = 8.0;
  if (auto m = getInput<double>("mesafe_m")) mesafe_m = m.value();
  if (auto r = getInput<double>("tekrar_yaricap_m")) tekrar_yaricap_m = r.value();

  const auto& bb = config().blackboard;
  if (!bb) return BT::NodeStatus::FAILURE;

  const std::string asama = karaTahtadanAl(bb, anahtar::LOK_ASAMA, std::string("bekleme"));
  if (asama != "hazir") return BT::NodeStatus::FAILURE;

  const std::string kaynak = karaTahtadanAl(bb, anahtar::KONUM_KAYNAK, std::string("yok"));
  const bool taze = karaTahtadanAl(bb, anahtar::KONUM_TAZE, false);
  const double v_xy = karaTahtadanAl(bb, anahtar::KONUM_VARYANS_XY, 0.0);
  const double v_yaw = karaTahtadanAl(bb, anahtar::KONUM_VARYANS_YAW, 0.0);
  const bool guvenilir =
      taze && ((kaynak == "local") ||
               (kaynak == "global" && std::isfinite(v_xy) && v_xy >= 0.0 && v_xy <= 4.0 &&
                std::isfinite(v_yaw) && v_yaw >= 0.0 && v_yaw <= 0.5));
  if (!guvenilir) return BT::NodeStatus::FAILURE;

  const std::string levha = karaTahtadanAl(bb, anahtar::LEVHA, std::string("yok"));
  if (levha != "sola_donulmez" && levha != "saga_donulmez" && levha != "girilmez") {
    return BT::NodeStatus::FAILURE;
  }

  const double levha_mesafe = karaTahtadanAl(bb, anahtar::LEVHA_MESAFE_M, sonsuzMesafe());
  if (!std::isfinite(levha_mesafe) || levha_mesafe < 0.0 || levha_mesafe >= mesafe_m) {
    return BT::NodeStatus::FAILURE;
  }

  const double on_x = karaTahtadanAl(bb, anahtar::ARAC_ON_X, 0.0);
  const double on_y = karaTahtadanAl(bb, anahtar::ARAC_ON_Y, 0.0);
  const double yaw = karaTahtadanAl(bb, anahtar::ARAC_YAW, 0.0);
  const double sx = on_x + levha_mesafe * std::cos(yaw);
  const double sy = on_y + levha_mesafe * std::sin(yaw);

  for (const auto& y : yayinlananlar_) {
    if (y.tur == levha && std::hypot(sx - y.x, sy - y.y) < tekrar_yaricap_m) {
      return BT::NodeStatus::FAILURE;
    }
  }

  yayinlananlar_.push_back({levha, sx, sy});
  const int sayac = karaTahtadanAl(bb, anahtar::YAYINLANAN_YASAK_SAYISI, 0);
  bb->set(anahtar::YAYINLANAN_YASAK_SAYISI, sayac + 1);

  if (levha == "girilmez") {
    const double sim_t = karaTahtadanAl(bb, anahtar::ZAMAN_S, 0.0);
    const int plan_surum = karaTahtadanAl(bb, anahtar::PLAN_SURUM, 0);
    bb->set(anahtar::SON_GIRILMEZ_YASAK_ZAMAN_S, sim_t);
    bb->set(anahtar::SON_GIRILMEZ_YASAK_PLAN_SURUM, plan_surum);
  }

  YasakYayinlaCb cb;
  if (bb->get(anahtar::YASAK_YAYINLA_CB, cb) && cb) {
    cb(levha, sx, sy);
  }
  return BT::NodeStatus::SUCCESS;
}

// --------------------------------------------------------------------------- TakilmaKurtar
TakilmaKurtar::TakilmaKurtar(const std::string& ad, const BT::NodeConfig& ayar)
    : BT::StatefulActionNode(ad, ayar) {}

BT::PortsList TakilmaKurtar::providedPorts() {
  return {
      BT::InputPort<double>("geri_hiz_ms", -0.8, "Geri vites hedef hizi (m/s, negatif)"),
      BT::InputPort<double>("geri_mesafe_m", 1.5, "Geri gidilecek mesafe (m)"),
      BT::InputPort<double>("max_sure_s", 6.0, "Geri vites azami suresi (s)"),
  };
}

BT::NodeStatus TakilmaKurtar::onStart() {
  const auto& bb = config().blackboard;
  bas_x_ = karaTahtadanAl(bb, anahtar::ARAC_X, 0.0);
  bas_y_ = karaTahtadanAl(bb, anahtar::ARAC_Y, 0.0);
  bas_t_ = karaTahtadanAl(bb, anahtar::ZAMAN_S, 0.0);
  return kontrolEt();
}

BT::NodeStatus TakilmaKurtar::onRunning() {
  return kontrolEt();
}

BT::NodeStatus TakilmaKurtar::kontrolEt() {
  double geri_hiz = -0.8;
  double geri_mesafe = 1.5;
  double max_sure = 6.0;
  if (auto h = getInput<double>("geri_hiz_ms")) geri_hiz = h.value();
  if (auto d = getInput<double>("geri_mesafe_m")) geri_mesafe = d.value();
  if (auto s = getInput<double>("max_sure_s")) max_sure = s.value();

  const auto& bb = config().blackboard;
  const double x = karaTahtadanAl(bb, anahtar::ARAC_X, bas_x_);
  const double y = karaTahtadanAl(bb, anahtar::ARAC_Y, bas_y_);
  const double sim_t = karaTahtadanAl(bb, anahtar::ZAMAN_S, bas_t_);
  if (sim_t < bas_t_) {
    bas_t_ = sim_t;
  }

  const double katedilen = std::hypot(x - bas_x_, y - bas_y_);
  const double gecen = sim_t - bas_t_;

  if (katedilen >= geri_mesafe || gecen >= max_sure) {
    if (bb) {
      bb->set(anahtar::KURTARMA_YAPILDI, true);
      bb->set(anahtar::TAKILMA_AKTIF, false);
      YenidenPlanIstekCb cb;
      if (bb->get(anahtar::YENIDEN_PLAN_ISTEK_CB, cb) && cb) {
        cb(sim_t);
      }
    }
    komutYaz(*this, bb, "dur", 0.0, "takilma_kurtarildi", "TakilmaKurtar");
    return BT::NodeStatus::SUCCESS;
  }

  komutYaz(*this, bb, "geri", (geri_hiz < 0.0) ? geri_hiz : -std::abs(geri_hiz),
           "takilma_kurtarma", "TakilmaKurtar");
  return BT::NodeStatus::RUNNING;
}

void TakilmaKurtar::onHalted() {
  const auto& bb = config().blackboard;
  if (bb) {
    bb->set(anahtar::KURTARMA_YAPILDI, true);
    bb->set(anahtar::TAKILMA_AKTIF, false);
  }
}

// --------------------------------------------------------------------------- ParkYeriSec
ParkYeriSec::ParkYeriSec(const std::string& ad, const BT::NodeConfig& ayar)
    : BT::SyncActionNode(ad, ayar) {}

BT::PortsList ParkYeriSec::providedPorts() {
  return {};
}

BT::NodeStatus ParkYeriSec::tick() {
  const auto& bb = config().blackboard;
  if (!bb) return BT::NodeStatus::FAILURE;

  std::vector<ParkYeriBilgisi> yerler;
  if (!bb->get(anahtar::PARK_YERLERI, yerler) || yerler.empty()) {
    return BT::NodeStatus::FAILURE;
  }

  std::vector<EngelKutusu2D> engeller;
  bb->get(anahtar::ENGEL_KUTULARI, engeller);

  std::vector<int> dolu_idler;
  for (const auto& y : yerler) {
    if (parkYeriDoluMu(y, engeller)) {
      dolu_idler.push_back(y.id);
    }
  }
  bb->set(anahtar::PARK_DOLU_YERLER, dolu_idler);

  const int mevcut_secili = karaTahtadanAl(bb, anahtar::PARK_SECILI_ID, -1);
  const std::string mevcut_durum = karaTahtadanAl(bb, anahtar::PARK_DURUM, std::string("bekliyor"));
  if (mevcut_secili >= 0 && (mevcut_durum == "manevra" || mevcut_durum == "duzeltme")) {
    const int istenen_id = karaTahtadanAl(bb, anahtar::PARK_PLANI_ISTENDI_ID, -1);
    if (istenen_id != mevcut_secili) {
      ParkPlaniIstekCb cb;
      if (bb->get(anahtar::PARK_PLANI_ISTEK_CB, cb) && cb) {
        cb(mevcut_secili);
      }
      bb->set(anahtar::PARK_PLANI_ISTENDI_ID, mevcut_secili);
    }
    return BT::NodeStatus::SUCCESS;
  }

  const double arac_x = karaTahtadanAl(bb, anahtar::ARAC_X, 0.0);
  const double arac_y = karaTahtadanAl(bb, anahtar::ARAC_Y, 0.0);

  const ParkYeriBilgisi* en_iyi = nullptr;
  double en_yakin_d = std::numeric_limits<double>::infinity();
  for (const auto& y : yerler) {
    if (y.levha != "park") continue;
    const bool dolu = std::find(dolu_idler.begin(), dolu_idler.end(), y.id) != dolu_idler.end();
    if (dolu) continue;
    const double d = std::hypot(y.merkez_x - arac_x, y.merkez_y - arac_y);
    if (d < en_yakin_d) {
      en_yakin_d = d;
      en_iyi = &y;
    }
  }

  if (!en_iyi) {
    bb->set(anahtar::PARK_SECILI_ID, -1);
    bb->set(anahtar::PARK_YERI, -1);
    bb->set(anahtar::PARK_DURUM, std::string("alan_dolu"));
    return BT::NodeStatus::FAILURE;
  }

  bb->set(anahtar::PARK_SECILI_ID, en_iyi->id);
  bb->set(anahtar::PARK_YERI, en_iyi->id);
  if (mevcut_durum != "manevra" && mevcut_durum != "duzeltme") {
    bb->set(anahtar::PARK_DURUM, std::string("secildi"));
  }
  const int istenen_id = karaTahtadanAl(bb, anahtar::PARK_PLANI_ISTENDI_ID, -1);
  if (istenen_id != en_iyi->id) {
    ParkPlaniIstekCb cb;
    if (bb->get(anahtar::PARK_PLANI_ISTEK_CB, cb) && cb) {
      cb(en_iyi->id);
    }
    bb->set(anahtar::PARK_PLANI_ISTENDI_ID, en_iyi->id);
  }
  return BT::NodeStatus::SUCCESS;
}

// --------------------------------------------------------------------------- ParkManevrasi
ParkManevrasi::ParkManevrasi(const std::string& ad, const BT::NodeConfig& ayar)
    : BT::StatefulActionNode(ad, ayar) {}

BT::PortsList ParkManevrasi::providedPorts() {
  return {
      BT::InputPort<double>("yaklasim_hiz", 1.0, "Park manevra hizi (m/s)"),
      BT::InputPort<double>("son_hiz", 0.6, "Son 3 m hizi (m/s)"),
      BT::InputPort<double>("son_mesafe_m", 3.0, "Yavas son yaklasim mesafesi (m)"),
      BT::InputPort<double>("varis_tolerans_m", 0.35, "Hedef poz varis toleransi (m)"),
      BT::InputPort<double>("max_heading_hata_deg", 5.0, "Duzeltme tetikleyecek heading hatasi (deg)"),
      BT::InputPort<double>("duzeltme_geri_hiz", -0.5, "Duzeltme geri vites hizi (m/s)"),
      BT::InputPort<double>("duzeltme_geri_m", 1.5, "Duzeltme geri mesafesi (m)"),
      BT::InputPort<double>("duzeltme_max_sure_s", 4.0, "Duzeltme geri azami suresi (s)"),
  };
}

BT::NodeStatus ParkManevrasi::onStart() {
  asama_ = Asama::ILERLE;
  return adim();
}

BT::NodeStatus ParkManevrasi::onRunning() {
  return adim();
}

void ParkManevrasi::onHalted() {
  asama_ = Asama::ILERLE;
}

BT::NodeStatus ParkManevrasi::adim() {
  double yaklasim_hiz = 1.0;
  double son_hiz = 0.6;
  double son_mesafe_m = 3.0;
  double varis_tolerans_m = 0.35;
  double max_heading_deg = 5.0;
  double duz_geri_hiz = -0.5;
  double duz_geri_m = 1.5;
  double duz_max_sure_s = 4.0;
  if (auto v = getInput<double>("yaklasim_hiz")) yaklasim_hiz = v.value();
  if (auto v = getInput<double>("son_hiz")) son_hiz = v.value();
  if (auto v = getInput<double>("son_mesafe_m")) son_mesafe_m = v.value();
  if (auto v = getInput<double>("varis_tolerans_m")) varis_tolerans_m = v.value();
  if (auto v = getInput<double>("max_heading_hata_deg")) max_heading_deg = v.value();
  if (auto v = getInput<double>("duzeltme_geri_hiz")) duz_geri_hiz = v.value();
  if (auto v = getInput<double>("duzeltme_geri_m")) duz_geri_m = v.value();
  if (auto v = getInput<double>("duzeltme_max_sure_s")) duz_max_sure_s = v.value();

  const auto& bb = config().blackboard;
  if (!bb) return BT::NodeStatus::FAILURE;

  const int secili_id = karaTahtadanAl(bb, anahtar::PARK_SECILI_ID, -1);
  std::vector<ParkYeriBilgisi> yerler;
  if (secili_id < 0 || !bb->get(anahtar::PARK_YERLERI, yerler)) {
    return BT::NodeStatus::FAILURE;
  }
  const ParkYeriBilgisi* yer = nullptr;
  for (const auto& y : yerler) {
    if (y.id == secili_id) {
      yer = &y;
      break;
    }
  }
  if (!yer) return BT::NodeStatus::FAILURE;

  const double on_uc_m = karaTahtadanAl(bb, anahtar::ARAC_ON_UC_M, 1.80);
  const double dingil_m = karaTahtadanAl(bb, anahtar::ARAC_DINGIL_M, 1.50);
  const double iz_m = karaTahtadanAl(bb, anahtar::ARAC_IZ_M, 1.30);
  const double arac_x = karaTahtadanAl(bb, anahtar::ARAC_X, 0.0);
  const double arac_y = karaTahtadanAl(bb, anahtar::ARAC_Y, 0.0);
  const double arac_yaw = karaTahtadanAl(bb, anahtar::ARAC_YAW, 0.0);
  const double hiz = karaTahtadanAl(bb, anahtar::HIZ_MS, 0.0);
  const double sim_t = karaTahtadanAl(bb, anahtar::ZAMAN_S, 0.0);

  double hx = 0.0, hy = 0.0, hyaw = 0.0;
  parkHedefPozu(*yer, on_uc_m, hx, hy, hyaw);
  const double dx = hx - arac_x;
  const double dy = hy - arac_y;
  const double dist = std::hypot(dx, dy);
  const double ileri = dx * std::cos(hyaw) + dy * std::sin(hyaw);
  const double yanal = -dx * std::sin(hyaw) + dy * std::cos(hyaw);

  if (asama_ == Asama::ILERLE) {
    const bool vardi = (dist <= varis_tolerans_m) ||
                       (ileri <= 0.10 && std::abs(yanal) <= 0.85 && dist <= 1.2);
    if (!vardi) {
      const double sinir = karaTahtadanAl(bb, anahtar::HIZ_SINIRI_MS, sonsuzMesafe());
      const double ham_v = (dist <= son_mesafe_m) ? son_hiz : yaklasim_hiz;
      const double v = std::max(0.0, std::min(ham_v, sinir));
      const std::string surus_modu =
          karaTahtadanAl(bb, anahtar::SURUS_MODU_ISTENEN, std::string("waypoint"));
      const std::string neden = (dist <= son_mesafe_m) ? "park_son_yaklasim" : "park_manevra";
      bb->set(anahtar::PARK_DURUM, std::string("manevra"));
      komutYaz(*this, bb, surus_modu, v, neden, "ParkManevrasi");
      return BT::NodeStatus::RUNNING;
    }
    asama_ = Asama::DUR_KONTROL;
  }

  if (asama_ == Asama::DUR_KONTROL) {
    komutYaz(*this, bb, "dur", 0.0, "park_dur_kontrol", "ParkManevrasi");
    if (!std::isfinite(hiz) || std::abs(hiz) >= 0.05) {
      return BT::NodeStatus::RUNNING;
    }

    const double heading_err_deg = std::abs(aciFarkRad(arac_yaw, hyaw)) * 180.0 / M_PI;
    const bool duzeltme_yapildi = karaTahtadanAl(bb, anahtar::PARK_DUZELTME_YAPILDI, false);
    if (heading_err_deg > max_heading_deg && !duzeltme_yapildi) {
      bb->set(anahtar::PARK_DUZELTME_YAPILDI, true);
      bb->set(anahtar::PARK_DURUM, std::string("duzeltme"));
      geri_bas_x_ = arac_x;
      geri_bas_y_ = arac_y;
      geri_bas_t_ = sim_t;
      asama_ = Asama::DUZELTME_GERI;
      const double v_geri = (duz_geri_hiz < 0.0) ? duz_geri_hiz : -std::abs(duz_geri_hiz);
      komutYaz(*this, bb, "geri", v_geri, "park_duzeltme_geri", "ParkManevrasi");
      return BT::NodeStatus::RUNNING;
    }

    std::vector<EngelKutusu2D> engeller;
    bb->get(anahtar::ENGEL_KUTULARI, engeller);
    const auto sonuc = parkSonucuHesapla(*yer, arac_x, arac_y, arac_yaw, dingil_m, iz_m, engeller);
    bb->set(anahtar::PARK_SONUCU, sonuc.sonuc);
    bb->set(anahtar::PARK_DURUM, sonuc.sonuc);
    bb->set(anahtar::PARK_PUAN, sonuc.puan);
    bb->set(anahtar::PARK_ICERDE_TEKER, sonuc.icerde_teker);
    bb->set(anahtar::PARK_TAMAMLANDI, true);
    komutYaz(*this, bb, "dur", 0.0, "park_" + sonuc.sonuc, "ParkManevrasi");
    return BT::NodeStatus::SUCCESS;
  }

  if (asama_ == Asama::DUZELTME_GERI) {
    if (sim_t < geri_bas_t_) {
      geri_bas_t_ = sim_t;
    }
    const double katedilen = std::hypot(arac_x - geri_bas_x_, arac_y - geri_bas_y_);
    const double gecen = sim_t - geri_bas_t_;
    if (katedilen >= duz_geri_m || gecen >= duz_max_sure_s) {
      ParkPlaniIstekCb cb;
      if (bb->get(anahtar::PARK_PLANI_ISTEK_CB, cb) && cb) {
        cb(yer->id);
      }
      geri_dur_bas_t_ = sim_t;
      asama_ = Asama::GERI_DUR_BEKLE;
      komutYaz(*this, bb, "dur", 0.0, "park_duzeltme_bekle", "ParkManevrasi");
      return BT::NodeStatus::RUNNING;
    }
    const double v_geri = (duz_geri_hiz < 0.0) ? duz_geri_hiz : -std::abs(duz_geri_hiz);
    komutYaz(*this, bb, "geri", v_geri, "park_duzeltme_geri", "ParkManevrasi");
    return BT::NodeStatus::RUNNING;
  }

  // GERI_DUR_BEKLE
  if (sim_t < geri_dur_bas_t_) {
    geri_dur_bas_t_ = sim_t;
  }
  komutYaz(*this, bb, "dur", 0.0, "park_duzeltme_bekle", "ParkManevrasi");
  if (std::isfinite(hiz) && std::abs(hiz) < 0.05 && (sim_t - geri_dur_bas_t_) >= 0.2) {
    asama_ = Asama::ILERLE;
    bb->set(anahtar::PARK_DURUM, std::string("manevra"));
  }
  return BT::NodeStatus::RUNNING;
}

}  // namespace mergen_davranis
