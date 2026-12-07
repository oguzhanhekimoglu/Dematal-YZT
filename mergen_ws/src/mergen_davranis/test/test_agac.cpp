#include <behaviortree_cpp/bt_factory.h>
#include <gtest/gtest.h>

#include <cmath>
#include <string>
#include <vector>

#include "mergen_davranis/algi_isleyici.hpp"
#include "mergen_davranis/arac_olculeri.hpp"
#include "mergen_davranis/dugumler/dugum_kayit.hpp"
#include "mergen_davranis/gorev_turu.hpp"
#include "mergen_davranis/hedef_takibi.hpp"
#include "mergen_davranis/kara_tahta_anahtarlari.hpp"
#include "mergen_davranis/lokalizasyon_asama.hpp"
#include "mergen_davranis/park_geometri.hpp"
#include "mergen_davranis/plan_takibi.hpp"

namespace {

using namespace mergen_davranis;

BT::Blackboard::Ptr sahteKaraTahtaOlustur() {
  auto bb = BT::Blackboard::create();

  // Guvenli konum, normal seyir baslangici (lokalizasyon hazir)
  bb->set(anahtar::ZAMAN_S, 10.0);
  bb->set(anahtar::LOK_ASAMA, std::string("hazir"));
  bb->set(anahtar::KONUM_TAZE, true);
  bb->set(anahtar::KONUM_KAYNAK, std::string("global"));
  bb->set(anahtar::KONUM_VARYANS_XY, 0.25);
  bb->set(anahtar::KONUM_VARYANS_YAW, 0.02);
  bb->set(anahtar::ARAC_X, 0.0);
  bb->set(anahtar::ARAC_Y, 0.0);
  bb->set(anahtar::ARAC_YAW, 0.0);
  bb->set(anahtar::ARAC_ON_X, 2.10);
  bb->set(anahtar::ARAC_ON_Y, 0.0);
  bb->set(anahtar::HIZ_MS, 2.5);
  bb->set(anahtar::KOPRU_MOD, std::string("waypoint"));

  // Ornek 2 yolcu duragi + 1 park girisi
  std::vector<GorevBilgisi> noktalar = {
      {"gorev_1", "yolcu", 25.0, 0.0, true},
      {"gorev_2", "yolcu", 60.0, 0.0, true},
      {"park_giris", "park_giris", 90.0, 0.0, true},
  };
  bb->set(anahtar::HEDEFLER_HAZIR, true);
  bb->set(anahtar::GOREV_INDEKSI, 0);
  bb->set(anahtar::TOPLAM_GOREV, 2);
  bb->set(anahtar::MEVCUT_GOREV_ADI, std::string("gorev_1"));
  bb->set(anahtar::MEVCUT_GOREV_TURU, std::string("yolcu"));
  bb->set(anahtar::MEVCUT_GOREV_MESAFE_M, 22.9);
  bb->set(anahtar::PARK_VAR, true);
  bb->set(anahtar::PARK_MESAFE_M, 87.9);
  bb->set(anahtar::GOREV_NOKTALARI, noktalar);
  bb->set(anahtar::HEDEF_GECILDI, false);
  bb->set(anahtar::HEDEF_KACIRILDI, false);
  bb->set(anahtar::HEDEF_EN_YAKIN_M, -1.0);
  bb->set(anahtar::HEDEF_ILERI_MESAFE_M, 22.9);
  bb->set(anahtar::HEDEF_YANAL_MESAFE_M, 0.0);
  bb->set(anahtar::YANAL_SINIR_M, 1.75);
  bb->set(anahtar::GECIS_YANAL_SINIR_M, 5.0);
  bb->set(anahtar::SON_GOREV_VAR, false);
  bb->set(anahtar::SON_GOREV_ADI, std::string(""));
  bb->set(anahtar::SON_GOREV_DURUS_MESAFE_M, -1.0);
  bb->set(anahtar::SON_GOREV_ILERI_MESAFE_M, sonsuzMesafe());
  bb->set(anahtar::SON_GOREV_YANAL_MESAFE_M, 0.0);
  bb->set(anahtar::SON_GOREV_TOLERANS_ICINDE, false);
  bb->set(anahtar::SON_GOREV_DURUM, std::string(""));
  bb->set(anahtar::SON_GOREV_PUAN, 0);
  bb->set(anahtar::SON_GOREV_KAYIT_SAYACI, 0);

  // Temiz algi
  bb->set(anahtar::LEVHA, std::string("yok"));
  bb->set(anahtar::LEVHA_MESAFE_M, sonsuzMesafe());
  bb->set(anahtar::ISIK, std::string("yok"));
  bb->set(anahtar::ISIK_MESAFE_M, sonsuzMesafe());
  bb->set(anahtar::SON_YESIL_KALKIS_S, -1.0);
  bb->set(anahtar::ENGEL_MESAFE_M, sonsuzMesafe());
  bb->set(anahtar::DINAMIK_ENGEL_VAR, false);
  bb->set(anahtar::DINAMIK_ENGEL_TUR, std::string("yok"));
  bb->set(anahtar::DINAMIK_ENGEL_MESAFE_M, sonsuzMesafe());
  bb->set(anahtar::STATIK_ENGEL_MESAFE_M, sonsuzMesafe());
  bb->set(anahtar::STATIK_KORIDOR_ETKIN, false);
  bb->set(anahtar::STATIK_KORIDOR_ENGEL_MESAFE_M, sonsuzMesafe());
  bb->set(anahtar::YEREL_DURUM, std::string("serbest"));
  bb->set(anahtar::YEREL_TARAF, std::string("yok"));
  bb->set(anahtar::YEREL_KAYDIRMA_M, 0.0);
  bb->set(anahtar::YEREL_ENGEL_S_M, sonsuzMesafe());
  bb->set(anahtar::YEREL_PLAN_HAZIR, false);
  bb->set(anahtar::TAKILMA_SAYISI, 0);
  bb->set(anahtar::KURTARMA_YAPILDI, false);
  bb->set(anahtar::TAKILMA_AKTIF, false);
  bb->set(anahtar::TAKILMA_KILIT, false);
  bb->set(anahtar::YAYA_VAR, false);

  bb->set(anahtar::SURUS_MODU_ISTENEN, std::string("waypoint"));
  bb->set(anahtar::HIZ_SINIRI_MS, sonsuzMesafe());
  bb->set(anahtar::SON_BEKLEME_BITIS_S, -1.0);
  bb->set(anahtar::SON_DUR_LEVHASI_BITIS_S, -1.0);
  bb->set(anahtar::DUR_LEVHASI_KILIT, false);
  bb->set(anahtar::KOMUT_MOD, std::string("dur"));
  bb->set(anahtar::KOMUT_HIZ, 0.0);
  bb->set(anahtar::KOMUT_NEDEN, std::string(""));
  bb->set(anahtar::ETKIN_EYLEM, std::string(""));
  bb->set(anahtar::ETKIN_DUGUM, std::string(""));
  bb->set(anahtar::PARK_TAMAMLANDI, false);
  bb->set(anahtar::PLAN_HAZIR, false);
  bb->set(anahtar::PLAN_SURUM, 0);
  bb->set(anahtar::PLAN_YANAL_MESAFE_M, -1.0);
  bb->set(anahtar::PLAN_YON_FARK_DEG, 0.0);
  bb->set(anahtar::YENIDEN_PLAN_BEKLEME_DEVAM, false);
  bb->set(anahtar::YENIDEN_PLAN_SAYISI, 0);
  bb->set(anahtar::SON_YENIDEN_PLAN_ZAMAN_S, -1.0);
  bb->set(anahtar::SON_YENIDEN_PLAN_BASARILI, false);
  bb->set(anahtar::SON_YENIDEN_PLAN_MESAJ, std::string(""));
  bb->set(anahtar::SON_YENIDEN_PLAN_TETIK_S, -1.0);
  bb->set(anahtar::YAYINLANAN_YASAK_SAYISI, 0);
  bb->set(anahtar::SON_GIRILMEZ_YASAK_ZAMAN_S, -1.0);
  bb->set(anahtar::SON_GIRILMEZ_YASAK_PLAN_SURUM, -1);
  bb->set(anahtar::ARAC_ON_UC_M, 1.80);
  bb->set(anahtar::ARAC_DINGIL_M, 1.50);
  bb->set(anahtar::ARAC_UZUNLUK_M, 2.08);
  bb->set(anahtar::ARAC_GENISLIK_M, 1.22);
  bb->set(anahtar::ARAC_IZ_M, 1.30);
  bb->set(anahtar::PARK_YERLERI_HAZIR, false);
  bb->set(anahtar::PARK_GIRIS_ULASILDI, false);
  bb->set(anahtar::PARK_GIRIS_ZAMANI_S, -1.0);
  bb->set(anahtar::PARK_AKTIF, false);
  bb->set(anahtar::PARK_SECILI_ID, -1);
  bb->set(anahtar::PARK_YERI, -1);
  bb->set(anahtar::PARK_DURUM, std::string("bekliyor"));
  bb->set(anahtar::PARK_SONUCU, std::string(""));
  bb->set(anahtar::PARK_PUAN, 0);
  bb->set(anahtar::PARK_ICERDE_TEKER, 0);
  bb->set(anahtar::PARK_DUZELTME_YAPILDI, false);
  bb->set(anahtar::PARK_PLANI_ISTENDI_ID, -1);
  return bb;
}

BT::NodeStatus agaciTickle(BT::Tree& agac, const BT::Blackboard::Ptr& bb, double dt_s = 0.1) {
  double t = 0.0;
  bb->get(anahtar::ZAMAN_S, t);
  bb->set(anahtar::ZAMAN_S, t + dt_s);
  bb->set(anahtar::HIZ_SINIRI_MS, sonsuzMesafe());
  return agac.tickOnce();
}

std::string metinAl(const BT::Blackboard::Ptr& bb, const char* k) {
  std::string v;
  bb->get(k, v);
  return v;
}

double sayiAl(const BT::Blackboard::Ptr& bb, const char* k) {
  double v = -1.0;
  bb->get(k, v);
  return v;
}

}  // namespace

TEST(DavranisAgaciTest, XmlYuklenirVeBilinmeyenDugumYok) {
  BT::BehaviorTreeFactory fabrika;
  dugumleriKaydet(fabrika);
  auto bb = sahteKaraTahtaOlustur();

  BT::Tree agac;
  ASSERT_NO_THROW(agac = fabrika.createTreeFromFile(YARISMA_XML_YOLU, bb));

  BT::NodeStatus durum = agaciTickle(agac, bb);
  EXPECT_EQ(durum, BT::NodeStatus::SUCCESS);
  EXPECT_EQ(metinAl(bb, anahtar::KOMUT_MOD), "waypoint");
  EXPECT_NEAR(sayiAl(bb, anahtar::KOMUT_HIZ), 3.0, 1e-6);
  EXPECT_EQ(metinAl(bb, anahtar::ETKIN_EYLEM), "RotaSur");
}

TEST(DavranisAgaciTest, KirmiziIsiktaDurYesildeDevam) {
  BT::BehaviorTreeFactory fabrika;
  dugumleriKaydet(fabrika);
  auto bb = sahteKaraTahtaOlustur();
  auto agac = fabrika.createTreeFromFile(YARISMA_XML_YOLU, bb);

  bb->set(anahtar::ISIK, std::string("kirmizi"));
  agaciTickle(agac, bb);
  EXPECT_EQ(metinAl(bb, anahtar::KOMUT_MOD), "dur");
  EXPECT_DOUBLE_EQ(sayiAl(bb, anahtar::KOMUT_HIZ), 0.0);
  EXPECT_EQ(metinAl(bb, anahtar::KOMUT_NEDEN), "kirmizi_isik");

  // Yesile donunce ilk tick'te suruse doner
  bb->set(anahtar::ISIK, std::string("yesil"));
  agaciTickle(agac, bb);
  EXPECT_EQ(metinAl(bb, anahtar::KOMUT_MOD), "waypoint");
  EXPECT_GT(sayiAl(bb, anahtar::KOMUT_HIZ), 0.0);
}

TEST(DavranisAgaciTest, EngelYakinKenVeYayadaDur) {
  BT::BehaviorTreeFactory fabrika;
  dugumleriKaydet(fabrika);
  auto bb = sahteKaraTahtaOlustur();
  auto agac = fabrika.createTreeFromFile(YARISMA_XML_YOLU, bb);

  bb->set(anahtar::ENGEL_MESAFE_M, 3.5);
  agaciTickle(agac, bb);
  EXPECT_EQ(metinAl(bb, anahtar::KOMUT_MOD), "dur");
  EXPECT_DOUBLE_EQ(sayiAl(bb, anahtar::KOMUT_HIZ), 0.0);
  EXPECT_EQ(metinAl(bb, anahtar::KOMUT_NEDEN), "engel_yakin");

  bb->set(anahtar::ENGEL_MESAFE_M, sonsuzMesafe());
  bb->set(anahtar::YAYA_VAR, true);
  agaciTickle(agac, bb);
  EXPECT_EQ(metinAl(bb, anahtar::KOMUT_MOD), "dur");
  EXPECT_DOUBLE_EQ(sayiAl(bb, anahtar::KOMUT_HIZ), 0.0);
  EXPECT_EQ(metinAl(bb, anahtar::ETKIN_EYLEM), "AcilDur");
}

TEST(DavranisAgaciTest, DuraktaBekleSonraDevam) {
  BT::BehaviorTreeFactory fabrika;
  dugumleriKaydet(fabrika);
  auto bb = sahteKaraTahtaOlustur();
  auto agac = fabrika.createTreeFromFile(YARISMA_XML_YOLU, bb);

  // Arac on ucu gorev_1 duragina 0.4 m mesafede (+-1 m icinde) durmus halde
  bb->set(anahtar::ARAC_ON_X, 24.6);
  bb->set(anahtar::MEVCUT_GOREV_MESAFE_M, 0.4);
  bb->set(anahtar::HEDEF_ILERI_MESAFE_M, 0.4);
  bb->set(anahtar::HIZ_MS, 0.0);

  BT::NodeStatus s0 = agaciTickle(agac, bb, 0.1);
  EXPECT_EQ(s0, BT::NodeStatus::RUNNING);
  EXPECT_EQ(metinAl(bb, anahtar::KOMUT_MOD), "dur");
  EXPECT_EQ(metinAl(bb, anahtar::ETKIN_EYLEM), "Bekle");

  // 10 saniye sonra hala durakta bekliyor olmali (sartname 15-20 s, XML 17 s)
  for (int i = 0; i < 100; ++i) {
    s0 = agaciTickle(agac, bb, 0.1);
  }
  EXPECT_EQ(s0, BT::NodeStatus::RUNNING);
  EXPECT_EQ(metinAl(bb, anahtar::KOMUT_MOD), "dur");

  int idx = -1;
  bb->get(anahtar::GOREV_INDEKSI, idx);
  EXPECT_EQ(idx, 0);

  // 7.5 saniye daha ilerle (toplam 17.5 s > 17.0 s): Bekle biter, SiradakiGorev calisir
  for (int i = 0; i < 75; ++i) {
    agaciTickle(agac, bb, 0.1);
  }
  bb->get(anahtar::GOREV_INDEKSI, idx);
  EXPECT_EQ(idx, 1);
  EXPECT_EQ(metinAl(bb, anahtar::MEVCUT_GOREV_ADI), "gorev_2");

  // Bir sonraki tick'te siradaki hedefe surer
  agaciTickle(agac, bb, 0.1);
  EXPECT_EQ(metinAl(bb, anahtar::KOMUT_MOD), "waypoint");
  EXPECT_GT(sayiAl(bb, anahtar::KOMUT_HIZ), 0.0);
}

TEST(DavranisAgaciTest, KonumGuvenilmezseDur) {
  BT::BehaviorTreeFactory fabrika;
  dugumleriKaydet(fabrika);
  auto bb = sahteKaraTahtaOlustur();
  auto agac = fabrika.createTreeFromFile(YARISMA_XML_YOLU, bb);

  // 1) Odometri bayat
  bb->set(anahtar::KONUM_TAZE, false);
  agaciTickle(agac, bb);
  EXPECT_EQ(metinAl(bb, anahtar::KOMUT_MOD), "dur");
  EXPECT_DOUBLE_EQ(sayiAl(bb, anahtar::KOMUT_HIZ), 0.0);
  EXPECT_EQ(metinAl(bb, anahtar::ETKIN_EYLEM), "AcilDur");

  // 2) Taze ama kovaryans cok yuksek (std > 2 m -> var > 4.0)
  bb->set(anahtar::KONUM_TAZE, true);
  bb->set(anahtar::KONUM_VARYANS_XY, 9.0);
  agaciTickle(agac, bb);
  EXPECT_EQ(metinAl(bb, anahtar::KOMUT_MOD), "dur");
  EXPECT_DOUBLE_EQ(sayiAl(bb, anahtar::KOMUT_HIZ), 0.0);
  EXPECT_EQ(metinAl(bb, anahtar::ETKIN_EYLEM), "AcilDur");
}

TEST(DavranisAgaciTest, GorevlerBitinceParkEt) {
  BT::BehaviorTreeFactory fabrika;
  dugumleriKaydet(fabrika);
  auto bb = sahteKaraTahtaOlustur();
  auto agac = fabrika.createTreeFromFile(YARISMA_XML_YOLU, bb);

  // Tum yolcu gorevleri bitti
  bb->set(anahtar::GOREV_INDEKSI, 2);
  bb->set(anahtar::MEVCUT_GOREV_ADI, std::string("yok"));
  bb->set(anahtar::MEVCUT_GOREV_TURU, std::string("yok"));
  bb->set(anahtar::MEVCUT_GOREV_MESAFE_M, -1.0);

  // Park girisine 6 m mesafede yavas yaklasim
  bb->set(anahtar::PARK_MESAFE_M, 6.0);
  bb->set(anahtar::HEDEF_ILERI_MESAFE_M, 6.0);
  bb->set(anahtar::HEDEF_YANAL_MESAFE_M, 0.0);
  agaciTickle(agac, bb);
  EXPECT_EQ(metinAl(bb, anahtar::KOMUT_MOD), "waypoint");
  EXPECT_NEAR(sayiAl(bb, anahtar::KOMUT_HIZ), 1.5, 1e-6);

  // Park girisine +-1 m icinde varinca ParkEt durdurur
  bb->set(anahtar::PARK_MESAFE_M, 0.5);
  bb->set(anahtar::HEDEF_ILERI_MESAFE_M, 0.5);
  agaciTickle(agac, bb);
  EXPECT_EQ(metinAl(bb, anahtar::KOMUT_MOD), "dur");
  EXPECT_DOUBLE_EQ(sayiAl(bb, anahtar::KOMUT_HIZ), 0.0);
  EXPECT_EQ(metinAl(bb, anahtar::ETKIN_EYLEM), "ParkEt");

  bool park_bitti = false;
  bb->get(anahtar::PARK_TAMAMLANDI, park_bitti);
  EXPECT_TRUE(park_bitti);
}

TEST(DavranisAgaciTest, DurLevhasiVeYayaGecidiHizSiniri) {
  BT::BehaviorTreeFactory fabrika;
  dugumleriKaydet(fabrika);
  auto bb = sahteKaraTahtaOlustur();
  auto agac = fabrika.createTreeFromFile(YARISMA_XML_YOLU, bb);

  // Yaya gecidi levhasinda hiz 1.8 m/s'ye sinirlanir
  bb->set(anahtar::LEVHA, std::string("yaya_gecidi"));
  bb->set(anahtar::LEVHA_MESAFE_M, 10.0);
  agaciTickle(agac, bb);
  EXPECT_EQ(metinAl(bb, anahtar::KOMUT_MOD), "waypoint");
  EXPECT_NEAR(sayiAl(bb, anahtar::KOMUT_HIZ), 1.8, 1e-6);

  // DUR levhasi: once tam durmayi bekle, ardindan 3 s bekle ve yoksay penceresinde suruse gec
  bb->set(anahtar::LEVHA, std::string("dur"));
  bb->set(anahtar::LEVHA_MESAFE_M, 4.0);
  EXPECT_EQ(agaciTickle(agac, bb, 0.1), BT::NodeStatus::RUNNING);
  EXPECT_EQ(metinAl(bb, anahtar::KOMUT_MOD), "dur");
  EXPECT_EQ(metinAl(bb, anahtar::ETKIN_EYLEM), "TamDurBekle");

  bb->set(anahtar::HIZ_MS, 0.0);
  for (int i = 0; i < 32; ++i) {
    agaciTickle(agac, bb, 0.1);
  }
  agaciTickle(agac, bb, 0.1);
  EXPECT_EQ(metinAl(bb, anahtar::KOMUT_MOD), "waypoint");
}

TEST(DavranisAgaciTest, BaslangicBeklemedeDur) {
  BT::BehaviorTreeFactory fabrika;
  dugumleriKaydet(fabrika);
  auto bb = sahteKaraTahtaOlustur();
  bb->set(anahtar::LOK_ASAMA, std::string("bekleme"));
  bb->set(anahtar::KONUM_KAYNAK, std::string("local"));
  bb->set(anahtar::HEDEFLER_HAZIR, false);
  // Durak mesafesi yakin veya levha olsa bile bekleme asamasinda arac durur
  bb->set(anahtar::LEVHA, std::string("dur"));
  bb->set(anahtar::LEVHA_MESAFE_M, 3.0);

  auto agac = fabrika.createTreeFromFile(YARISMA_XML_YOLU, bb);
  BT::NodeStatus durum = agaciTickle(agac, bb);
  EXPECT_EQ(durum, BT::NodeStatus::SUCCESS);
  EXPECT_EQ(metinAl(bb, anahtar::KOMUT_MOD), "dur");
  EXPECT_DOUBLE_EQ(sayiAl(bb, anahtar::KOMUT_HIZ), 0.0);
  EXPECT_EQ(metinAl(bb, anahtar::KOMUT_NEDEN), "baslangic_bekleme");
  EXPECT_EQ(metinAl(bb, anahtar::ETKIN_EYLEM), "Dur");
}

TEST(DavranisAgaciTest, YonAramaRotaSurVeKirmiziIsiktaDur) {
  BT::BehaviorTreeFactory fabrika;
  dugumleriKaydet(fabrika);
  auto bb = sahteKaraTahtaOlustur();
  bb->set(anahtar::LOK_ASAMA, std::string("yon_arama"));
  bb->set(anahtar::KONUM_KAYNAK, std::string("local"));
  bb->set(anahtar::HEDEFLER_HAZIR, false);
  // Baslangic dali Levhalar ve Gorev'den once oldugu icin dur levhasi yon aramayi kesmez
  bb->set(anahtar::LEVHA, std::string("dur"));
  bb->set(anahtar::LEVHA_MESAFE_M, 3.0);

  auto agac = fabrika.createTreeFromFile(YARISMA_XML_YOLU, bb);
  BT::NodeStatus durum = agaciTickle(agac, bb);
  EXPECT_EQ(durum, BT::NodeStatus::SUCCESS);
  EXPECT_EQ(metinAl(bb, anahtar::KOMUT_MOD), "waypoint");
  EXPECT_NEAR(sayiAl(bb, anahtar::KOMUT_HIZ), 2.0, 1e-6);
  EXPECT_EQ(metinAl(bb, anahtar::KOMUT_NEDEN), "yon_arama");
  EXPECT_EQ(metinAl(bb, anahtar::ETKIN_EYLEM), "RotaSur");

  // Kirmizi isik TrafikIsigi alt agaciyla yon arama sirasinda da araci durdurur
  bb->set(anahtar::ISIK, std::string("kirmizi"));
  agaciTickle(agac, bb);
  EXPECT_EQ(metinAl(bb, anahtar::KOMUT_MOD), "dur");
  EXPECT_DOUBLE_EQ(sayiAl(bb, anahtar::KOMUT_HIZ), 0.0);
  EXPECT_EQ(metinAl(bb, anahtar::KOMUT_NEDEN), "kirmizi_isik");

  // Engel Guvenlik alt agaciyla yon arama sirasinda da araci durdurur
  bb->set(anahtar::ISIK, std::string("yesil"));
  bb->set(anahtar::ENGEL_MESAFE_M, 4.0);
  agaciTickle(agac, bb);
  EXPECT_EQ(metinAl(bb, anahtar::KOMUT_MOD), "dur");
  EXPECT_DOUBLE_EQ(sayiAl(bb, anahtar::KOMUT_HIZ), 0.0);
  EXPECT_EQ(metinAl(bb, anahtar::KOMUT_NEDEN), "engel_yakin");

  // Engel kalkinca tekrar 2.0 m/s yon aramaya doner
  bb->set(anahtar::ENGEL_MESAFE_M, sonsuzMesafe());
  agaciTickle(agac, bb);
  EXPECT_EQ(metinAl(bb, anahtar::KOMUT_MOD), "waypoint");
  EXPECT_NEAR(sayiAl(bb, anahtar::KOMUT_HIZ), 2.0, 1e-6);
  EXPECT_EQ(metinAl(bb, anahtar::KOMUT_NEDEN), "yon_arama");
}

TEST(DavranisAgaciTest, YonAramaYerelVaryansKucukseKonumGuvenilirVeHazirGecisi) {
  BT::BehaviorTreeFactory fabrika;
  dugumleriKaydet(fabrika);
  auto bb = sahteKaraTahtaOlustur();
  bb->set(anahtar::HEDEFLER_HAZIR, false);
  auto agac = fabrika.createTreeFromFile(YARISMA_XML_YOLU, bb);

  LokalizasyonTakibi::Ayarlar ayar;
  ayar.baslangic_bekleme_s = 12.0;
  ayar.gps_kullan = true;
  LokalizasyonTakibi takip(ayar);

  OdometriDurumu global_odom;
  global_odom.alindi = true;
  global_odom.varyans_xy = 25.0;  // Datum yokken global varyansi cok buyuk (> 4.0)
  global_odom.varyans_yaw = 1.2;

  OdometriDurumu local_odom;
  local_odom.alindi = true;
  local_odom.hiz_x = 0.0;
  local_odom.varyans_xy = 0.04;   // Yerel EKF varyansi kucuk
  local_odom.varyans_yaw = 0.01;

  auto uygulaVeTickle = [&](double t) {
    auto s = takip.guncelle(t, true, global_odom, true, local_odom, false, 0.0);
    bb->set(anahtar::ZAMAN_S, t);
    bb->set(anahtar::LOK_ASAMA, s.lok_asama);
    bb->set(anahtar::KONUM_TAZE, s.konum_taze);
    bb->set(anahtar::KONUM_KAYNAK, s.konum_kaynak);
    bb->set(anahtar::KONUM_VARYANS_XY, s.aktif_odom.varyans_xy);
    bb->set(anahtar::KONUM_VARYANS_YAW, s.aktif_odom.varyans_yaw);
    bb->set(anahtar::HIZ_SINIRI_MS, sonsuzMesafe());
    return std::make_pair(s, agac.tickOnce());
  };

  // 0..11.9 s dururken bekleme asamasinda (global buyuk olsa da yerel secilir)
  auto ilk = uygulaVeTickle(1.0);
  EXPECT_EQ(ilk.first.lok_asama, "bekleme");
  EXPECT_EQ(ilk.first.konum_kaynak, "local");
  EXPECT_EQ(metinAl(bb, anahtar::KOMUT_NEDEN), "baslangic_bekleme");

  // 12.0 s dolunca yon_arama baslar; global varyans 25.0 olsa da KonumGuvenilirMi SUCCESS
  auto yon = uygulaVeTickle(13.0);
  EXPECT_EQ(yon.first.lok_asama, "yon_arama");
  EXPECT_EQ(yon.first.konum_kaynak, "local");
  EXPECT_EQ(yon.second, BT::NodeStatus::SUCCESS);
  EXPECT_EQ(metinAl(bb, anahtar::KOMUT_MOD), "waypoint");
  EXPECT_NEAR(sayiAl(bb, anahtar::KOMUT_HIZ), 2.0, 1e-6);
  EXPECT_EQ(metinAl(bb, anahtar::KOMUT_NEDEN), "yon_arama");

  // /odometry/gps gelince hazir asamasina ve global kaynaga gecer
  takip.datumKuruldu();
  auto hazir_kotu_global = uygulaVeTickle(20.0);
  EXPECT_EQ(hazir_kotu_global.first.lok_asama, "hazir");
  EXPECT_EQ(hazir_kotu_global.first.konum_kaynak, "global");
  EXPECT_EQ(metinAl(bb, anahtar::ETKIN_EYLEM), "AcilDur");

  // Global varyans normale donunce normal Gorev akisi (3.0 m/s) baslar
  global_odom.varyans_xy = 0.25;
  global_odom.varyans_yaw = 0.02;
  bb->set(anahtar::HEDEFLER_HAZIR, true);
  auto hazir_iyi_global = uygulaVeTickle(20.5);
  EXPECT_EQ(hazir_iyi_global.first.lok_asama, "hazir");
  EXPECT_EQ(metinAl(bb, anahtar::KOMUT_MOD), "waypoint");
  EXPECT_NEAR(sayiAl(bb, anahtar::KOMUT_HIZ), 3.0, 1e-6);
  EXPECT_EQ(metinAl(bb, anahtar::KOMUT_NEDEN), "rota_sur");
}

TEST(DavranisAgaciTest, BeklemeSayaciHareketEdinceSifirlanmazVeGpsKullanFalse) {
  LokalizasyonTakibi::Ayarlar ayar;
  ayar.baslangic_bekleme_s = 12.0;
  ayar.gps_kullan = false;
  LokalizasyonTakibi takip(ayar);

  OdometriDurumu global_odom;
  OdometriDurumu local_odom;
  local_odom.alindi = true;
  local_odom.hiz_x = 0.0;
  local_odom.varyans_xy = 0.05;
  local_odom.varyans_yaw = 0.01;

  // Ilk mesaj (t=0) + 5 s durma
  takip.guncelle(0.0, false, global_odom, true, local_odom, false, 0.0);
  auto s1 = takip.guncelle(5.0, false, global_odom, true, local_odom, false, 0.0);
  EXPECT_EQ(s1.lok_asama, "bekleme");
  EXPECT_NEAR(takip.durarakGecenSure(), 5.0, 1e-6);

  // 3 s hareket ederken sayac sifirlanmaz ama artmaz
  local_odom.hiz_x = 1.2;
  auto s2 = takip.guncelle(8.0, false, global_odom, true, local_odom, false, 0.0);
  EXPECT_EQ(s2.lok_asama, "bekleme");
  EXPECT_NEAR(takip.durarakGecenSure(), 5.0, 1e-6);

  // Tekrar durunca kalan 7 s sayilir; gps_kullan=false oldugu icin dogrudan hazir + local
  local_odom.hiz_x = 0.0;
  auto s3 = takip.guncelle(15.0, false, global_odom, true, local_odom, false, 0.0);
  EXPECT_NEAR(takip.durarakGecenSure(), 12.0, 1e-6);
  EXPECT_EQ(s3.lok_asama, "hazir");
  EXPECT_EQ(s3.konum_kaynak, "local");
}

TEST(DavranisAgaciTest, KonumKaynakYoksaKonumGuvenilirMiFailure) {
  BT::BehaviorTreeFactory fabrika;
  dugumleriKaydet(fabrika);
  auto bb = sahteKaraTahtaOlustur();
  bb->set(anahtar::LOK_ASAMA, std::string("yon_arama"));
  bb->set(anahtar::KONUM_KAYNAK, std::string("yok"));
  bb->set(anahtar::KONUM_TAZE, false);

  auto agac = fabrika.createTreeFromFile(YARISMA_XML_YOLU, bb);
  agaciTickle(agac, bb);
  EXPECT_EQ(metinAl(bb, anahtar::KOMUT_MOD), "dur");
  EXPECT_EQ(metinAl(bb, anahtar::ETKIN_EYLEM), "AcilDur");
  EXPECT_EQ(metinAl(bb, anahtar::KOMUT_NEDEN), "acil: konum_guvenilmez");
}

// Regresyon (CARLA 06.12): yerel EKF'e mutlak yon gelmez, yaw varyansi dururken bile buyur
// (Q=0.06 rad^2/s -> ~8 s'de 0.5). Yerel kaynakta varyans esigi uygulanmamali; yoksa yon aramada kilitlenir.
TEST(DavranisAgaciTest, YonAramadaYerelVaryansBuyukOlsaDaSurer) {
  BT::BehaviorTreeFactory fabrika;
  dugumleriKaydet(fabrika);
  auto bb = sahteKaraTahtaOlustur();
  bb->set(anahtar::LOK_ASAMA, std::string("yon_arama"));
  bb->set(anahtar::KONUM_KAYNAK, std::string("local"));
  bb->set(anahtar::HEDEFLER_HAZIR, false);
  bb->set(anahtar::KONUM_VARYANS_XY, 9.0);
  bb->set(anahtar::KONUM_VARYANS_YAW, 2.0);

  auto agac = fabrika.createTreeFromFile(YARISMA_XML_YOLU, bb);
  agaciTickle(agac, bb);
  EXPECT_EQ(metinAl(bb, anahtar::KOMUT_MOD), "waypoint");
  EXPECT_NEAR(sayiAl(bb, anahtar::KOMUT_HIZ), 2.0, 1e-6);
  EXPECT_EQ(metinAl(bb, anahtar::KOMUT_NEDEN), "yon_arama");

  // Ayni buyuk varyans global kaynakta ise guvenilmez -> acil dur
  bb->set(anahtar::LOK_ASAMA, std::string("hazir"));
  bb->set(anahtar::KONUM_KAYNAK, std::string("global"));
  agaciTickle(agac, bb);
  EXPECT_EQ(metinAl(bb, anahtar::KOMUT_MOD), "dur");
}

// D4 (a): +-1 m icine girmeden gecilen durakta Dur -> TamDurBekle -> 17 s -> SonucuKaydet -> SiradakiGorev
TEST(DavranisAgaciTest, DurakGecilinceDurBekleVeSonrakiGorev) {
  BT::BehaviorTreeFactory fabrika;
  dugumleriKaydet(fabrika);
  auto bb = sahteKaraTahtaOlustur();
  auto agac = fabrika.createTreeFromFile(YARISMA_XML_YOLU, bb);

  HedefTakibi takip(HedefTakibi::Ayarlar{4.0, 0.3});
  auto konumGuncelle = [&](double on_x, double on_y) {
    auto iz = takip.guncelle(0, "gorev_1", true, on_x, on_y, 0.0, 25.0, 0.0);
    bb->set(anahtar::ARAC_ON_X, on_x);
    bb->set(anahtar::ARAC_ON_Y, on_y);
    bb->set(anahtar::MEVCUT_GOREV_MESAFE_M, iz.mesafe_m);
    bb->set(anahtar::HEDEF_GECILDI, iz.gecildi);
    bb->set(anahtar::HEDEF_EN_YAKIN_M, iz.en_yakin_m);
    bb->set(anahtar::HEDEF_ILERI_MESAFE_M, iz.ileri_mesafe_m);
    return iz;
  };

  // Konum hatasi nedeniyle yanal 1.65 m sapma: +-1 m icine hic girmez
  bb->set(anahtar::HIZ_MS, 1.0);
  auto iz1 = konumGuncelle(22.0, 1.65);  // d = 3.42 <= 4.0 -> izleme baslar
  EXPECT_TRUE(iz1.izleme_basladi);
  EXPECT_FALSE(iz1.gecildi);

  auto iz2 = konumGuncelle(25.0, 1.65);  // en yakin d_min = 1.65
  EXPECT_NEAR(iz2.en_yakin_m, 1.65, 1e-6);
  EXPECT_FALSE(iz2.gecildi);

  // Hedefi gecip d > 1.65 + 0.3 ve ileri < 0 olunca gecildi = true
  auto iz3 = konumGuncelle(26.2, 1.65);  // d = 2.04 > 1.95, ileri = -1.2 < 0
  EXPECT_TRUE(iz3.gecildi);

  // Hiz hala 1.0 m/s iken TamDurBekle 'dur' komutuyla RUNNING bekler
  BT::NodeStatus s = agaciTickle(agac, bb, 0.1);
  EXPECT_EQ(s, BT::NodeStatus::RUNNING);
  EXPECT_EQ(metinAl(bb, anahtar::KOMUT_MOD), "dur");
  EXPECT_DOUBLE_EQ(sayiAl(bb, anahtar::KOMUT_HIZ), 0.0);
  EXPECT_EQ(metinAl(bb, anahtar::ETKIN_EYLEM), "TamDurBekle");

  // Arac tam durunca (< 0.05 m/s) 17 s yolcu beklemesine gecer
  bb->set(anahtar::HIZ_MS, 0.02);
  s = agaciTickle(agac, bb, 0.1);
  EXPECT_EQ(s, BT::NodeStatus::RUNNING);
  EXPECT_EQ(metinAl(bb, anahtar::ETKIN_EYLEM), "Bekle");

  for (int i = 0; i < 171; ++i) {
    agaciTickle(agac, bb, 0.1);
  }

  int idx = -1;
  bb->get(anahtar::GOREV_INDEKSI, idx);
  EXPECT_EQ(idx, 1);
  EXPECT_EQ(metinAl(bb, anahtar::MEVCUT_GOREV_ADI), "gorev_2");

  bool sonuc_var = false;
  bool tolerans_icinde = true;
  bb->get(anahtar::SON_GOREV_VAR, sonuc_var);
  bb->get(anahtar::SON_GOREV_TOLERANS_ICINDE, tolerans_icinde);
  EXPECT_TRUE(sonuc_var);
  EXPECT_EQ(metinAl(bb, anahtar::SON_GOREV_ADI), "gorev_1");
  EXPECT_NEAR(sayiAl(bb, anahtar::SON_GOREV_DURUS_MESAFE_M), iz3.mesafe_m, 1e-6);
  EXPECT_FALSE(tolerans_icinde);

  bool gecildi_sonra = true;
  bb->get(anahtar::HEDEF_GECILDI, gecildi_sonra);
  EXPECT_FALSE(gecildi_sonra);
}

// D6 (c): Fren mesafesinde (a=2.0, pay=0.0 -> v=1.0'da 0.25 m) durma komutu ve yaklasim hizlari
TEST(DavranisAgaciTest, FrenMesafesindeDurmaKomutuVeYaklasim) {
  BT::BehaviorTreeFactory fabrika;
  dugumleriKaydet(fabrika);
  auto bb = sahteKaraTahtaOlustur();
  auto agac = fabrika.createTreeFromFile(YARISMA_XML_YOLU, bb);

  // 8 m icinde (6.0 m), v=2.5 (d_dur=1.56 m): 1.8 m/s yaklasim
  bb->set(anahtar::HIZ_MS, 2.5);
  bb->set(anahtar::MEVCUT_GOREV_MESAFE_M, 6.0);
  bb->set(anahtar::HEDEF_ILERI_MESAFE_M, 6.0);
  agaciTickle(agac, bb);
  EXPECT_EQ(metinAl(bb, anahtar::KOMUT_MOD), "waypoint");
  EXPECT_NEAR(sayiAl(bb, anahtar::KOMUT_HIZ), 1.8, 1e-6);

  // 3 m icinde (2.5 m), v=1.8 (d_dur=0.81 m): 1.0 m/s son yaklasim
  bb->set(anahtar::HIZ_MS, 1.8);
  bb->set(anahtar::MEVCUT_GOREV_MESAFE_M, 2.5);
  bb->set(anahtar::HEDEF_ILERI_MESAFE_M, 2.5);
  agaciTickle(agac, bb);
  EXPECT_EQ(metinAl(bb, anahtar::KOMUT_MOD), "waypoint");
  EXPECT_NEAR(sayiAl(bb, anahtar::KOMUT_HIZ), 1.0, 1e-6);

  // 0.8 m'de v=1.0 (d_dur=0.25 m) -> hareket halindeyken erken durmaz, 1.0 m/s surmeye devam eder
  bb->set(anahtar::HIZ_MS, 1.0);
  bb->set(anahtar::MEVCUT_GOREV_MESAFE_M, 0.8);
  bb->set(anahtar::HEDEF_ILERI_MESAFE_M, 0.8);
  agaciTickle(agac, bb);
  EXPECT_EQ(metinAl(bb, anahtar::KOMUT_MOD), "waypoint");
  EXPECT_NEAR(sayiAl(bb, anahtar::KOMUT_HIZ), 1.0, 1e-6);

  // v=1.0, a=2.0, pay=0.0 -> 0.25 m icinde (0.24 m) -> durma komutu + TamDurBekle
  bb->set(anahtar::MEVCUT_GOREV_MESAFE_M, 0.24);
  bb->set(anahtar::HEDEF_ILERI_MESAFE_M, 0.24);
  BT::NodeStatus s = agaciTickle(agac, bb);
  EXPECT_EQ(s, BT::NodeStatus::RUNNING);
  EXPECT_EQ(metinAl(bb, anahtar::KOMUT_MOD), "dur");
  EXPECT_DOUBLE_EQ(sayiAl(bb, anahtar::KOMUT_HIZ), 0.0);
  EXPECT_EQ(metinAl(bb, anahtar::ETKIN_EYLEM), "TamDurBekle");
}

// D4 (c): Gecis noktasi gecilince durmadan siradaki goreve gecer
TEST(DavranisAgaciTest, GecisNoktasiGecilinceDurmadanSiradakine) {
  BT::BehaviorTreeFactory fabrika;
  dugumleriKaydet(fabrika);
  auto bb = sahteKaraTahtaOlustur();

  std::vector<GorevBilgisi> noktalar = {
      {"ara_nokta", "gecis", 25.0, 0.0, true},
      {"gorev_2", "yolcu", 60.0, 0.0, true},
      {"park_giris", "park_giris", 90.0, 0.0, true},
  };
  bb->set(anahtar::GOREV_NOKTALARI, noktalar);
  bb->set(anahtar::MEVCUT_GOREV_ADI, std::string("ara_nokta"));
  bb->set(anahtar::MEVCUT_GOREV_TURU, std::string("gecis"));
  bb->set(anahtar::MEVCUT_GOREV_MESAFE_M, 2.0);
  bb->set(anahtar::HEDEF_GECILDI, true);
  bb->set(anahtar::HEDEF_EN_YAKIN_M, 1.5);
  bb->set(anahtar::HEDEF_ILERI_MESAFE_M, -1.2);

  auto agac = fabrika.createTreeFromFile(YARISMA_XML_YOLU, bb);
  BT::NodeStatus s = agaciTickle(agac, bb);
  EXPECT_EQ(s, BT::NodeStatus::SUCCESS);

  int idx = -1;
  bb->get(anahtar::GOREV_INDEKSI, idx);
  EXPECT_EQ(idx, 1);
  EXPECT_EQ(metinAl(bb, anahtar::MEVCUT_GOREV_ADI), "gorev_2");
  EXPECT_NE(metinAl(bb, anahtar::ETKIN_EYLEM), "Dur");
  EXPECT_NE(metinAl(bb, anahtar::ETKIN_EYLEM), "Bekle");

  // Bir sonraki tick'te durmadan yeni hedefe surer
  agaciTickle(agac, bb);
  EXPECT_EQ(metinAl(bb, anahtar::KOMUT_MOD), "waypoint");
  EXPECT_GT(sayiAl(bb, anahtar::KOMUT_HIZ), 0.0);
}

// D4 (d): En yakin yaklasma / gecme izi gorev indeksi degisince sifirlanir
TEST(DavranisAgaciTest, IzGorevDegisinceSifirlanir) {
  HedefTakibi takip(HedefTakibi::Ayarlar{4.0, 0.3});

  // Gorev 0: 4 m icine gir, d_min=1.6 m, gec
  takip.guncelle(0, "gorev_1", true, 22.0, 1.6, 0.0, 25.0, 0.0);
  takip.guncelle(0, "gorev_1", true, 25.0, 1.6, 0.0, 25.0, 0.0);
  auto g0 = takip.guncelle(0, "gorev_1", true, 26.5, 1.6, 0.0, 25.0, 0.0);
  EXPECT_TRUE(g0.izleme_basladi);
  EXPECT_NEAR(g0.en_yakin_m, 1.6, 1e-6);
  EXPECT_TRUE(g0.gecildi);

  // Gorev 1'e gecince (henuz 34 m uzakta) iz sifirlanir
  auto g1 = takip.guncelle(1, "gorev_2", true, 26.5, 1.6, 0.0, 60.0, 0.0);
  EXPECT_FALSE(g1.izleme_basladi);
  EXPECT_DOUBLE_EQ(g1.en_yakin_m, -1.0);
  EXPECT_FALSE(g1.gecildi);
  EXPECT_GT(g1.ileri_mesafe_m, 30.0);
}

// D4: Durak beklemesi kirmizi isikla kesilip yeniden baslarsa hedef_gecildi true iken ilerlemeden bekler
TEST(DavranisAgaciTest, DurakBeklemesiKesilinceTekrarIlerlemez) {
  BT::BehaviorTreeFactory fabrika;
  dugumleriKaydet(fabrika);
  auto bb = sahteKaraTahtaOlustur();
  bb->set(anahtar::MEVCUT_GOREV_MESAFE_M, 1.8);
  bb->set(anahtar::HEDEF_GECILDI, true);
  bb->set(anahtar::HEDEF_EN_YAKIN_M, 1.5);
  bb->set(anahtar::HEDEF_ILERI_MESAFE_M, -1.0);
  bb->set(anahtar::HIZ_MS, 0.0);

  auto agac = fabrika.createTreeFromFile(YARISMA_XML_YOLU, bb);
  EXPECT_EQ(agaciTickle(agac, bb, 0.1), BT::NodeStatus::RUNNING);
  EXPECT_EQ(metinAl(bb, anahtar::ETKIN_EYLEM), "Bekle");

  // Kirmizi isik araya girer -> Bekle kesilir
  bb->set(anahtar::ISIK, std::string("kirmizi"));
  agaciTickle(agac, bb, 0.1);
  EXPECT_EQ(metinAl(bb, anahtar::KOMUT_NEDEN), "kirmizi_isik");

  // Yesil olunca ayni durakta (gorev_indeksi=0) ilerlemeden tekrar Bekle'ye girer
  bb->set(anahtar::ISIK, std::string("yesil"));
  EXPECT_EQ(agaciTickle(agac, bb, 0.1), BT::NodeStatus::RUNNING);
  EXPECT_EQ(metinAl(bb, anahtar::KOMUT_MOD), "dur");
  EXPECT_EQ(metinAl(bb, anahtar::ETKIN_EYLEM), "Bekle");

  int idx = -1;
  bb->get(anahtar::GOREV_INDEKSI, idx);
  EXPECT_EQ(idx, 0);
}

// D4: Park girisi +-1 m disindan gecilince kilitlenmeden durur
TEST(DavranisAgaciTest, ParkGirisiGecilinceDurur) {
  BT::BehaviorTreeFactory fabrika;
  dugumleriKaydet(fabrika);
  auto bb = sahteKaraTahtaOlustur();
  bb->set(anahtar::GOREV_INDEKSI, 2);
  bb->set(anahtar::MEVCUT_GOREV_ADI, std::string("yok"));
  bb->set(anahtar::MEVCUT_GOREV_TURU, std::string("yok"));
  bb->set(anahtar::MEVCUT_GOREV_MESAFE_M, -1.0);
  bb->set(anahtar::PARK_MESAFE_M, 1.7);
  bb->set(anahtar::HEDEF_GECILDI, true);
  bb->set(anahtar::HEDEF_EN_YAKIN_M, 1.4);
  bb->set(anahtar::HEDEF_ILERI_MESAFE_M, -1.0);

  auto agac = fabrika.createTreeFromFile(YARISMA_XML_YOLU, bb);
  EXPECT_EQ(agaciTickle(agac, bb), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(metinAl(bb, anahtar::KOMUT_MOD), "dur");
  EXPECT_DOUBLE_EQ(sayiAl(bb, anahtar::KOMUT_HIZ), 0.0);
  EXPECT_EQ(metinAl(bb, anahtar::ETKIN_EYLEM), "ParkEt");

  bool park_bitti = false;
  bb->get(anahtar::PARK_TAMAMLANDI, park_bitti);
  EXPECT_TRUE(park_bitti);
}

// D5: gorev_turleri parametresi ayristirma, description/ad kurallari ve gecis vs yolcu ayrimi
TEST(DavranisAgaciTest, GorevTurleriAyristirmaVeNoktaTuruOnceligi) {
  auto bos = gorevTurleriAyristir("");
  EXPECT_TRUE(bos.empty());

  auto harita = gorevTurleriAyristir(
      " gorev_1 : yolcu , GOREV_2:gecis , gorev_3:durak , hatali_parca , gorev_4:bilinmeyen ");
  ASSERT_EQ(harita.size(), 3u);
  EXPECT_EQ(harita["gorev_1"], "yolcu");
  EXPECT_EQ(harita["gorev_2"], "gecis");
  EXPECT_EQ(harita["gorev_3"], "yolcu");

  // Yapi noktalari her zaman sabit kalir
  EXPECT_EQ(noktaTuruBelirle("datum", "", harita, "gecis"), "datum");
  EXPECT_EQ(noktaTuruBelirle("start", "", harita, "gecis"), "start");
  EXPECT_EQ(noktaTuruBelirle("park_giris", "", harita, "gecis"), "park_giris");
  EXPECT_EQ(noktaTuruBelirle("park_1", "", harita, "gecis"), "park_alani");

  // Acik parametre eslemesi onceliklidir
  EXPECT_EQ(noktaTuruBelirle("gorev_1", "1. gorev noktasi", harita, "gecis"), "yolcu");
  EXPECT_EQ(noktaTuruBelirle("gorev_2", "Yolcu alma noktasi", harita, "yolcu"), "gecis");

  // Parametrede yoksa ad (yolcu*/durak*) veya description ("yolcu") -> yolcu
  EXPECT_EQ(noktaTuruBelirle("yolcu_1", "", bos, "gecis"), "yolcu");
  EXPECT_EQ(noktaTuruBelirle("durak_2", "", bos, "gecis"), "yolcu");
  EXPECT_EQ(noktaTuruBelirle("gorev_5", "Yolcu indirme alani", bos, "gecis"), "yolcu");

  // Hicbiri uymazsa varsayilan_gorev_turu kullanilir
  EXPECT_EQ(noktaTuruBelirle("gorev_6", "6. gorev noktasi", bos, "gecis"), "gecis");
  EXPECT_EQ(noktaTuruBelirle("gorev_6", "6. gorev noktasi", bos, "yolcu"), "yolcu");

  // tum_gorevler_gecis=true iken datum/start/park* haric tum noktalar gecis olur
  EXPECT_EQ(noktaTuruBelirle("datum", "", harita, "yolcu", true), "datum");
  EXPECT_EQ(noktaTuruBelirle("start", "", harita, "yolcu", true), "start");
  EXPECT_EQ(noktaTuruBelirle("park_giris", "", harita, "yolcu", true), "park_giris");
  EXPECT_EQ(noktaTuruBelirle("park_1", "", harita, "yolcu", true), "park_alani");
  EXPECT_EQ(noktaTuruBelirle("gorev_1", "Yolcu alma noktasi", harita, "yolcu", true), "gecis");
  EXPECT_EQ(noktaTuruBelirle("yolcu_1", "", bos, "yolcu", true), "gecis");
  EXPECT_EQ(noktaTuruBelirle("durak_2", "Yolcu duragi", bos, "yolcu", true), "gecis");
}

// D5: Eski "durak" degeri geriye uyumluluk icin "yolcu" dalini calistirir
TEST(DavranisAgaciTest, EskiDurakTuruYolcuIleEslesir) {
  BT::BehaviorTreeFactory fabrika;
  dugumleriKaydet(fabrika);
  auto bb = sahteKaraTahtaOlustur();
  bb->set(anahtar::MEVCUT_GOREV_TURU, std::string("durak"));
  bb->set(anahtar::MEVCUT_GOREV_MESAFE_M, 0.5);
  bb->set(anahtar::HEDEF_ILERI_MESAFE_M, 0.5);
  bb->set(anahtar::HIZ_MS, 0.0);

  auto agac = fabrika.createTreeFromFile(YARISMA_XML_YOLU, bb);
  BT::NodeStatus s = agaciTickle(agac, bb, 0.1);
  EXPECT_EQ(s, BT::NodeStatus::RUNNING);
  EXPECT_EQ(metinAl(bb, anahtar::KOMUT_MOD), "dur");
  EXPECT_EQ(metinAl(bb, anahtar::ETKIN_EYLEM), "Bekle");
}

// D6 (b): on_uc_ofset_m "auto" parametresi ve /demetal/arac_olculeri JSON ayristirma
TEST(DavranisAgaciTest, OnUcAutoVeAracOlculeriAyristirma) {
  auto a1 = onUcParametreAyristir("auto");
  EXPECT_TRUE(a1.otomatik);
  EXPECT_TRUE(a1.gecerli);
  EXPECT_DOUBLE_EQ(a1.varsayilan_m, 2.10);

  auto a2 = onUcParametreAyristir("  AUTO ");
  EXPECT_TRUE(a2.otomatik);
  EXPECT_TRUE(a2.gecerli);

  auto a3 = onUcParametreAyristir("");
  EXPECT_TRUE(a3.otomatik);
  EXPECT_TRUE(a3.gecerli);

  auto a4 = onUcParametreAyristir("2.082");
  EXPECT_FALSE(a4.otomatik);
  EXPECT_TRUE(a4.gecerli);
  EXPECT_NEAR(a4.varsayilan_m, 2.082, 1e-6);

  auto a5 = onUcParametreAyristir("bozuk");
  EXPECT_FALSE(a5.otomatik);
  EXPECT_FALSE(a5.gecerli);
  EXPECT_DOUBLE_EQ(a5.varsayilan_m, 2.10);

  auto a6 = onUcParametreAyristir("-1.5");
  EXPECT_FALSE(a6.gecerli);

  double on_uc = 0.0;
  EXPECT_TRUE(aracOlculeriOnUcAyristir(
      R"({"on_uc_m": 1.792, "dingil_m": 1.501, "uzunluk_m": 2.08})", on_uc));
  EXPECT_NEAR(on_uc, 1.792, 1e-6);

  EXPECT_FALSE(aracOlculeriOnUcAyristir(R"({"dingil_m": 1.5})", on_uc));
  EXPECT_FALSE(aracOlculeriOnUcAyristir(R"({"on_uc_m": -0.5})", on_uc));
  EXPECT_FALSE(aracOlculeriOnUcAyristir(R"({"on_uc_m": "auto"})", on_uc));
  EXPECT_FALSE(aracOlculeriOnUcAyristir("bozuk json", on_uc));
}

// D6 (c): SonucuKaydet isaretli ileri_mesafe_m ve |ileri| <= 1.0 tolerans kontrolu
TEST(DavranisAgaciTest, SonucuKaydetIleriMesafeVeTolerans) {
  BT::BehaviorTreeFactory fabrika;
  dugumleriKaydet(fabrika);
  auto bb = sahteKaraTahtaOlustur();
  auto agac = fabrika.createTreeFromFile(YARISMA_XML_YOLU, bb);

  // Hedef 0.45 m onunde durdu (+0.45 m) -> tolerans_icinde = true
  bb->set(anahtar::MEVCUT_GOREV_MESAFE_M, 0.45);
  bb->set(anahtar::HEDEF_ILERI_MESAFE_M, 0.45);
  bb->set(anahtar::HIZ_MS, 0.0);
  for (int i = 0; i < 172; ++i) {
    agaciTickle(agac, bb, 0.1);
  }
  EXPECT_NEAR(sayiAl(bb, anahtar::SON_GOREV_ILERI_MESAFE_M), 0.45, 1e-6);
  bool tol1 = false;
  bb->get(anahtar::SON_GOREV_TOLERANS_ICINDE, tol1);
  EXPECT_TRUE(tol1);

  // Ikinci gorevde hedefi 1.15 m gecti (-1.15 m) -> |ileri| > 1.0 -> tolerans_icinde = false
  bb->set(anahtar::MEVCUT_GOREV_MESAFE_M, 1.15);
  bb->set(anahtar::HEDEF_ILERI_MESAFE_M, -1.15);
  bb->set(anahtar::HEDEF_GECILDI, true);
  bb->set(anahtar::HIZ_MS, 0.0);
  for (int i = 0; i < 172; ++i) {
    agaciTickle(agac, bb, 0.1);
  }
  EXPECT_NEAR(sayiAl(bb, anahtar::SON_GOREV_ILERI_MESAFE_M), -1.15, 1e-6);
  bool tol2 = true;
  bb->get(anahtar::SON_GOREV_TOLERANS_ICINDE, tol2);
  EXPECT_FALSE(tol2);
}

// (a) Yolcu beklemesinden 2 s sonra gorulen DUR levhasi yoksayilmaz -> arac durur
TEST(DavranisAgaciTest, YolcuBeklemesiSonrasiDurLevhasiDurur) {
  BT::BehaviorTreeFactory fabrika;
  dugumleriKaydet(fabrika);
  auto bb = sahteKaraTahtaOlustur();
  auto agac = fabrika.createTreeFromFile(YARISMA_XML_YOLU, bb);

  // Durakta 17 s yolcu beklemesini tamamla
  bb->set(anahtar::MEVCUT_GOREV_MESAFE_M, 0.4);
  bb->set(anahtar::HEDEF_ILERI_MESAFE_M, 0.4);
  bb->set(anahtar::HIZ_MS, 0.0);
  for (int i = 0; i < 172; ++i) {
    agaciTickle(agac, bb, 0.1);
  }
  int idx = -1;
  bb->get(anahtar::GOREV_INDEKSI, idx);
  ASSERT_EQ(idx, 1);

  // Yolcu beklemesi bittikten 2 s sonra normal suruse gecmis halde 4 m onunde DUR levhasi gorulur
  bb->set(anahtar::HIZ_MS, 2.0);
  for (int i = 0; i < 20; ++i) {
    agaciTickle(agac, bb, 0.1);
  }
  EXPECT_EQ(metinAl(bb, anahtar::KOMUT_MOD), "waypoint");

  bb->set(anahtar::LEVHA, std::string("dur"));
  bb->set(anahtar::LEVHA_MESAFE_M, 4.0);
  BT::NodeStatus s = agaciTickle(agac, bb, 0.1);
  EXPECT_EQ(s, BT::NodeStatus::RUNNING);
  EXPECT_EQ(metinAl(bb, anahtar::KOMUT_MOD), "dur");
  EXPECT_DOUBLE_EQ(sayiAl(bb, anahtar::KOMUT_HIZ), 0.0);
  EXPECT_EQ(metinAl(bb, anahtar::ETKIN_EYLEM), "TamDurBekle");
}

// (b) DUR levhasinda arac tam durmadan (hiz < 0.05) 3 s bekleme sayaci baslamaz
TEST(DavranisAgaciTest, DurLevhasiTamDurmadanBeklemeSayilmaz) {
  BT::BehaviorTreeFactory fabrika;
  dugumleriKaydet(fabrika);
  auto bb = sahteKaraTahtaOlustur();
  auto agac = fabrika.createTreeFromFile(YARISMA_XML_YOLU, bb);

  bb->set(anahtar::LEVHA, std::string("dur"));
  bb->set(anahtar::LEVHA_MESAFE_M, 4.5);
  bb->set(anahtar::HIZ_MS, 2.0);

  // 4.0 s boyunca arac yavaslarken hala >= 0.05 m/s -> TamDurBekle RUNNING kalir, Bekle baslamaz
  for (int i = 0; i < 40; ++i) {
    BT::NodeStatus s = agaciTickle(agac, bb, 0.1);
    EXPECT_EQ(s, BT::NodeStatus::RUNNING);
    EXPECT_EQ(metinAl(bb, anahtar::KOMUT_MOD), "dur");
    EXPECT_EQ(metinAl(bb, anahtar::ETKIN_EYLEM), "TamDurBekle");
  }

  // Simdi arac tam durur (< 0.05 m/s) -> 3.0 s bekleme sifirdan baslar, 2.5 s sonra hala bekliyor olmali
  bb->set(anahtar::HIZ_MS, 0.02);
  BT::NodeStatus s_durdu = agaciTickle(agac, bb, 0.1);
  EXPECT_EQ(s_durdu, BT::NodeStatus::RUNNING);
  EXPECT_EQ(metinAl(bb, anahtar::ETKIN_EYLEM), "Bekle");

  for (int i = 0; i < 25; ++i) {
    EXPECT_EQ(agaciTickle(agac, bb, 0.1), BT::NodeStatus::RUNNING);
    EXPECT_EQ(metinAl(bb, anahtar::ETKIN_EYLEM), "Bekle");
  }

  // Kalan ~0.6 s de dolunca suruse doner
  for (int i = 0; i < 6; ++i) {
    agaciTickle(agac, bb, 0.1);
  }
  EXPECT_EQ(metinAl(bb, anahtar::KOMUT_MOD), "waypoint");
}

// (c) DUR levhasi beklemesi sirasinda levha algisi 1 tick dusse veya kesinti olsa bile kilit sayesinde bekleme surer
TEST(DavranisAgaciTest, DurLevhasiBeklemedeLevhaKaybolsaDaSurer) {
  BT::BehaviorTreeFactory fabrika;
  dugumleriKaydet(fabrika);
  auto bb = sahteKaraTahtaOlustur();
  auto agac = fabrika.createTreeFromFile(YARISMA_XML_YOLU, bb);

  bb->set(anahtar::LEVHA, std::string("dur"));
  bb->set(anahtar::LEVHA_MESAFE_M, 5.0);
  bb->set(anahtar::HIZ_MS, 1.5);

  EXPECT_EQ(agaciTickle(agac, bb, 0.1), BT::NodeStatus::RUNNING);
  bool kilit = false;
  bb->get(anahtar::DUR_LEVHASI_KILIT, kilit);
  EXPECT_TRUE(kilit);

  // Tam durmadan once algi 1 tick kaybolur ve mesafe > 6 m olur; ust daldan kisa bir kesintiyle Sequence basa donse bile kilit korur
  bb->set(anahtar::LEVHA, std::string("yok"));
  bb->set(anahtar::LEVHA_MESAFE_M, 9.0);
  bb->set(anahtar::ISIK, std::string("kirmizi"));
  agaciTickle(agac, bb, 0.1);
  EXPECT_EQ(metinAl(bb, anahtar::KOMUT_NEDEN), "kirmizi_isik");

  bb->set(anahtar::ISIK, std::string("yesil"));
  bb->set(anahtar::HIZ_MS, 0.0);
  EXPECT_EQ(agaciTickle(agac, bb, 0.1), BT::NodeStatus::RUNNING);
  EXPECT_EQ(metinAl(bb, anahtar::KOMUT_MOD), "dur");
  EXPECT_EQ(metinAl(bb, anahtar::ETKIN_EYLEM), "Bekle");

  // Bekleme sirasinda levha tekrar 1 tick kaybolsa da bekleme devam eder
  for (int i = 0; i < 15; ++i) {
    bb->set(anahtar::LEVHA, (i == 5) ? std::string("yok") : std::string("dur"));
    EXPECT_EQ(agaciTickle(agac, bb, 0.1), BT::NodeStatus::RUNNING);
    EXPECT_EQ(metinAl(bb, anahtar::ETKIN_EYLEM), "Bekle");
  }

  // 3.0 s dolunca kilit kalkar ve 8 s boyunca ayni levha yoksayilir
  for (int i = 0; i < 17; ++i) {
    agaciTickle(agac, bb, 0.1);
  }
  bb->set(anahtar::LEVHA, std::string("dur"));
  bb->set(anahtar::LEVHA_MESAFE_M, 4.0);
  agaciTickle(agac, bb, 0.1);
  bb->get(anahtar::DUR_LEVHASI_KILIT, kilit);
  EXPECT_FALSE(kilit);
  EXPECT_EQ(metinAl(bb, anahtar::KOMUT_MOD), "waypoint");
}

// A2: RotadanSaptiMi (yanal 4 m 2 s -> SUCCESS; 2 m -> FAILURE; ters yon -> SUCCESS; hazir/guvenilir sartlari)
TEST(DavranisAgaciTest, RotadanSaptiMiYanalTersYonVeKosullar) {
  BT::BehaviorTreeFactory fabrika;
  dugumleriKaydet(fabrika);
  auto bb = sahteKaraTahtaOlustur();

  std::vector<PlanNoktasi> plan = {
      {0.0, 0.0, 0.0, true},
      {30.0, 0.0, 0.0, true},
  };
  bb->set(anahtar::PLAN_HAZIR, true);
  bb->set(anahtar::PLAN_SURUM, 1);
  bb->set(anahtar::PLAN_NOKTALARI, plan);

  const std::string xml = R"(
    <root BTCPP_format="4" main_tree_to_execute="Main">
      <BehaviorTree ID="Main">
        <RotadanSaptiMi esik_m="3.0" sure_s="1.5" ters_yon_deg="90.0"/>
      </BehaviorTree>
    </root>
  )";
  auto agac = fabrika.createTreeFromText(xml, bb);

  // 1) Yanal 2 m -> esik (3 m) altinda -> FAILURE
  bb->set(anahtar::ARAC_X, 5.0);
  bb->set(anahtar::ARAC_Y, 2.0);
  bb->set(anahtar::ARAC_YAW, 0.0);
  for (int i = 0; i < 25; ++i) {
    EXPECT_EQ(agaciTickle(agac, bb, 0.1), BT::NodeStatus::FAILURE);
  }

  // 2) Yanal 4 m -> 1.5 s dolmadan FAILURE, 2.0 s sonunda SUCCESS
  bb->set(anahtar::ARAC_Y, 4.0);
  for (int i = 0; i < 14; ++i) {
    EXPECT_EQ(agaciTickle(agac, bb, 0.1), BT::NodeStatus::FAILURE);
  }
  // 2.0 s toplamda SUCCESS
  BT::NodeStatus son = BT::NodeStatus::FAILURE;
  for (int i = 0; i < 7; ++i) {
    son = agaciTickle(agac, bb, 0.1);
  }
  EXPECT_EQ(son, BT::NodeStatus::SUCCESS);

  // 3) lok_asama != hazir veya konum guvenilmezken FAILURE
  bb->set(anahtar::LOK_ASAMA, std::string("yon_arama"));
  EXPECT_EQ(agaciTickle(agac, bb, 0.1), BT::NodeStatus::FAILURE);
  bb->set(anahtar::LOK_ASAMA, std::string("hazir"));
  bb->set(anahtar::KONUM_TAZE, false);
  EXPECT_EQ(agaciTickle(agac, bb, 0.1), BT::NodeStatus::FAILURE);
  bb->set(anahtar::KONUM_TAZE, true);

  // 4) Plana yakin ama ters yon (yaw=pi, fark=180 > 90) -> SUCCESS
  bb->set(anahtar::ARAC_Y, 0.5);
  bb->set(anahtar::ARAC_YAW, 3.141592653589793);
  EXPECT_EQ(agaciTickle(agac, bb, 0.1), BT::NodeStatus::SUCCESS);
}

// A2: YenidenPlanla cooldown (5 s), yeniden planlama surerken 1.0 m/s yavaslama, yeni /plan ile devam
TEST(DavranisAgaciTest, YenidenPlanlaCooldownVeYavaslama) {
  BT::BehaviorTreeFactory fabrika;
  dugumleriKaydet(fabrika);
  auto bb = sahteKaraTahtaOlustur();

  int istek_sayisi = 0;
  YenidenPlanIstekCb cb = [&](double) {
    istek_sayisi += 1;
    bb->set(anahtar::YENIDEN_PLAN_BEKLEME_DEVAM, true);
    return true;
  };
  bb->set(anahtar::YENIDEN_PLAN_ISTEK_CB, cb);

  std::vector<PlanNoktasi> plan1 = {
      {0.0, 0.0, 0.0, true},
      {40.0, 0.0, 0.0, true},
  };
  bb->set(anahtar::PLAN_HAZIR, true);
  bb->set(anahtar::PLAN_SURUM, 1);
  bb->set(anahtar::PLAN_NOKTALARI, plan1);

  auto agac = fabrika.createTreeFromFile(YARISMA_XML_YOLU, bb);

  // Arac rotadan 4 m sapsin ve 1.4 s boyunca tetiklenmesin
  bb->set(anahtar::ARAC_X, 5.0);
  bb->set(anahtar::ARAC_Y, 4.0);
  bb->set(anahtar::ARAC_YAW, 0.0);
  for (int i = 0; i < 15; ++i) {
    agaciTickle(agac, bb, 0.1);
  }
  EXPECT_EQ(istek_sayisi, 0);

  // 1.5 s dolunca tetiklenir: asenkron cagri baslar ve arac 1.5 m/s'ye (B5 >= 1.5) yavaslar
  agaciTickle(agac, bb, 0.1);
  EXPECT_EQ(istek_sayisi, 1);
  EXPECT_EQ(metinAl(bb, anahtar::KOMUT_MOD), "waypoint");
  EXPECT_NEAR(sayiAl(bb, anahtar::KOMUT_HIZ), 1.5, 1e-6);
  EXPECT_EQ(metinAl(bb, anahtar::KOMUT_NEDEN), "yeniden_planlama");

  int yp_sayisi = 0;
  bb->get(anahtar::YENIDEN_PLAN_SAYISI, yp_sayisi);
  EXPECT_EQ(yp_sayisi, 1);

  // Asenkron cagri devam ederken yeni istek gonderilmez ve arac 1.5 m/s kalir
  agaciTickle(agac, bb, 0.2);
  EXPECT_EQ(istek_sayisi, 1);
  EXPECT_NEAR(sayiAl(bb, anahtar::KOMUT_HIZ), 1.5, 1e-6);

  // Servis yaniti gelir ama yeni plan henuz araca uymuyorsa 5 s cooldown icinde tekrar cagirmaz
  bb->set(anahtar::YENIDEN_PLAN_BEKLEME_DEVAM, false);
  for (int i = 0; i < 20; ++i) {  // +2.0 s (< 5.0 s)
    agaciTickle(agac, bb, 0.1);
  }
  EXPECT_EQ(istek_sayisi, 1);

  // 5.0 s cooldown dolunca (+3.2 s) tekrar tetiklenir
  for (int i = 0; i < 32; ++i) {
    agaciTickle(agac, bb, 0.1);
  }
  EXPECT_EQ(istek_sayisi, 2);

  // Yeni /plan arac konumuna gore gelince normal seyir (3.0 m/s) devam eder
  bb->set(anahtar::YENIDEN_PLAN_BEKLEME_DEVAM, false);
  std::vector<PlanNoktasi> plan2 = {
      {5.0, 4.0, 0.0, true},
      {40.0, 4.0, 0.0, true},
  };
  bb->set(anahtar::PLAN_SURUM, 2);
  bb->set(anahtar::PLAN_NOKTALARI, plan2);
  agaciTickle(agac, bb, 0.1);
  EXPECT_EQ(metinAl(bb, anahtar::KOMUT_MOD), "waypoint");
  EXPECT_NEAR(sayiAl(bb, anahtar::KOMUT_HIZ), 3.0, 1e-6);
}

// A3: Yasak levhasi (< 15 m) ayni levha icin bir kez /planlama/yasak yayinlar; girilmez kurali plan kontrolu yapar
TEST(DavranisAgaciTest, YasakLevhasiBirKezVeGirilmezPlanKontrolu) {
  BT::BehaviorTreeFactory fabrika;
  dugumleriKaydet(fabrika);
  auto bb = sahteKaraTahtaOlustur();

  struct YasakKaydi {
    std::string tur;
    double x;
    double y;
  };
  std::vector<YasakKaydi> yayinlananlar;
  YasakYayinlaCb yasak_cb = [&](const std::string& tur, double x, double y) {
    yayinlananlar.push_back({tur, x, y});
  };
  bb->set(anahtar::YASAK_YAYINLA_CB, yasak_cb);

  // Plan sola donmeden duz gidiyor (x=0..40, y=0)
  std::vector<PlanNoktasi> plan = {
      {0.0, 0.0, 0.0, true},
      {40.0, 0.0, 0.0, true},
  };
  bb->set(anahtar::PLAN_HAZIR, true);
  bb->set(anahtar::PLAN_SURUM, 1);
  bb->set(anahtar::PLAN_NOKTALARI, plan);

  auto agac = fabrika.createTreeFromFile(YARISMA_XML_YOLU, bb);

  // 1) >= 15 m uzakta yasak yayinlanmaz
  bb->set(anahtar::LEVHA, std::string("sola_donulmez"));
  bb->set(anahtar::LEVHA_MESAFE_M, 18.0);
  agaciTickle(agac, bb, 0.1);
  EXPECT_EQ(yayinlananlar.size(), 0u);

  // 2) < 15 m'de bir kez yayinlanir; arac yaklasirken tekrar yayinlanmaz
  bb->set(anahtar::LEVHA_MESAFE_M, 12.0);
  agaciTickle(agac, bb, 0.1);
  EXPECT_EQ(yayinlananlar.size(), 1u);
  EXPECT_EQ(yayinlananlar[0].tur, "sola_donulmez");

  bb->set(anahtar::ARAC_X, 3.0);
  bb->set(anahtar::ARAC_ON_X, 5.1);
  bb->set(anahtar::LEVHA_MESAFE_M, 9.0);
  agaciTickle(agac, bb, 0.1);
  EXPECT_EQ(yayinlananlar.size(), 1u);
  EXPECT_EQ(metinAl(bb, anahtar::KOMUT_MOD), "waypoint");

  // 3) Farkli konumda yeni bir saga_donulmez levhasi (35 m ileride) yeniden yayinlanir
  bb->set(anahtar::ARAC_X, 35.0);
  bb->set(anahtar::ARAC_ON_X, 37.1);
  bb->set(anahtar::LEVHA, std::string("saga_donulmez"));
  bb->set(anahtar::LEVHA_MESAFE_M, 10.0);
  agaciTickle(agac, bb, 0.1);
  EXPECT_EQ(yayinlananlar.size(), 2u);
  EXPECT_EQ(yayinlananlar[1].tur, "saga_donulmez");

  // 4) Girilmez: rota o yola girmiyorsa (sagda donup kaciyorsa) durmaz
  std::vector<PlanNoktasi> kacan_plan = {
      {50.0, 0.0, 0.0, true},
      {53.0, 0.0, 0.0, true},
      {53.0, -10.0, -1.57, true},
  };
  bb->set(anahtar::ARAC_X, 50.0);
  bb->set(anahtar::ARAC_ON_X, 52.1);
  bb->set(anahtar::PLAN_SURUM, 2);
  bb->set(anahtar::PLAN_NOKTALARI, kacan_plan);
  bb->set(anahtar::LEVHA, std::string("girilmez"));
  bb->set(anahtar::LEVHA_MESAFE_M, 4.0);  // levha x=56.1 (kacan plan 53'ten saga donuyor)
  agaciTickle(agac, bb, 0.1);
  EXPECT_EQ(yayinlananlar.size(), 3u);
  EXPECT_EQ(yayinlananlar[2].tur, "girilmez");
  EXPECT_EQ(metinAl(bb, anahtar::KOMUT_MOD), "waypoint");

  // 5) Girilmez: rota o yola giriyorsa once yasaklar + bekler, yeni plan da giriyorsa durur
  std::vector<PlanNoktasi> giren_plan = {
      {80.0, 0.0, 0.0, true},
      {100.0, 0.0, 0.0, true},
  };
  bb->set(anahtar::ARAC_X, 80.0);
  bb->set(anahtar::ARAC_ON_X, 82.1);
  bb->set(anahtar::PLAN_SURUM, 3);
  bb->set(anahtar::PLAN_NOKTALARI, giren_plan);
  bb->set(anahtar::LEVHA, std::string("girilmez"));
  bb->set(anahtar::LEVHA_MESAFE_M, 4.0);
  agaciTickle(agac, bb, 0.1);
  EXPECT_EQ(yayinlananlar.size(), 4u);
  // Bekleme suresi (0.5 s) doldugunda ve plan hala girdiginde durmali
  for (int i = 0; i < 6; ++i) {
    agaciTickle(agac, bb, 0.1);
  }
  EXPECT_EQ(metinAl(bb, anahtar::KOMUT_MOD), "dur");
  EXPECT_EQ(metinAl(bb, anahtar::KOMUT_NEDEN), "girilmez_levhasi");
}

namespace {

vision_msgs::msg::Detection3D tespitOlustur(const std::string& cid,
                                            double score,
                                            double x,
                                            double y,
                                            double sx = 0.5,
                                            double sy = 0.5,
                                            double sz = 0.5) {
  vision_msgs::msg::Detection3D det;
  det.header.frame_id = "base_link";
  vision_msgs::msg::ObjectHypothesisWithPose hyp;
  hyp.hypothesis.class_id = cid;
  hyp.hypothesis.score = score;
  hyp.pose.pose.position.x = x;
  hyp.pose.pose.position.y = y;
  hyp.pose.pose.position.z = 0.0;
  hyp.pose.pose.orientation.w = 1.0;
  det.results.push_back(hyp);
  det.bbox.center = hyp.pose.pose;
  det.bbox.size.x = sx;
  det.bbox.size.y = sy;
  det.bbox.size.z = sz;
  return det;
}

builtin_interfaces::msg::Time saniyeDamga(double t_s) {
  builtin_interfaces::msg::Time t;
  const int32_t sec = static_cast<int32_t>(std::floor(t_s));
  t.sec = sec;
  t.nanosec = static_cast<uint32_t>(std::llround((t_s - static_cast<double>(sec)) * 1e9));
  return t;
}

}  // namespace

// B2: vision_msgs score esigi (<0.5 yok say), |y| < serit yarisi + pay secimi ve 1 s eski veri yok sayma
TEST(DavranisAgaciTest, VisionMsgsScoreYanalFiltreVeZamanAsimi) {
  AlgiEsikAyarlari ayar;
  const double on_uc = 2.10;
  const double sim_t = 20.0;

  // 1) Isik: score=0.49 yok say, y=3.0 (yan serit) yok say, en yakin yolumuzdaki (x=12.1 -> d=10.0) secilir
  vision_msgs::msg::Detection3DArray isik_arr;
  isik_arr.header.frame_id = "base_link";
  isik_arr.header.stamp = saniyeDamga(19.5);  // 0.5 s yasli (taze)
  isik_arr.detections.push_back(tespitOlustur("kirmizi", 0.49, 6.1, 0.0));    // score < 0.5
  isik_arr.detections.push_back(tespitOlustur("kirmizi", 0.95, 7.1, 3.0));    // y > 1.75
  isik_arr.detections.push_back(tespitOlustur("yesil", 0.90, 22.1, 0.2));     // d=20.0 (uzak)
  isik_arr.detections.push_back(tespitOlustur("kirmizi", 0.85, 12.1, -0.4));  // d=10.0 (en yakin)

  auto is1 = isikTespitiSec(isik_arr, on_uc, ayar, sim_t);
  EXPECT_TRUE(is1.taze);
  EXPECT_TRUE(is1.gecerli);
  EXPECT_EQ(is1.isik, "kirmizi");
  EXPECT_NEAR(is1.mesafe_m, 10.0, 1e-6);

  // 1 s'den eski veri (> 1.0 s) yoksayilir -> isik "yok" (taze=false)
  isik_arr.header.stamp = saniyeDamga(18.8);  // 1.2 s eski
  auto is_eski = isikTespitiSec(isik_arr, on_uc, ayar, sim_t);
  EXPECT_FALSE(is_eski.taze);
  EXPECT_FALSE(is_eski.gecerli);
  EXPECT_EQ(is_eski.isik, "yok");

  // header.stamp bos (0,0) ise yoksayilir
  isik_arr.header.stamp = builtin_interfaces::msg::Time();
  auto is_damgasiz = isikTespitiSec(isik_arr, on_uc, ayar, sim_t);
  EXPECT_FALSE(is_damgasiz.taze);

  // 2) Levha: sag banketteki (y=-2.0) alinir, karsi yol (y=5.0) ve score=0.3 yok sayilir
  vision_msgs::msg::Detection3DArray levha_arr;
  levha_arr.header.frame_id = "base_link";
  levha_arr.header.stamp = saniyeDamga(19.6);
  levha_arr.detections.push_back(tespitOlustur("dur", 0.30, 5.1, -1.5));
  levha_arr.detections.push_back(tespitOlustur("girilmez", 0.90, 4.1, 5.0));
  levha_arr.detections.push_back(tespitOlustur("dur", 0.80, 7.1, -2.0));  // d=5.0
  auto lv = levhaTespitiSec(levha_arr, on_uc, ayar, sim_t);
  EXPECT_TRUE(lv.taze);
  EXPECT_TRUE(lv.gecerli);
  EXPECT_EQ(lv.levha, "dur");
  EXPECT_NEAR(lv.mesafe_m, 5.0, 1e-6);

  // 3) Engel: bbox boyutu ile on kenar ve yanal koridor hesabi + statik/dinamik ayrimi
  vision_msgs::msg::Detection3DArray engel_arr;
  engel_arr.header.frame_id = "base_link";
  engel_arr.header.stamp = saniyeDamga(19.7);
  engel_arr.detections.push_back(tespitOlustur("arac", 0.90, 6.0, 3.0, 4.0, 1.8, 1.5));   // |y|-0.9 = 2.1 > 1.75 (disinda)
  engel_arr.detections.push_back(tespitOlustur("yaya", 0.80, 10.4, 0.2, 0.6, 0.6, 1.7));  // on kenar: 10.1 - 2.1 = 8.0 m
  engel_arr.detections.push_back(tespitOlustur("statik", 0.70, 14.5, -1.0, 0.8, 0.8, 1.0));  // 14.1 - 2.1 = 12.0 m
  auto en = engelTespitiSec(engel_arr, on_uc, ayar, sim_t);
  EXPECT_TRUE(en.taze);
  EXPECT_TRUE(en.dinamik_var);
  EXPECT_EQ(en.dinamik_tur, "yaya");
  EXPECT_NEAR(en.dinamik_mesafe_m, 8.0, 1e-6);
  EXPECT_TRUE(en.statik_var);
  EXPECT_NEAR(en.statik_mesafe_m, 12.0, 1e-6);
}

// B3: Kirmizi isikta d=20 m, v=3.0 m/s -> erken durmaz, yumusak frenle 0-5 m icinde durur
TEST(DavranisAgaciTest, B3KirmiziIsikYumusakFrenVeSifirBesMetredeDurur) {
  BT::BehaviorTreeFactory fabrika;
  dugumleriKaydet(fabrika);
  auto bb = sahteKaraTahtaOlustur();
  auto agac = fabrika.createTreeFromFile(YARISMA_XML_YOLU, bb);

  double d = 20.0;
  double v = 3.0;
  const double dt = 0.1;
  const double max_a = 3.0;
  bb->set(anahtar::ISIK, std::string("kirmizi"));

  // d=20 m'de henuz durmaz (erken durma +20p hatasi olmamali)
  bb->set(anahtar::ISIK_MESAFE_M, d);
  bb->set(anahtar::HIZ_MS, v);
  agaciTickle(agac, bb, dt);
  EXPECT_EQ(metinAl(bb, anahtar::KOMUT_MOD), "waypoint");
  EXPECT_GT(sayiAl(bb, anahtar::KOMUT_HIZ), 0.0);

  // Kinematik yaklasim dongusu: max 3.0 m/s^2 ivme sinirli hiz takibi
  bool yavasladi = false;
  for (int adim = 0; adim < 150 && v > 0.02; ++adim) {
    bb->set(anahtar::ISIK_MESAFE_M, d);
    bb->set(anahtar::HIZ_MS, v);
    agaciTickle(agac, bb, dt);

    const std::string mod = metinAl(bb, anahtar::KOMUT_MOD);
    const double hedef_v = (mod == "dur") ? 0.0 : sayiAl(bb, anahtar::KOMUT_HIZ);
    if (hedef_v < 2.95) {
      yavasladi = true;
    }
    const double dv = std::max(-max_a * dt, std::min(1.5 * dt, hedef_v - v));
    v = std::max(0.0, v + dv);
    d = std::max(0.0, d - v * dt);
  }

  EXPECT_TRUE(yavasladi);
  EXPECT_LE(v, 0.05);
  EXPECT_GE(d, 0.0);
  EXPECT_LE(d, 5.0);

  // Durduktan sonra 0-5 m icinde kirmizida 'dur' komutu tutulmali
  bb->set(anahtar::ISIK_MESAFE_M, d);
  bb->set(anahtar::HIZ_MS, 0.0);
  agaciTickle(agac, bb, dt);
  EXPECT_EQ(metinAl(bb, anahtar::KOMUT_MOD), "dur");
  EXPECT_EQ(metinAl(bb, anahtar::KOMUT_NEDEN), "kirmizi_isik");
}

// B3: Sari isikte ikilem bolgesi (mesafe yetmiyorsa gec, yetiyorsa 0-5 m'de dur)
TEST(DavranisAgaciTest, B3SariIsikIkilemBolgesi) {
  BT::BehaviorTreeFactory fabrika;
  dugumleriKaydet(fabrika);
  auto bb = sahteKaraTahtaOlustur();
  auto agac = fabrika.createTreeFromFile(YARISMA_XML_YOLU, bb);

  // 1) v=4.0 m/s -> a=3.0 icin min durma = 16/6 = 2.67 m; d=1.5 m < 2.67 m -> GEC
  bb->set(anahtar::ISIK, std::string("sari"));
  bb->set(anahtar::ISIK_MESAFE_M, 1.5);
  bb->set(anahtar::HIZ_MS, 4.0);
  agaciTickle(agac, bb, 0.1);
  EXPECT_EQ(metinAl(bb, anahtar::KOMUT_MOD), "waypoint");
  EXPECT_GT(sayiAl(bb, anahtar::KOMUT_HIZ), 0.0);

  // 2) v=3.0 m/s, d=12.0 m -> durma mesafesi yetiyor -> 0-5 m icinde dur
  double d = 12.0;
  double v = 3.0;
  const double dt = 0.1;
  for (int adim = 0; adim < 100 && v > 0.02; ++adim) {
    bb->set(anahtar::ISIK_MESAFE_M, d);
    bb->set(anahtar::HIZ_MS, v);
    agaciTickle(agac, bb, dt);
    const std::string mod = metinAl(bb, anahtar::KOMUT_MOD);
    const double hedef_v = (mod == "dur") ? 0.0 : sayiAl(bb, anahtar::KOMUT_HIZ);
    const double dv = std::max(-3.0 * dt, std::min(1.5 * dt, hedef_v - v));
    v = std::max(0.0, v + dv);
    d = std::max(0.0, d - v * dt);
  }
  EXPECT_LE(v, 0.05);
  EXPECT_GE(d, 0.0);
  EXPECT_LE(d, 5.0);
}

// B3: Yesile donunce baslangic gecikmesi olmadan < 5 s icinde kalkis ve olcum
TEST(DavranisAgaciTest, B3YesildeBesSaniyeIcindeKalkisOlcumu) {
  BT::BehaviorTreeFactory fabrika;
  dugumleriKaydet(fabrika);
  auto bb = sahteKaraTahtaOlustur();
  auto agac = fabrika.createTreeFromFile(YARISMA_XML_YOLU, bb);

  YesilKalkisOlcer olcer;
  bb->set(anahtar::ISIK, std::string("kirmizi"));
  bb->set(anahtar::ISIK_MESAFE_M, 2.5);
  bb->set(anahtar::HIZ_MS, 0.0);
  agaciTickle(agac, bb, 0.1);
  olcer.guncelle(sayiAl(bb, anahtar::ZAMAN_S), "kirmizi",
                 metinAl(bb, anahtar::KOMUT_MOD), sayiAl(bb, anahtar::KOMUT_HIZ),
                 metinAl(bb, anahtar::KOMUT_NEDEN), 0.0);
  EXPECT_EQ(metinAl(bb, anahtar::KOMUT_MOD), "dur");

  // Isik yesile doner: ilk tick'te surus komutu verilir
  bb->set(anahtar::ISIK, std::string("yesil"));
  bb->set(anahtar::ISIK_MESAFE_M, 2.5);
  agaciTickle(agac, bb, 0.1);
  EXPECT_EQ(metinAl(bb, anahtar::KOMUT_MOD), "waypoint");
  EXPECT_GT(sayiAl(bb, anahtar::KOMUT_HIZ), 0.0);
  auto d1 = olcer.guncelle(sayiAl(bb, anahtar::ZAMAN_S), "yesil",
                           metinAl(bb, anahtar::KOMUT_MOD), sayiAl(bb, anahtar::KOMUT_HIZ),
                           metinAl(bb, anahtar::KOMUT_NEDEN), 0.0);
  EXPECT_FALSE(d1.olcum_tamam);

  // 0.3 s sonra arac hizlanip 0.25 m/s hiza ulasinca olcum tamamlanir (< 5.0 s)
  bb->set(anahtar::HIZ_MS, 0.25);
  agaciTickle(agac, bb, 0.3);
  auto d2 = olcer.guncelle(sayiAl(bb, anahtar::ZAMAN_S), "yesil",
                           metinAl(bb, anahtar::KOMUT_MOD), sayiAl(bb, anahtar::KOMUT_HIZ),
                           metinAl(bb, anahtar::KOMUT_NEDEN), 0.25);
  EXPECT_TRUE(d2.olcum_tamam);
  EXPECT_LE(d2.son_komut_gecikme_s, 0.2);
  EXPECT_LT(d2.son_kalkis_s, 5.0);
}

// B4: |ileri| <= 1.0 VE |yanal| <= 1.75 (gorev_2 ornegi: ileri 0.78, yanal 1.45 -> icinde; yanal 16 m -> disinda)
TEST(DavranisAgaciTest, B4GorevToleransiIleriVeYanal) {
  BT::BehaviorTreeFactory fabrika;
  dugumleriKaydet(fabrika);
  auto bb = sahteKaraTahtaOlustur();
  auto agac = fabrika.createTreeFromFile(YARISMA_XML_YOLU, bb);

  // 1) Yolcu duragi gorev_2 ornegi: ileri=0.78, yanal=1.45 (oklid=1.646 > 1.0 ama |ileri|<=1.0 && |yanal|<=1.75)
  bb->set(anahtar::MEVCUT_GOREV_ADI, std::string("gorev_2"));
  bb->set(anahtar::MEVCUT_GOREV_TURU, std::string("yolcu"));
  bb->set(anahtar::MEVCUT_GOREV_MESAFE_M, std::hypot(0.78, 1.45));
  bb->set(anahtar::HEDEF_ILERI_MESAFE_M, 0.78);
  bb->set(anahtar::HEDEF_YANAL_MESAFE_M, 1.45);
  bb->set(anahtar::HIZ_MS, 0.0);
  for (int i = 0; i < 172; ++i) {
    agaciTickle(agac, bb, 0.1);
  }
  bool tol_icinde = false;
  bb->get(anahtar::SON_GOREV_TOLERANS_ICINDE, tol_icinde);
  EXPECT_TRUE(tol_icinde);
  int puan = 0;
  bb->get(anahtar::SON_GOREV_PUAN, puan);
  EXPECT_EQ(puan, 70);

  // 2) Gecis gorevi de ayni toleransi kullanir: ileri=0.78, yanal=1.45 -> gecer
  auto bb_gecis = sahteKaraTahtaOlustur();
  bb_gecis->set(anahtar::MEVCUT_GOREV_TURU, std::string("gecis"));
  bb_gecis->set(anahtar::MEVCUT_GOREV_MESAFE_M, std::hypot(0.78, 1.45));
  bb_gecis->set(anahtar::HEDEF_ILERI_MESAFE_M, 0.78);
  bb_gecis->set(anahtar::HEDEF_YANAL_MESAFE_M, 1.45);
  auto agac_gecis = fabrika.createTreeFromFile(YARISMA_XML_YOLU, bb_gecis);
  EXPECT_EQ(agaciTickle(agac_gecis, bb_gecis, 0.1), BT::NodeStatus::SUCCESS);
  int g_idx = -1;
  bb_gecis->get(anahtar::GOREV_INDEKSI, g_idx);
  EXPECT_EQ(g_idx, 1);

  // 3) Yanal 16 m iken ileri <= 1.0 olsa bile tolerans disinda
  auto bb_dis = sahteKaraTahtaOlustur();
  bb_dis->set(anahtar::MEVCUT_GOREV_MESAFE_M, std::hypot(0.5, 16.0));
  bb_dis->set(anahtar::HEDEF_ILERI_MESAFE_M, 0.5);
  bb_dis->set(anahtar::HEDEF_YANAL_MESAFE_M, 16.0);
  bb_dis->set(anahtar::HEDEF_GECILDI, true);
  bb_dis->set(anahtar::HIZ_MS, 0.0);
  auto agac_dis = fabrika.createTreeFromFile(YARISMA_XML_YOLU, bb_dis);
  agaciTickle(agac_dis, bb_dis, 0.1);
  // yanal=16.0 > gecis_yanal_sinir_m (5.0) oldugu icin durak beklemesine GIRMEMELI!
  EXPECT_NE(metinAl(bb_dis, anahtar::ETKIN_EYLEM), "Bekle");
  EXPECT_NE(metinAl(bb_dis, anahtar::KOMUT_NEDEN), "yolcu_duragi");
}

// 4b: 16 m yandan gecilen hedef "gecildi" sayilmaz, "kacirildi" isaretlenir ve atlanir
TEST(DavranisAgaciTest, B4bYandanGecilenHedefKacirildiVeAtlanir) {
  BT::BehaviorTreeFactory fabrika;
  dugumleriKaydet(fabrika);
  auto bb = sahteKaraTahtaOlustur();
  auto agac = fabrika.createTreeFromFile(YARISMA_XML_YOLU, bb);

  HedefTakibi takip(HedefTakibi::Ayarlar{4.0, 0.3, 5.0, 2.0});
  auto adimAt = [&](double on_x, double on_y, double hiz) {
    auto iz = takip.guncelle(0, "gorev_1", true, on_x, on_y, 0.0, 25.0, 0.0, true);
    bb->set(anahtar::ARAC_ON_X, on_x);
    bb->set(anahtar::ARAC_ON_Y, on_y);
    bb->set(anahtar::HIZ_MS, hiz);
    bb->set(anahtar::MEVCUT_GOREV_MESAFE_M, iz.mesafe_m);
    bb->set(anahtar::HEDEF_GECILDI, iz.gecildi);
    bb->set(anahtar::HEDEF_KACIRILDI, iz.kacirildi);
    bb->set(anahtar::HEDEF_EN_YAKIN_M, iz.en_yakin_m);
    bb->set(anahtar::HEDEF_ILERI_MESAFE_M, iz.ileri_mesafe_m);
    bb->set(anahtar::HEDEF_YANAL_MESAFE_M, iz.yanal_mesafe_m);
    return iz;
  };

  // Arac y=16.0'da duz giderek gorev_1 (25, 0) yanindan gecer (07.12 CARLA senaryosu)
  auto i1 = adimAt(20.0, 16.0, 2.5);  // ileri=+5.0, yanal=-16.0
  EXPECT_FALSE(i1.gecildi);
  EXPECT_FALSE(i1.kacirildi);
  agaciTickle(agac, bb, 0.1);
  EXPECT_EQ(metinAl(bb, anahtar::KOMUT_MOD), "waypoint");

  // Tam hizasinda (ileri=+0.5, yanal=-16.0): FrenMesafesindeMi yanlis durak durusu YAPMAMALI!
  auto i2 = adimAt(24.5, 16.0, 2.5);
  EXPECT_FALSE(i2.gecildi);
  EXPECT_FALSE(i2.kacirildi);
  agaciTickle(agac, bb, 0.1);
  EXPECT_EQ(metinAl(bb, anahtar::KOMUT_MOD), "waypoint");
  EXPECT_NE(metinAl(bb, anahtar::KOMUT_NEDEN), "yolcu_duragi");

  // 2.99 m gecince (durus_mesafe=16.28, ileri=-2.99): kacirildi=true -> durmadan/puan almadan atlanir
  auto i3 = adimAt(27.99, 16.0, 2.5);
  EXPECT_FALSE(i3.gecildi);
  EXPECT_TRUE(i3.kacirildi);
  agaciTickle(agac, bb, 0.1);

  int idx = -1;
  bb->get(anahtar::GOREV_INDEKSI, idx);
  EXPECT_EQ(idx, 1);
  EXPECT_EQ(metinAl(bb, anahtar::MEVCUT_GOREV_ADI), "gorev_2");
  EXPECT_EQ(metinAl(bb, anahtar::SON_GOREV_DURUM), "kacirildi");
  int puan = -1;
  bb->get(anahtar::SON_GOREV_PUAN, puan);
  EXPECT_EQ(puan, 0);
  EXPECT_NE(metinAl(bb, anahtar::ETKIN_EYLEM), "Bekle");
}

// B5: Seyir hizlari >= 1.5 m/s; yalniz yolcu/park hedef yaklasiminda 1.0 m/s
TEST(DavranisAgaciTest, B5SeyirHizlariMinimumBirBucuk) {
  BT::BehaviorTreeFactory fabrika;
  dugumleriKaydet(fabrika);

  // 1) Normal seyir -> 3.0 m/s (>= 1.5)
  auto bb1 = sahteKaraTahtaOlustur();
  auto agac1 = fabrika.createTreeFromFile(YARISMA_XML_YOLU, bb1);
  agaciTickle(agac1, bb1, 0.1);
  EXPECT_GE(sayiAl(bb1, anahtar::KOMUT_HIZ), 1.5);

  // 2) Gecis gorevine 2.0 m kala bile 1.0 m/s'ye dusmez (>= 1.5 m/s)
  auto bb2 = sahteKaraTahtaOlustur();
  bb2->set(anahtar::MEVCUT_GOREV_TURU, std::string("gecis"));
  bb2->set(anahtar::MEVCUT_GOREV_MESAFE_M, 2.0);
  bb2->set(anahtar::HEDEF_ILERI_MESAFE_M, 2.0);
  auto agac2 = fabrika.createTreeFromFile(YARISMA_XML_YOLU, bb2);
  agaciTickle(agac2, bb2, 0.1);
  EXPECT_EQ(metinAl(bb2, anahtar::KOMUT_MOD), "waypoint");
  EXPECT_GE(sayiAl(bb2, anahtar::KOMUT_HIZ), 1.5);

  // 3) Yaya gecidi ve durak levhasi sinirlari >= 1.5 m/s
  bb1->set(anahtar::LEVHA, std::string("yaya_gecidi"));
  bb1->set(anahtar::LEVHA_MESAFE_M, 8.0);
  agaciTickle(agac1, bb1, 0.1);
  EXPECT_GE(sayiAl(bb1, anahtar::KOMUT_HIZ), 1.5);
}

// C2b: Dinamik engel (yaya/arac) uzakta yavaslar, < fren+3m'de durur, cikinca/1s gorunmezse devam; statik 6m'de durur
TEST(DavranisAgaciTest, C2bDinamikEngelYavaslaDurVeDevam) {
  BT::BehaviorTreeFactory fabrika;
  dugumleriKaydet(fabrika);
  auto bb = sahteKaraTahtaOlustur();
  auto agac = fabrika.createTreeFromFile(YARISMA_XML_YOLU, bb);

  // 1) Yaya d=6.0 m, v=2.5 m/s (d_fren + 3.0 = 1.56 + 3.0 = 4.56 < 6.0): hiz duser ama durmaz
  bb->set(anahtar::HIZ_MS, 2.5);
  bb->set(anahtar::DINAMIK_ENGEL_VAR, true);
  bb->set(anahtar::DINAMIK_ENGEL_TUR, std::string("yaya"));
  bb->set(anahtar::DINAMIK_ENGEL_MESAFE_M, 6.0);
  bb->set(anahtar::ENGEL_MESAFE_M, 6.0);
  agaciTickle(agac, bb, 0.1);
  EXPECT_EQ(metinAl(bb, anahtar::KOMUT_MOD), "waypoint");
  EXPECT_LT(sayiAl(bb, anahtar::KOMUT_HIZ), 2.5);
  EXPECT_GT(sayiAl(bb, anahtar::KOMUT_HIZ), 0.0);

  // 2) Yaya d=4.0 m < 4.56 m -> dur ve bekle
  bb->set(anahtar::DINAMIK_ENGEL_MESAFE_M, 4.0);
  bb->set(anahtar::ENGEL_MESAFE_M, 4.0);
  agaciTickle(agac, bb, 0.1);
  EXPECT_EQ(metinAl(bb, anahtar::KOMUT_MOD), "dur");
  EXPECT_DOUBLE_EQ(sayiAl(bb, anahtar::KOMUT_HIZ), 0.0);
  EXPECT_EQ(metinAl(bb, anahtar::KOMUT_NEDEN), "dinamik_engel");

  // 3) Yaya yoldan cikinca (veya 1 s gorunmezse) devam
  bb->set(anahtar::DINAMIK_ENGEL_VAR, false);
  bb->set(anahtar::DINAMIK_ENGEL_TUR, std::string("yok"));
  bb->set(anahtar::DINAMIK_ENGEL_MESAFE_M, sonsuzMesafe());
  bb->set(anahtar::ENGEL_MESAFE_M, sonsuzMesafe());
  agaciTickle(agac, bb, 0.1);
  EXPECT_EQ(metinAl(bb, anahtar::KOMUT_MOD), "waypoint");
  EXPECT_NEAR(sayiAl(bb, anahtar::KOMUT_HIZ), 3.0, 1e-6);

  // 4) Statik engel eski kural (6 m'de dur)
  bb->set(anahtar::STATIK_ENGEL_MESAFE_M, 5.5);
  bb->set(anahtar::ENGEL_MESAFE_M, 5.5);
  agaciTickle(agac, bb, 0.1);
  EXPECT_EQ(metinAl(bb, anahtar::KOMUT_MOD), "dur");
  EXPECT_EQ(metinAl(bb, anahtar::KOMUT_NEDEN), "engel_yakin");
}

// C3: Statik engelde yerel_durum == sakiniyor -> durmaz (RotaSur 2.0 m/s, statik_engel_sakin)
TEST(DavranisAgaciTest, C3StatikEngelSakinmaDurmaz) {
  BT::BehaviorTreeFactory fabrika;
  dugumleriKaydet(fabrika);
  auto bb = sahteKaraTahtaOlustur();
  auto agac = fabrika.createTreeFromFile(YARISMA_XML_YOLU, bb);

  // Yerel planlayici sakinma yapiyor; engel kaydirilmis yol koridoru disinda (koridor = inf)
  bb->set(anahtar::YEREL_DURUM, std::string("sakiniyor"));
  bb->set(anahtar::YEREL_TARAF, std::string("sol"));
  bb->set(anahtar::YEREL_KAYDIRMA_M, 1.96);
  bb->set(anahtar::STATIK_KORIDOR_ETKIN, true);
  bb->set(anahtar::STATIK_KORIDOR_ENGEL_MESAFE_M, sonsuzMesafe());
  bb->set(anahtar::STATIK_ENGEL_MESAFE_M, 5.0);

  agaciTickle(agac, bb, 0.1);
  EXPECT_EQ(metinAl(bb, anahtar::KOMUT_MOD), "waypoint");
  EXPECT_NEAR(sayiAl(bb, anahtar::KOMUT_HIZ), 2.0, 1e-6);
  EXPECT_EQ(metinAl(bb, anahtar::KOMUT_NEDEN), "statik_engel_sakin");
  EXPECT_EQ(metinAl(bb, anahtar::ETKIN_EYLEM), "RotaSur");
}

// C3: Yerel yol kapali ise fren mesafesinde Dur ("statik_engel_kapali")
TEST(DavranisAgaciTest, C3StatikEngelKapaliFrenMesafesindeDurur) {
  BT::BehaviorTreeFactory fabrika;
  dugumleriKaydet(fabrika);
  auto bb = sahteKaraTahtaOlustur();
  auto agac = fabrika.createTreeFromFile(YARISMA_XML_YOLU, bb);

  bb->set(anahtar::YEREL_DURUM, std::string("kapali"));
  bb->set(anahtar::HIZ_MS, 3.0);
  // v=3.0, a=2.0, pay=1.5 -> d_fren = 2.25 + 1.5 = 3.75 m. d=15 m'de henuz durmaz
  bb->set(anahtar::STATIK_ENGEL_MESAFE_M, 15.0);
  bb->set(anahtar::STATIK_KORIDOR_ETKIN, true);
  bb->set(anahtar::STATIK_KORIDOR_ENGEL_MESAFE_M, 15.0);
  agaciTickle(agac, bb, 0.1);
  EXPECT_EQ(metinAl(bb, anahtar::KOMUT_MOD), "waypoint");

  // d=3.5 m <= 3.75 m -> Dur ("statik_engel_kapali")
  bb->set(anahtar::STATIK_ENGEL_MESAFE_M, 3.5);
  bb->set(anahtar::STATIK_KORIDOR_ENGEL_MESAFE_M, 3.5);
  agaciTickle(agac, bb, 0.1);
  EXPECT_EQ(metinAl(bb, anahtar::KOMUT_MOD), "dur");
  EXPECT_DOUBLE_EQ(sayiAl(bb, anahtar::KOMUT_HIZ), 0.0);
  EXPECT_EQ(metinAl(bb, anahtar::KOMUT_NEDEN), "statik_engel_kapali");
}

// C3 + C2: Guvenlik koridoru (kaydirilmis yolda yandaki engel durdurmaz; icinde acil 3 m; |v|<0.3 statik)
TEST(DavranisAgaciTest, C3GuvenlikKoridoruVeParkEtmeHizAyrimi) {
  AlgiEsikAyarlari ayar;
  const double on_uc = 1.80;
  const double sim_t = 30.0;
  const double koridor_yari = 1.22 * 0.5 + 0.3;  // 0.91 m

  // Kaydirilmis yerel yol: x=0..10 arasinda y=0'dan y=2.0'a cikar
  std::vector<PlanNoktasi> yerel_yol;
  for (int i = 0; i <= 30; ++i) {
    PlanNoktasi pn;
    pn.x = static_cast<double>(i);
    pn.y = (i >= 8 && i <= 16) ? 2.0 : 0.0;
    yerel_yol.push_back(pn);
  }

  // Park etmis arac (|v|=0.05 < 0.3) x=12, y=0 (kaydirilmis yolun 2 m saginda = yanda)
  vision_msgs::msg::Detection3DArray arr;
  arr.header.frame_id = "base_link";
  arr.header.stamp = saniyeDamga(29.9);
  auto park_arac = tespitOlustur("arac", 0.95, 12.0, 0.0, 4.0, 1.5, 1.4);
  park_arac.id = "99|v=0.05";
  arr.detections.push_back(park_arac);

  // 1) Karar tarafi |v|<0.3 oldugu icin statik olarak ayirir
  auto en = engelTespitiSec(arr, on_uc, ayar, sim_t);
  EXPECT_FALSE(en.dinamik_var);
  EXPECT_TRUE(en.statik_var);

  // 2) Kaydirilmis yolda engel yanda kalir (|yanal|=2.0 - 0.75 = 1.25 > 0.91) -> koridorda yok (inf)
  const double d_kay = yerelKoridordaStatikEngelSec(
      arr, on_uc, yerel_yol, 0.0, 0.0, 0.0, koridor_yari, ayar, sim_t);
  EXPECT_FALSE(std::isfinite(d_kay));

  // 3) Kuresel duz yolda (y=0) ise engel tam koridor icinde -> on kenar 10.0 - 1.8 = 8.2 m
  std::vector<PlanNoktasi> duz_yol;
  for (int i = 0; i <= 30; ++i) {
    duz_yol.push_back({static_cast<double>(i), 0.0, 0.0, false});
  }
  const double d_duz = yerelKoridordaStatikEngelSec(
      arr, on_uc, duz_yol, 0.0, 0.0, 0.0, koridor_yari, ayar, sim_t);
  EXPECT_NEAR(d_duz, 8.2, 1e-6);

  // 4) Sakinma sirasinda acil dur esigi 3 m: 4.5 m'de durmaz, 2.5 m'de durur
  BT::BehaviorTreeFactory fabrika;
  dugumleriKaydet(fabrika);
  auto bb = sahteKaraTahtaOlustur();
  auto agac = fabrika.createTreeFromFile(YARISMA_XML_YOLU, bb);
  bb->set(anahtar::YEREL_DURUM, std::string("sakiniyor"));
  bb->set(anahtar::STATIK_KORIDOR_ETKIN, true);
  bb->set(anahtar::STATIK_KORIDOR_ENGEL_MESAFE_M, 4.5);
  agaciTickle(agac, bb, 0.1);
  EXPECT_EQ(metinAl(bb, anahtar::KOMUT_MOD), "waypoint");

  bb->set(anahtar::STATIK_KORIDOR_ENGEL_MESAFE_M, 2.5);
  agaciTickle(agac, bb, 0.1);
  EXPECT_EQ(metinAl(bb, anahtar::KOMUT_MOD), "dur");
  EXPECT_EQ(metinAl(bb, anahtar::KOMUT_NEDEN), "engel_yakin");
}

// A4: Takilma >4s -> 1 kez geri vites (-0.8 m/s, 1.5 m) + yeniden plan; 2. takilmada dur ve bekle
TEST(DavranisAgaciTest, A4TakilmaDortSaniyeKurtarmaBirKezVeIkinciTakilmadaDur) {
  BT::BehaviorTreeFactory fabrika;
  dugumleriKaydet(fabrika);
  auto bb = sahteKaraTahtaOlustur();

  int yeniden_plan_sayac = 0;
  YenidenPlanIstekCb yp_cb = [&](double) {
    yeniden_plan_sayac += 1;
    return true;
  };
  bb->set(anahtar::YENIDEN_PLAN_ISTEK_CB, yp_cb);

  auto agac = fabrika.createTreeFromFile(YARISMA_XML_YOLU, bb);

  // Normal surus komutu (3.0 m/s > 0.5) baslat, ama arac hareketsiz (0.01 m/s < 0.05)
  bb->set(anahtar::HIZ_MS, 0.01);
  agaciTickle(agac, bb, 0.1);  // ilk komut waypoint 3.0 m/s yazilir
  EXPECT_EQ(metinAl(bb, anahtar::KOMUT_MOD), "waypoint");

  // 4.0 saniye boyunca henuz takilma tetiklenmemeli (baslangic tick'i dahil 41 tick -> 4.0 s)
  for (int i = 0; i < 41; ++i) {
    agaciTickle(agac, bb, 0.1);
    int ts = -1;
    bb->get(anahtar::TAKILMA_SAYISI, ts);
    EXPECT_EQ(ts, 0);
  }
  EXPECT_EQ(metinAl(bb, anahtar::KOMUT_MOD), "waypoint");

  // 4.1 s (> 4 s) -> 1. takilma: takilma_sayisi=1, geri vites (-0.8 m/s) kurtarma baslar
  BT::NodeStatus s = agaciTickle(agac, bb, 0.1);
  int ts1 = -1;
  bb->get(anahtar::TAKILMA_SAYISI, ts1);
  EXPECT_EQ(ts1, 1);
  EXPECT_EQ(s, BT::NodeStatus::RUNNING);
  EXPECT_EQ(metinAl(bb, anahtar::KOMUT_MOD), "geri");
  EXPECT_NEAR(sayiAl(bb, anahtar::KOMUT_HIZ), -0.8, 1e-6);
  EXPECT_EQ(metinAl(bb, anahtar::KOMUT_NEDEN), "takilma_kurtarma");

  // 0.8 m geri gitti -> hala RUNNING
  bb->set(anahtar::ARAC_X, -0.8);
  s = agaciTickle(agac, bb, 0.5);
  EXPECT_EQ(s, BT::NodeStatus::RUNNING);
  EXPECT_EQ(metinAl(bb, anahtar::KOMUT_MOD), "geri");

  // 1.5 m geri tamamlandi -> yeniden planlama cagrilir, kurtarma biter
  bb->set(anahtar::ARAC_X, -1.6);
  s = agaciTickle(agac, bb, 0.5);
  EXPECT_EQ(s, BT::NodeStatus::SUCCESS);
  EXPECT_EQ(yeniden_plan_sayac, 1);

  // Sonraki tick'te tekrar ileri surer
  agaciTickle(agac, bb, 0.1);
  EXPECT_EQ(metinAl(bb, anahtar::KOMUT_MOD), "waypoint");
  EXPECT_GT(sayiAl(bb, anahtar::KOMUT_HIZ), 0.5);

  // 2. kez > 4 s takilma (baslangic + 4.1 s = 42 tick) -> kurtarma hakki kalmadigi icin dur ve bekle ("takildi")
  for (int i = 0; i < 42; ++i) {
    agaciTickle(agac, bb, 0.1);
  }
  int ts2 = -1;
  bb->get(anahtar::TAKILMA_SAYISI, ts2);
  EXPECT_EQ(ts2, 2);
  EXPECT_EQ(metinAl(bb, anahtar::KOMUT_MOD), "dur");
  EXPECT_DOUBLE_EQ(sayiAl(bb, anahtar::KOMUT_HIZ), 0.0);
  EXPECT_EQ(metinAl(bb, anahtar::KOMUT_NEDEN), "takildi");
  EXPECT_EQ(yeniden_plan_sayac, 1);  // 2. takilmada geri vites / yeniden planlama yok

  // Sonraki tick'lerde de durmaya devam etmeli (kilitlenmis bekleme)
  agaciTickle(agac, bb, 0.5);
  EXPECT_EQ(metinAl(bb, anahtar::KOMUT_MOD), "dur");
  EXPECT_EQ(metinAl(bb, anahtar::KOMUT_NEDEN), "takildi");
}

// A4: Kirmizi isik gibi bilinclidurma sirasinda > 4 s hareketsizlik takilma sayilmaz
TEST(DavranisAgaciTest, A4BilincliDurustaTakilmaTetiklenmez) {
  BT::BehaviorTreeFactory fabrika;
  dugumleriKaydet(fabrika);
  auto bb = sahteKaraTahtaOlustur();
  auto agac = fabrika.createTreeFromFile(YARISMA_XML_YOLU, bb);

  bb->set(anahtar::ISIK, std::string("kirmizi"));
  bb->set(anahtar::ISIK_MESAFE_M, 2.5);
  bb->set(anahtar::HIZ_MS, 0.0);
  for (int i = 0; i < 60; ++i) {
    agaciTickle(agac, bb, 0.1);
  }
  int ts = -1;
  bb->get(anahtar::TAKILMA_SAYISI, ts);
  EXPECT_EQ(ts, 0);
  EXPECT_EQ(metinAl(bb, anahtar::KOMUT_NEDEN), "kirmizi_isik");
}

namespace {

std::vector<ParkYeriBilgisi> ornekParkYerleriOlustur() {
  return {
      {1, "park_1", "park", 94.0, -1.2, 0.0, 2.4, 6.5},
      {2, "park_2", "park_yasak", 101.0, -1.2, 0.0, 2.4, 6.5},
      {3, "park_3", "park", 108.0, -1.2, 0.0, 2.4, 6.5},
  };
}

}  // namespace

// D3 Geometri: 4 teker kontrolu -> tam / eksik (2+ teker disarida) / uygun_degil (yasak veya engelli)
TEST(DavranisAgaciTest, D3ParkSonucuGeometriTamEksikUygunDegil) {
  ParkYeriBilgisi yer1{1, "park_1", "park", 10.0, 0.0, 0.0, 2.4, 6.5};
  ParkYeriBilgisi yasak_yer{2, "park_2", "park_yasak", 10.0, 0.0, 0.0, 2.4, 6.5};

  // 1) Tam park: 4 teker yer icinde (merkez=(10,0), iz=1.3 -> y=+-0.65 <= +-1.2; dingil=1.5 -> x=9..10.5)
  auto s_tam = parkSonucuHesapla(yer1, 9.0, 0.0, 0.0, 1.50, 1.30, {});
  EXPECT_EQ(s_tam.sonuc, "tam");
  EXPECT_EQ(s_tam.icerde_teker, 4);
  EXPECT_EQ(s_tam.puan, 80);

  // 2) Eksik park: sag iki teker cizgi disinda (y=-0.9 -> sag tekerler y=-1.55 < -1.2)
  auto s_eksik = parkSonucuHesapla(yer1, 9.0, -0.9, 0.0, 1.50, 1.30, {});
  EXPECT_EQ(s_eksik.sonuc, "eksik");
  EXPECT_EQ(s_eksik.icerde_teker, 2);
  EXPECT_EQ(s_eksik.disarda_teker, 2);
  EXPECT_EQ(s_eksik.puan, 20);

  // 3) Uygun degil (park_yasak levha)
  auto s_yasak = parkSonucuHesapla(yasak_yer, 9.0, 0.0, 0.0, 1.50, 1.30, {});
  EXPECT_EQ(s_yasak.sonuc, "uygun_degil");
  EXPECT_EQ(s_yasak.puan, -20);

  // 4) Uygun degil (yer icinde engel)
  std::vector<EngelKutusu2D> engeller = {{10.2, 0.1, 0.0, 1.0, 1.0}};
  auto s_engel = parkSonucuHesapla(yer1, 9.0, 0.0, 0.0, 1.50, 1.30, engeller);
  EXPECT_EQ(s_engel.sonuc, "uygun_degil");
  EXPECT_EQ(s_engel.puan, -20);
}

// D2+D3 Agac akisi: park_giris -> sec (1. dolu + 2. yasak -> 3.) -> 1.0 m/s -> son 3 m 0.6 m/s -> duzeltme -> tam
TEST(DavranisAgaciTest, D2D3ParkGirisSecManevraDuzeltmeVeTam) {
  BT::BehaviorTreeFactory fabrika;
  dugumleriKaydet(fabrika);
  auto bb = sahteKaraTahtaOlustur();

  int plan_istek_id = -1;
  int plan_istek_sayac = 0;
  ParkPlaniIstekCb park_cb = [&](int yer_id) {
    plan_istek_id = yer_id;
    plan_istek_sayac += 1;
  };
  bb->set(anahtar::PARK_PLANI_ISTEK_CB, park_cb);
  bb->set(anahtar::PARK_YERLERI, ornekParkYerleriOlustur());
  bb->set(anahtar::PARK_YERLERI_HAZIR, true);

  // 1. yer dolu, 2. yer park_yasak -> 3. yer secilmeli
  std::vector<EngelKutusu2D> engeller = {{94.0, -1.2, 0.0, 4.79, 2.16}};
  bb->set(anahtar::ENGEL_KUTULARI, engeller);

  // Tum yolcu gorevleri bitti, arac park_giris'e (90, 0) ulasmis durumda
  bb->set(anahtar::GOREV_INDEKSI, 2);
  bb->set(anahtar::MEVCUT_GOREV_ADI, std::string("yok"));
  bb->set(anahtar::MEVCUT_GOREV_TURU, std::string("yok"));
  bb->set(anahtar::MEVCUT_GOREV_MESAFE_M, -1.0);
  bb->set(anahtar::ARAC_X, 88.2);
  bb->set(anahtar::ARAC_Y, 0.0);
  bb->set(anahtar::ARAC_ON_X, 90.0);
  bb->set(anahtar::ARAC_ON_Y, 0.0);
  bb->set(anahtar::PARK_MESAFE_M, 0.0);
  bb->set(anahtar::HEDEF_ILERI_MESAFE_M, 0.0);
  bb->set(anahtar::HEDEF_YANAL_MESAFE_M, 0.0);

  auto agac = fabrika.createTreeFromFile(YARISMA_XML_YOLU, bb);

  // Hedef yer #3 merkez=(108.0, -1.2), on_uc=1.80 -> hedef base_link x = 108 + 3.25 - 0.4 - 1.80 = 109.05
  // Uzak mesafe (>3 m) -> 1.0 m/s
  agaciTickle(agac, bb, 0.1);
  EXPECT_EQ(plan_istek_id, 3);
  EXPECT_EQ(plan_istek_sayac, 1);
  int secili = -1;
  bb->get(anahtar::PARK_YERI, secili);
  EXPECT_EQ(secili, 3);
  EXPECT_EQ(metinAl(bb, anahtar::KOMUT_MOD), "waypoint");
  EXPECT_NEAR(sayiAl(bb, anahtar::KOMUT_HIZ), 1.0, 1e-6);

  // Son 3 m (< 3.0 m) -> 0.6 m/s
  bb->set(anahtar::ARAC_X, 107.0);
  bb->set(anahtar::ARAC_Y, -1.0);
  bb->set(anahtar::ARAC_ON_X, 108.8);
  bb->set(anahtar::ARAC_ON_Y, -1.0);
  agaciTickle(agac, bb, 0.1);
  EXPECT_EQ(metinAl(bb, anahtar::KOMUT_MOD), "waypoint");
  EXPECT_NEAR(sayiAl(bb, anahtar::KOMUT_HIZ), 0.6, 1e-6);

  // Hedefe vardi ama heading hatasi 8 deg (> 5 deg) ve hiz=0 -> 1 kez geri duzeltme baslamali
  bb->set(anahtar::ARAC_X, 109.0);
  bb->set(anahtar::ARAC_Y, -1.2);
  bb->set(anahtar::ARAC_YAW, 8.0 * M_PI / 180.0);
  bb->set(anahtar::HIZ_MS, 0.0);
  agaciTickle(agac, bb, 0.1);  // ILERLE -> DUR_KONTROL -> DUZELTME_GERI
  EXPECT_EQ(metinAl(bb, anahtar::KOMUT_MOD), "geri");
  EXPECT_EQ(metinAl(bb, anahtar::KOMUT_NEDEN), "park_duzeltme_geri");
  EXPECT_EQ(metinAl(bb, anahtar::PARK_DURUM), "duzeltme");

  // 1.5 m geri gitti -> yeni park plani ister ve bekleme sonrasi tekrar ILERLE'ye gecer
  bb->set(anahtar::ARAC_X, 107.4);
  bb->set(anahtar::HIZ_MS, 0.0);
  agaciTickle(agac, bb, 0.5);
  EXPECT_EQ(plan_istek_sayac, 2);
  agaciTickle(agac, bb, 0.3);  // GERI_DUR_BEKLE -> ILERLE
  agaciTickle(agac, bb, 0.1);
  EXPECT_EQ(metinAl(bb, anahtar::KOMUT_MOD), "waypoint");

  // Hizalanmis sekilde hedefe vardi -> dur ve park_sonucu="tam"
  bb->set(anahtar::ARAC_X, 109.05);
  bb->set(anahtar::ARAC_Y, -1.2);
  bb->set(anahtar::ARAC_YAW, 0.02);
  bb->set(anahtar::HIZ_MS, 0.0);
  agaciTickle(agac, bb, 0.1);
  EXPECT_EQ(metinAl(bb, anahtar::KOMUT_MOD), "dur");
  EXPECT_EQ(metinAl(bb, anahtar::PARK_SONUCU), "tam");
  EXPECT_EQ(metinAl(bb, anahtar::PARK_DURUM), "tam");
  bool bitti = false;
  bb->get(anahtar::PARK_TAMAMLANDI, bitti);
  EXPECT_TRUE(bitti);
}

// D2: Alan doluysa bekle ve dur -> bosalinca secip devam et
TEST(DavranisAgaciTest, D2ParkAlaniDoluBekleVeBosalincaSec) {
  BT::BehaviorTreeFactory fabrika;
  dugumleriKaydet(fabrika);
  auto bb = sahteKaraTahtaOlustur();
  bb->set(anahtar::PARK_YERLERI, ornekParkYerleriOlustur());
  bb->set(anahtar::PARK_YERLERI_HAZIR, true);

  // 1 ve 3 dolu, 2 yasak -> alan dolu
  std::vector<EngelKutusu2D> hepsi_dolu = {
      {94.0, -1.2, 0.0, 4.79, 2.16},
      {108.0, -1.2, 0.0, 4.79, 2.16},
  };
  bb->set(anahtar::ENGEL_KUTULARI, hepsi_dolu);
  bb->set(anahtar::GOREV_INDEKSI, 2);
  bb->set(anahtar::PARK_MESAFE_M, 0.0);
  bb->set(anahtar::HEDEF_ILERI_MESAFE_M, 0.0);
  bb->set(anahtar::HEDEF_YANAL_MESAFE_M, 0.0);

  auto agac = fabrika.createTreeFromFile(YARISMA_XML_YOLU, bb);
  agaciTickle(agac, bb, 0.1);
  EXPECT_EQ(metinAl(bb, anahtar::KOMUT_MOD), "dur");
  EXPECT_EQ(metinAl(bb, anahtar::KOMUT_NEDEN), "park_alan_dolu");
  EXPECT_EQ(metinAl(bb, anahtar::PARK_DURUM), "alan_dolu");

  // 3. yerdeki engel cekilince 3. yer secilir ve manevra baslar
  std::vector<EngelKutusu2D> yer1_dolu = {{94.0, -1.2, 0.0, 4.79, 2.16}};
  bb->set(anahtar::ENGEL_KUTULARI, yer1_dolu);
  agaciTickle(agac, bb, 0.1);
  int secili = -1;
  bb->get(anahtar::PARK_YERI, secili);
  EXPECT_EQ(secili, 3);
  EXPECT_EQ(metinAl(bb, anahtar::KOMUT_MOD), "waypoint");
  EXPECT_EQ(metinAl(bb, anahtar::PARK_DURUM), "manevra");
}

// D2: park_giris anindan 3 dk (180 s) asilirsa park_zaman_asimi (dur)
TEST(DavranisAgaciTest, D2ParkUcDakikaZamanAsimi) {
  BT::BehaviorTreeFactory fabrika;
  dugumleriKaydet(fabrika);
  auto bb = sahteKaraTahtaOlustur();
  bb->set(anahtar::PARK_YERLERI, ornekParkYerleriOlustur());
  bb->set(anahtar::PARK_YERLERI_HAZIR, true);
  bb->set(anahtar::GOREV_INDEKSI, 2);
  bb->set(anahtar::PARK_MESAFE_M, 0.0);
  bb->set(anahtar::HEDEF_ILERI_MESAFE_M, 0.0);
  bb->set(anahtar::HEDEF_YANAL_MESAFE_M, 0.0);

  auto agac = fabrika.createTreeFromFile(YARISMA_XML_YOLU, bb);
  agaciTickle(agac, bb, 0.1);  // t=10.1 -> park_giris latch, manevra baslar
  EXPECT_EQ(metinAl(bb, anahtar::KOMUT_MOD), "waypoint");

  // 180.5 s sonra -> park_zaman_asimi
  bb->set(anahtar::ZAMAN_S, 190.6);
  agaciTickle(agac, bb, 0.1);
  EXPECT_EQ(metinAl(bb, anahtar::KOMUT_MOD), "dur");
  EXPECT_EQ(metinAl(bb, anahtar::KOMUT_NEDEN), "park_zaman_asimi");
  EXPECT_EQ(metinAl(bb, anahtar::PARK_DURUM), "park_zaman_asimi");
  bool bitti = false;
  bb->get(anahtar::PARK_TAMAMLANDI, bitti);
  EXPECT_TRUE(bitti);
}

// D2/D3: Park yaklasimi ve park manevrasi sirasinda koridor disindaki dolu yer durdurmaz,
// koridor icindeki engel durdurur; bbox kenari + yonelim hesaba katilir.
TEST(DavranisAgaciTest, D2D3ParkKoridorEngelVeYanDoluYerDurdurmaz) {
  AlgiEsikAyarlari ayar;
  const double on_uc = 1.80;
  const double sim_t = 40.0;
  const double koridor_yari = 1.22 * 0.5 + 0.3;  // 0.91 m

  // Serit merkezi y = 2.9 m'de gider, x = 13.5..18.5 arasi park_3'e (y = 0.0) girer
  std::vector<PlanNoktasi> park_yolu;
  for (int i = 0; i <= 13; ++i) {
    park_yolu.push_back({static_cast<double>(i), 2.9, 0.0, true});
  }
  park_yolu.push_back({15.0, 2.2, -0.35, true});
  park_yolu.push_back({17.0, 0.8, -0.35, true});
  park_yolu.push_back({18.5, 0.0, 0.0, true});
  park_yolu.push_back({22.0, 0.0, 0.0, true});

  // 1. yerdeki dolu Tesla (4.8x2.2 m): serit merkezinin 2.9 m saginda (sol kenar 1.8 m, koridor sag kenari 1.99 m)
  vision_msgs::msg::Detection3DArray yan_arr;
  yan_arr.header.frame_id = "base_link";
  yan_arr.header.stamp = saniyeDamga(39.9);
  auto yer1_tesla = tespitOlustur("arac", 0.95, 5.5, -2.9, 4.8, 2.2, 1.4);
  yer1_tesla.id = "11|v=0.0";
  yan_arr.detections.push_back(yer1_tesla);

  // Yol henuz yokken bile bbox kenari |y| - sy/2 = 2.9 - 1.1 = 1.80 >= 0.91 -> koridorda degil
  const double d_bos_yol = yerelKoridordaStatikEngelSec(
      yan_arr, on_uc, {}, 0.0, 2.9, 0.0, koridor_yari, ayar, sim_t);
  EXPECT_FALSE(std::isfinite(d_bos_yol));

  // Takip edilen park yolu uzerinde koridor disi dolu yer -> +inf
  const double d_park_yan = yerelKoridordaStatikEngelSec(
      yan_arr, on_uc, park_yolu, 0.0, 2.9, 0.0, koridor_yari, ayar, sim_t);
  EXPECT_FALSE(std::isfinite(d_park_yan));

  // Dondurulmus bbox kontrolu: merkez y = 2.0'da sx=4.0, sy=1.0 kutu 90 deg donunce
  // yanal yarisi 2.0 m olur -> |2.0| - 2.0 = 0.0 < 0.91 -> koridora girer
  vision_msgs::msg::Detection3DArray donuk_arr;
  donuk_arr.header.frame_id = "base_link";
  donuk_arr.header.stamp = saniyeDamga(39.9);
  auto donuk = tespitOlustur("koni", 0.9, 6.0, 2.0, 4.0, 1.0, 1.0);
  donuk.bbox.center.orientation.z = std::sin(0.25 * 3.141592653589793);
  donuk.bbox.center.orientation.w = std::cos(0.25 * 3.141592653589793);
  donuk_arr.detections.push_back(donuk);
  const double d_donuk = yerelKoridordaStatikEngelSec(
      donuk_arr, on_uc, {}, 0.0, 0.0, 0.0, koridor_yari, ayar, sim_t);
  EXPECT_TRUE(std::isfinite(d_donuk));

  // Koridor icinde park yolu hedefinde duran engel (park_yolu ucunda x=19.0, y=0.0) -> algilanir
  vision_msgs::msg::Detection3DArray koridor_arr = yan_arr;
  auto koridor_engel = tespitOlustur("arac", 0.95, 4.2, -0.4, 2.0, 1.4, 1.4);
  koridor_engel.id = "22|v=0.0";
  koridor_arr.detections.push_back(koridor_engel);
  // Arac park_yolu uzerinde manevrada (x=15.0, y=2.2, yaw=-0.35) -> Engel x~19.0, y~0.4 koridorda
  const double d_koridor = yerelKoridordaStatikEngelSec(
      koridor_arr, on_uc, park_yolu, 15.0, 2.2, -0.35, koridor_yari, ayar, sim_t);
  EXPECT_TRUE(std::isfinite(d_koridor));

  // Agac: park manevrasinda koridor disi (+inf) iken yerel_durum='kapali' gelse bile durmaz;
  // koridor ici kisa mesafe gelince durur.
  BT::BehaviorTreeFactory fabrika;
  dugumleriKaydet(fabrika);
  auto bb = sahteKaraTahtaOlustur();
  bb->set(anahtar::PARK_YERLERI, ornekParkYerleriOlustur());
  bb->set(anahtar::PARK_YERLERI_HAZIR, true);
  bb->set(anahtar::GOREV_INDEKSI, 2);
  bb->set(anahtar::PARK_MESAFE_M, 0.0);
  bb->set(anahtar::HEDEF_ILERI_MESAFE_M, 0.0);
  bb->set(anahtar::HEDEF_YANAL_MESAFE_M, 0.0);
  bb->set(anahtar::STATIK_KORIDOR_ETKIN, true);
  bb->set(anahtar::STATIK_KORIDOR_ENGEL_MESAFE_M, sonsuzMesafe());
  bb->set(anahtar::STATIK_ENGEL_MESAFE_M, 1.2);
  bb->set(anahtar::YEREL_DURUM, std::string("kapali"));

  auto agac = fabrika.createTreeFromFile(YARISMA_XML_YOLU, bb);
  agaciTickle(agac, bb, 0.1);
  EXPECT_EQ(metinAl(bb, anahtar::KOMUT_MOD), "waypoint");
  EXPECT_EQ(metinAl(bb, anahtar::PARK_DURUM), "manevra");

  // Koridor ici engel 1.0 m'ye girince durur
  bb->set(anahtar::STATIK_KORIDOR_ENGEL_MESAFE_M, 1.0);
  agaciTickle(agac, bb, 0.1);
  EXPECT_EQ(metinAl(bb, anahtar::KOMUT_MOD), "dur");
}
