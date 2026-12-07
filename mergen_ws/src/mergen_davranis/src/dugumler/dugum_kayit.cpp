#include "mergen_davranis/dugumler/dugum_kayit.hpp"

#include "mergen_davranis/dugumler/eylemler.hpp"
#include "mergen_davranis/dugumler/kosullar.hpp"

namespace mergen_davranis {

void dugumleriKaydet(BT::BehaviorTreeFactory& fabrika) {
  // Kosullar
  fabrika.registerNodeType<HedefeVardiMi>("HedefeVardiMi");
  fabrika.registerNodeType<HedefeVardiVeyaGectiMi>("HedefeVardiVeyaGectiMi");
  fabrika.registerNodeType<HedefKacirildiMi>("HedefKacirildiMi");
  fabrika.registerNodeType<FrenMesafesindeMi>("FrenMesafesindeMi");
  fabrika.registerNodeType<HedefTuru>("HedefTuru");
  fabrika.registerNodeType<HedefeYakinMi>("HedefeYakinMi");
  fabrika.registerNodeType<LevhaVarMi>("LevhaVarMi");
  fabrika.registerNodeType<IsikKirmiziMi>("IsikKirmiziMi");
  fabrika.registerNodeType<IsikSariMi>("IsikSariMi");
  fabrika.registerNodeType<IsikDurmaliMi>("IsikDurmaliMi");
  fabrika.registerNodeType<DinamikEngelVarMi>("DinamikEngelVarMi");
  fabrika.registerNodeType<DinamikEngelDurmaliMi>("DinamikEngelDurmaliMi");
  fabrika.registerNodeType<EngelYakinMi>("EngelYakinMi");
  fabrika.registerNodeType<YayaVarMi>("YayaVarMi");
  fabrika.registerNodeType<KonumGuvenilirMi>("KonumGuvenilirMi");
  fabrika.registerNodeType<TumGorevlerBittiMi>("TumGorevlerBittiMi");
  fabrika.registerNodeType<LokalizasyonBekliyorMu>("LokalizasyonBekliyorMu");
  fabrika.registerNodeType<YonAraniyorMu>("YonAraniyorMu");
  fabrika.registerNodeType<RotadanSaptiMi>("RotadanSaptiMi");
  fabrika.registerNodeType<GirilmezPlanaGiriyorMu>("GirilmezPlanaGiriyorMu");
  fabrika.registerNodeType<YerelDurumMi>("YerelDurumMi");
  fabrika.registerNodeType<StatikEngelKapaliDurmaliMi>("StatikEngelKapaliDurmaliMi");
  fabrika.registerNodeType<TakildiMi>("TakildiMi");
  fabrika.registerNodeType<KurtarmaHakkiVarMi>("KurtarmaHakkiVarMi");
  fabrika.registerNodeType<ParkAlaniVarMi>("ParkAlaniVarMi");
  fabrika.registerNodeType<ParkBittiMi>("ParkBittiMi");
  fabrika.registerNodeType<ParkGirisineUlasildiMi>("ParkGirisineUlasildiMi");
  fabrika.registerNodeType<ParkZamanAsimiMi>("ParkZamanAsimiMi");

  // Eylemler
  fabrika.registerNodeType<RotaSur>("RotaSur");
  fabrika.registerNodeType<Dur>("Dur");
  fabrika.registerNodeType<TamDurBekle>("TamDurBekle");
  fabrika.registerNodeType<Bekle>("Bekle");
  fabrika.registerNodeType<SonucuKaydet>("SonucuKaydet");
  fabrika.registerNodeType<KacirilanGoreviKaydet>("KacirilanGoreviKaydet");
  fabrika.registerNodeType<HizSinirla>("HizSinirla");
  fabrika.registerNodeType<IsikHizSinirla>("IsikHizSinirla");
  fabrika.registerNodeType<DinamikEngelHizSinirla>("DinamikEngelHizSinirla");
  fabrika.registerNodeType<SiradakiGorev>("SiradakiGorev");
  fabrika.registerNodeType<ParkEt>("ParkEt");
  fabrika.registerNodeType<AcilDur>("AcilDur");
  fabrika.registerNodeType<YenidenPlanla>("YenidenPlanla");
  fabrika.registerNodeType<YasakBildir>("YasakBildir");
  fabrika.registerNodeType<TakilmaKurtar>("TakilmaKurtar");
  fabrika.registerNodeType<ParkYeriSec>("ParkYeriSec");
  fabrika.registerNodeType<ParkManevrasi>("ParkManevrasi");
}

}  // namespace mergen_davranis
