# Davranış ağacı (Behavior Tree)

| Soru | Cevap |
|---|---|
| Kutu | **Planlama + karar** (takımda "karar" deniyor) |
| Girdi → Çıktı | algı (levha, ışık, engel, şerit) + konum + hız → hangi davranış çalışsın (normal sür / dur / engelden kaç / durağa yanaş…) |
| Alternatifine göre | Sonlu durum makinesine (FSM) göre modüler, öncelikleri açık ve okunması kolay. Biraz daha fazla kavram öğrenmek gerekiyor; çok basit senaryoda FSM yeter. |

Makine öğrenmesi yok: elle yazılmış kurallar, ağaç şeklinde düzenlenmiş.

## Neden gerekli? FSM'nin sorunu

Durum makinesi: "SÜR", "DUR", "YANAŞ", "BEKLE" durumları ve aralarındaki oklar ("kırmızı ışık → DUR").
3 durum varken güzel. 15 durum olunca her durumdan "acil durum"a, "engel"e, "ışık"a oklar çizmek gerekir. Oklar spagettiye döner; birini unutmak bir kazadır.

Davranış ağacı bunu **öncelik sırasıyla** çözer: "Her döngüde en önemliden başla, ilk uygulanabilir davranışı çalıştır."

## Çalışma şekli: tick

Ağaç saniyede birkaç kez (takımda 10 Hz) **kökten** başlayarak taranır. Buna **tick** denir.
Her düğüm üç cevaptan birini döndürür:

| Cevap | Anlamı |
|---|---|
| **SUCCESS** | işim bitti / koşul doğru |
| **FAILURE** | yapamadım / koşul yanlış |
| **RUNNING** | devam ediyorum (ör. "durağa yanaşıyorum", birkaç saniye sürer) |

RUNNING önemli: bir davranış saniyelerce sürebilir ve ağaç her tick'te onu kesip kesmeyeceğine yeniden karar verir.

## Düğüm tipleri

| Tip | Sembol | Davranışı | Günlük dil |
|---|---|---|---|
| **Fallback / Selector** | `?` | çocukları sırayla dener, **ilk başarılıda** durur | "bunu dene, olmazsa şunu" |
| **Sequence** | `→` | çocukları sırayla çalıştırır, **ilk başarısızda** durur | "önce bu, sonra şu, sonra o" |
| **Condition** (yaprak) | ⬭ | sadece kontrol eder: SUCCESS / FAILURE | "kırmızı ışık var mı?" |
| **Action** (yaprak) | ▭ | bir iş yapar: genelde RUNNING, sonra SUCCESS | "dur", "Pure Pursuit ile sür" |
| **Decorator** | ◇ | tek çocuğun sonucunu değiştirir | "3 kez dene", "en fazla 30 s", "tersini al" |

**Blackboard (ortak tahta):** algıdan gelen levha, radar mesafesi, aracın hızı ve konumu buraya yazılır. Bütün düğümler buradan okur.

## Takımın ağacı (KTR 7.3.1 öncelik tablosundan)

```
? Kök (Fallback: ilk uygulanabilir davranış)
├── → Öncelik 1: Fail-safe
│     ├── ⬭ watchdog / acil durum var mı?
│     └── ▭ acil fren
├── → Öncelik 2: Trafik kuralı
│     ├── ⬭ kırmızı ışık veya DUR levhası (güven > 0,85, radarla doğrulanmış)?
│     └── ▭ rampa ile dur (hedef hız 0)
├── → Öncelik 3: Engelden kaçın
│     ├── ⬭ yolda engel var mı (radar / costmap)?
│     └── ▭ DWA manevrası
├── → Öncelik 4: Görev (ör. durak)
│     ├── ⬭ durak levhası görüldü mü?
│     └── → yanaşma sırası
│           ├── ▭ yaklaş (hız profili + Pure Pursuit)
│           ├── ▭ hassas duruş (PID, < 10 cm)
│           ├── ▭ 30 s bekle
│           └── ▭ çevreyi kontrol et, kalk
└── ▭ Öncelik 5: Normal sürüş (şeritte kal, Pure Pursuit)
```

## Bir tick'i adım adım yürütelim

**Durum:** araç normal sürüyor; ileride kırmızı ışık var.

1. Kök (Fallback) Öncelik 1'i dener. "Acil durum var mı?" → FAILURE. Sequence FAILURE döner, Fallback sıradakine geçer.
2. Öncelik 2: "Kırmızı ışık?" → SUCCESS. Sıradaki "rampa ile dur" → RUNNING. Sequence RUNNING döner; Fallback burada durur. Öncelik 3–5 **bu tick'te hiç çalışmaz**.
3. Sonraki tick'ler aynı yolu izler, araç yavaşlar.
4. Işık yeşile döner: "Kırmızı ışık?" → FAILURE. Fallback aşağı iner ve Öncelik 5 (normal sürüş) yeniden çalışmaya başlar.

**Asıl güç:** araç durağa yanaşırken (Öncelik 4, RUNNING) aniden bir yaya çıkarsa, bir sonraki tick'te Öncelik 3 SUCCESS verir ve yanaşma kesilir. Bunun için ayrıca bir ok çizmek gerekmez; öncelik sırası yeterli.
(Ufak ayrıntı: kütüphanelerde "her tick'te baştan kontrol et" davranışı için `ReactiveSequence` / `ReactiveFallback` düğümleri var. Normal Sequence RUNNING olan çocuktan devam eder.)

## Projede ve lokalizasyonla bağı

- KTR: `behaviortree_cpp_v3`, **ROS Noetic** üzerinde. ROS 2 Humble'da kütüphanenin v4 sürümü var; Nav2 (ROS 2'nin navigasyon yığını) de davranış ağacıyla çalışır. Bu konu ROS 2 dağıtım seçimi görevine bağlanıyor.
- Bu repoda henüz davranış ağacı kodu yok.
- Koşul düğümlerinin bir kısmı **konuma** bakar: "durağa 5 m kaldı mı?", "GEOJSON hedefine vardım mı?", "park alanındayım". Konum hatası ±1 m toleransı aşarsa ağaç yanlış anda yanlış davranışı seçer. Lokalizasyon ağacın da girdisi.
