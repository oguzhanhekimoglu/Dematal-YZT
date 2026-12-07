# `mergen_davranis` — Demetal-YZT Robotaksi Davranış Ağacı

**Kutu:** Planlama + Karar (`BehaviorTree.CPP` **v4**, ROS 2 Humble).  
**Görev:** Algı, lokalizasyon (`/odometry/global` → yoksa `/odometry/local`) ve GEOJSON/`/goals` görev noktalarını 10 Hz'de değerlendirerek hangi davranışın çalışacağına karar verir; direksiyon **sürmez**, `/karar/komut` üzerinden ortak kontrol paketine (`mergen_kontrol` `yol_takip.py` / `ortak_kontrol.launch.py`) sürüş modu (`waypoint` | `hibrit` | `dur`) ve hedef hız gönderir (simülatör köprüsü yalnız `ortak` modunda `/arac/komut` adaptörüdür).

---

## Ağacın şekli (`agaclar/yarisma.xml`)

```text
? [ReactiveFallback] YarismaOncelikleri (her tick en ustten yeniden baslar)
├── [SubTree] 1. Guvenlik
│     └── ? [Fallback] GuvenlikSecimi
│           ├── → KonumGuvenligi:      !KonumGuvenilirMi          ──► AcilDur ("konum_guvenilmez")
│           ├── → YayaGuvenligi:       YayaVarMi                  ──► AcilDur ("yaya_algilandi", eski /algi/yaya)
│           ├── → DinamikEngelDur:     DinamikEngelDurmaliMi(f+3) ──► Dur     ("dinamik_engel")
│           ├── → StatikEngelKapali:   StatikEngelKapaliDurmaliMi ──► Dur     ("statik_engel_kapali")
│           ├── → EngelGuvenligi:      EngelYakinMi(6m / sakin3m) ──► Dur     ("engel_yakin", yerel koridor)
│           └── ◇ ForceFailure → DinamikEngelYavaslama: DinamikEngelVarMi ─► DinamikEngelHizSinirla
│
├── [SubTree] 2. TrafikIsigi
│     └── ? [Fallback] IsikSecimi
│           ├── → KirmiziIsik:  IsikDurmaliMi("kirmizi",2.5,5.0) ──► Dur ("kirmizi_isik")
│           ├── ◇ ForceFailure → KirmiziYavasla: IsikKirmiziMi   ──► IsikHizSinirla(2.5m)
│           ├── → SariIsik:     IsikDurmaliMi("sari",2.5,5.0)    ──► Dur ("sari_isik")
│           └── ◇ ForceFailure → SariYavasla: IsikSariMi(3.0)    ──► IsikHizSinirla(2.5m)
│
├── [SubTree] 3. Baslangic
│     └── ? [Fallback] BaslangicSecimi
│           ├── → BaslangicBekleme: LokalizasyonBekliyorMu ──► Dur ("baslangic_bekleme")
│           └── → YonAramaSurusu:   YonAraniyorMu          ──► RotaSur (2.0 m/s, "yon_arama")
│
├── [SubTree] 4. Takilma
│     └── → TakilmaYonetimi: TakildiMi(>4s, v_cmd>0.5, |v|<0.05) ─► ?[KurtarmaHakkiVarMi ─► TakilmaKurtar(-0.8m/s, 1.5m) | Dur("takildi")]
│
├── [SubTree] 5. Levhalar
│     └── ? [Fallback] LevhaSecimi
│           ├── ◇ ForceFailure → YasakBildir (<15 m, bir kez /planlama/yasak)
│           ├── ◇ ForceFailure → DurLevhasi: LevhaVarMi("dur",6m) ─► Dur ─► TamDurBekle ─► Bekle(3s)
│           ├── → Girilmez:    LevhaVarMi("girilmez", 6m) ─► GirilmezPlanaGiriyorMu ─► Dur ("girilmez_levhasi")
│           ├── ◇ ForceFailure → YayaGecidi: LevhaVarMi("yaya_gecidi",15m) ─► HizSinirla(1.8)
│           ├── ◇ ForceFailure → Hiz20:      LevhaVarMi("hiz_sinir_20",25m)─► HizSinirla(5.55)
│           ├── ◇ ForceFailure → Hiz30:      LevhaVarMi("hiz_sinir_30",25m)─► HizSinirla(8.33)
│           └── ◇ ForceFailure → DurakLevha: LevhaVarMi("durak",15m)      ─► HizSinirla(2.0)
│
├── [SubTree] 6. YenidenPlanlama
│     └── → RotadanSapmaYonetimi: RotadanSaptiMi(3.0 m, 1.5 s | >90°) ─► YenidenPlanla(5.0 s) ─► RotaSur(1.5 m/s)
│
└── [SubTree] 7. Gorev
      └── ? [Fallback] GorevSecimi
            ├── → ParkAsamasi: TumGorevlerBittiMi
            │     └── ? ParkAkisi
            │           ├── → HedefeVardiVeyaGectiMi("park_giris",1m) ──► ParkEt (yer tutucu)
            │           ├── → HedefeYakinMi("park_giris",3m) ──► RotaSur(1.0)
            │           ├── → HedefeYakinMi("park_giris",8m) ──► RotaSur(1.5)
            │           ├──   RotaSur(3.0)
            │           └──   ParkEt (park_giris yoksa dur)
            ├── → KacirilanGorevAtla: HedefKacirildiMi ─► KacirilanGoreviKaydet ─► SiradakiGorev (puan=0)
            ├── → DurakGorevi: HedefTuru("yolcu") ─► ?[HedefeVardiVeyaGectiMi, FrenMesafesindeMi] ─► Dur ─► TamDurBekle ─► Bekle(17s) ─► SonucuKaydet ─► SiradakiGorev
            ├── → GecisGorevi: HedefeVardiVeyaGectiMi("gecis",1m) ─► SiradakiGorev
            ├── → HedefSonYaklasim: HedefTuru("yolcu") ─► HedefeYakinMi("mevcut",3m) ──► RotaSur(1.0)
            ├── → HedefYaklasimi:   HedefeYakinMi("mevcut",8m) ──► RotaSur(1.8)
            ├── → StatikEngelSakinma: YerelDurumMi("sakiniyor") ──► RotaSur(2.0, "statik_engel_sakin")
            └──   RotaSur(3.0)
```

> `ForceFailure`, `HizSinirla` ve `DUR` beklemesi bittikten sonra `Levhalar` dalının `FAILURE` dönmesini sağlar; böylece `ReactiveFallback` aynı tick içinde `Gorev/RotaSur` dalına geçer. `Baslangic` dalı ise `Guvenlik` ve `TrafikIsigi` sonrasında ama `Levhalar`/`Gorev` öncesinde durur; böylece yön arama sırasında ışık/engel güvenliği korunurken görev/levha dalları datum kurulana kadar çalışmaz.

---

## Başlangıç aşaması (`Baslangic`)

### Neden var? (CARLA'daki kilitlenme hikâyesi)
Aracımızda manyetometre yoktur; mutlak yönü (`heading`) bulmak için `gps_heading.py` iki aşamalı çalışır:
1. Araç **başlangıçta dururken** `imu_bias.py` jiroskop sapmasını ölçer (CARLA'da `/clock` 20 Hz olduğu için 100 örnek **~5 s** sürer), `gps_ofset_kalibrasyon.py` **4 s** ve `gps_heading.py` duran GPS ortalamasını **~5 s** toplar (`CLAUDE.md`: start beklemesi ≥ 12 s).
2. Ardından araç **en az 1,0 m/s hızla 15 m düz** sürüldüğünde `gps_heading.py` GPS ve odometri gidiş yönlerini karşılaştırıp `navsat_transform`'a `/datum` gönderir.

Bu alt ağaç eklenmeden önce davranış ağacı 5,6 s'de doğrudan `RotaSur(3.0)` veriyordu: `imu_bias` henüz kalibre olmamıştı, `gps_heading` yalnızca 2 duran GPS örneği yakalayabildi ve 15 m düz sürüş tamamlanmadan GPS datumu kurulmadı. Datum kurulmayınca `navsat_transform` `/odometry/gps` yayınlamadı; `/odometry/global` GPS alamadığı için sürüklenip kovaryansı büyüdü ve **18,7 s'de `KonumGuvenilirMi` (`max_varyans_m2 = 4.0`) `FAILURE` → `AcilDur`** tetiklendi. Sonuç: **kilitlenme** — yön bulmak için hareket gerekiyor, fakat ağaç konum güvensiz diyerek hareketi yasaklıyordu.

### Aşamalar (`lok_asama`)
`DunyaDurumu` lokalizasyon aşamasını kara tahtaya (`lok_asama`) ve `/karar/durum` JSON'una yazar:

| Aşama | Koşul | Ağaç davranışı | Konum kaynağı (`konum_kaynak`) |
|---|---|---|---|
| `bekleme` | İlk konum mesajından itibaren araç dururken (`\|hız\| < 0.05 m/s`) biriken sim süresi `< baslangic_bekleme_s` (hareket edilirse sayaç sıfırlanmaz ama artmaz) | `LokalizasyonBekliyorMu` → `Dur("baslangic_bekleme")` (`0.0 m/s`) | `/odometry/local` |
| `yon_arama` | Bekleme bitti, `gps_kullan == true` ve `/odometry/gps` henüz gelmedi | `YonAraniyorMu` → `RotaSur(2.0 m/s, "yon_arama")` (`gps_heading` `min_speed=1.0 m/s` ve 15 m düz yol için) | `/odometry/local` (yerel EKF varyansı küçük kalır) |
| `hazir` | `/odometry/gps` ilk kez alındı (datum kuruldu) veya `gps_kullan == false` | `Baslangic` dalı `FAILURE` döner → normal `Levhalar` ve `Gorev` başlar | `/odometry/global` (taze değilse `/odometry/local`) |

### Parametreler
| Parametre | Varsayılan | Açıklama |
|---|---|---|
| `baslangic_bekleme_s` | `12.0` | İlk konum mesajından itibaren durarak geçmesi gereken süre (s). `imu_bias` + duran GPS ortalaması için `≥ 12 s` önerilir. |
| `gps_kullan` | `true` | `true`: bekleme sonrası `/odometry/gps` gelene kadar `yon_arama`; `false`: bekleme sonrası doğrudan `hazir` (yalnız yerel EKF). |

---

## Hedefe varış (`Gorev`)

### Neden değiştirildi? (06.12 CARLA testi hikâyesi)
06.12 tarihli CARLA testinde araç `gorev_1` durağına yaklaştı (`HedefeYakinMi(8.0 m)` ile `1.8 m/s` hızla), ancak RTK'sız GPS ve kapalı kalibrasyon nedeniyle konum tahmini ~1,5 m sapmalıydı. Ön ucun (`front_tip`) hedefe ölçülen en küçük mesafesi `1,65 m` oldu; `HedefeVardiMi(tolerans_m=1.0)` hiç `SUCCESS` dönmedi. Bunun sonucunda araç durağı geçip uzaklaşmaya başladığı hâlde `gorev_indeksi = 0`'da kaldı ve sonsuza kadar `gorev_1`'i hedefledi.

Bu olay iki ayrı tasarım eksikliğini ortaya çıkardı:
1. **±1 m penceresi kaçırılınca kilitlenme:** Konum hatası `> 1 m` olduğunda araç hedefi geçse bile bir sonraki göreve (`SiradakiGorev`) geçemiyordu.
2. **Geç verilen dur komutu:** `"Dur"` komutu ancak `±1 m` içine girilince veriliyordu; hâlbuki `v` hızıyla giden bir araç fren yaptığında fiziksel olarak fren mesafesi kadar ileri kayar.

### İki tamamlayıcı çözüm

#### 1. En yakın yaklaşma ve "hedef geçildi" izi (`HedefTakibi`)
`DunyaDurumu` (saf C++ `HedefTakibi` sınıfı aracılığıyla), aktif hedef (sıradaki görev noktası veya park aşamasında `park_giris`) için ön uçtan mesafeyi `d(t)` ve araç yönündeki işaretli ileri mesafeyi izler:
- `hedef_ileri_mesafe_m = (hedef - on_uc) · (cos(yaw), sin(yaw))`  (`+` hedef önde, `-` hedef arkada)
- `d(t)` ilk kez `yaklasma_m` (parametre, varsayılan `4.0 m`) içine girdiğinde izleme başlar ve görülen en küçük mesafe `d_min` (`hedef_en_yakin_m`) saklanır.
- İzleme başladıktan sonra araç uzaklaşmaya başlarsa (`d(t) > d_min + gecme_payi_m`, varsayılan `0.3 m`) **ve** hedef aracın arkasında kalmışsa (`hedef_ileri_mesafe_m < 0`), `hedef_gecildi = true` kilitlenir.
- `HedefeVardiVeyaGectiMi`: `(d <= tolerans_m) || hedef_gecildi` sağlanınca `SUCCESS` döner. Böylece araç durağın yanında ±1 m'ye giremese bile durağı kaçırmış sayılmaz, durup yolcu beklemesini yapar ve `SiradakiGorev` ile ilerler. Aynı mantık geçiş (`gecis`) ve park girişi (`park_giris`) dallarında da kilitlenmeyi önler.
- İz (`d_min`, `hedef_gecildi`) `gorev_indeksi` değiştiğinde (`SiradakiGorev` veya dış değişim) sıfırlanır. Durakta bekleme `ReactiveFallback` içinde kırmızı ışık vb. ile kesilip yeniden başlarsa `gorev_indeksi` henüz değişmediği için `hedef_gecildi == true` korunur; araç tekrar ilerlemeden beklemeyi tamamlar.

#### 2. Kinematik fren mesafesiyle erken duruş (`FrenMesafesindeMi`)
Liseden bildiğimiz sabit ivmeli duruş denklemi:

$$d_{\text{fren}} = \frac{v^2}{2a} + \text{pay}$$

- `v`: Aracın o anki hızı (`hiz_ms`, m/s)
- `a`: Tahminî fren ivmesi (`fren_ivme_ms2`, varsayılan `2.0 m/s²`, **TAHMİN** — CARLA'da ölçülecek)
- `pay`: Ek güvenlik payı (`pay_m`, varsayılan `0.0 m`)

> **06.12 tam rota dersi:** İlk CARLA testinde iki durakta da araç doğru noktanın ~1 m gerisinde durdu: (1) `ucuncutur.geojson` `local_x/y` ile `coordinates` arasında 0,8–1,8 m fark vardı (köprü `local_x`'e, ağaç `coordinates`'a bakıyordu — şartname yalnız `coordinates` verdiği için `rota.py` artık her zaman `coordinates` kullanır), (2) köprünün dinamik `on_uc` değeri (~1,79 m) yerine sabit `2.10` m kullanılması `+0,3 m` ekliyordu (`carla_bridge` artık `/demetal/arac_olculeri` yayınlıyor; CARLA'da `on_uc_ofset_m:="auto"`), (3) `fren_ivme=1.0, pay=0.3` + `HedefeVardiVeyaGectiMi`'nin `1.0 m` içinde hareketliyken tetiklenmesi aracı fazla erken durduruyordu. Son `3 m` içinde `1,0 m/s` ile yaklaşırken `d_fren = 1,0² / (2 · 2,0) = 0,25 m` olur ve `HedefeVardiVeyaGectiMi` yalnız durmuşken (`varis_hiz_esigi_ms="0.05"`) veya hedef geçildiğinde tetiklenir. `SonucuKaydet`, işaretli `ileri_mesafe_m` (`+` hedef önde/geride kaldı, `-` geçti) ve `tolerans_icinde = |ileri| <= 1.0` yazar.

---

### Görev türleri (`yolcu` / `gecis`) ve rota parametresi
Şartnamede `gorev_N` noktaları geçiş (`+30 p`, durmadan geç) veya yolcu alma/indirme (`+70 p`, 15–20 s dur) olabilir; bu yüzden her nokta otomatik durak sayılmaz:

| Parametre | Varsayılan | Açıklama |
|---|---|---|
| `uygulayici` | `"ortak"` | `"ortak"` (varsayılan): köprüye yalnız `"ortak"` modu (ilk + 1 Hz) ister, hız/dur kararını `/karar/komut` üzerinden `mergen_kontrol` (`ortak_kontrol.launch.py` + `geojson_goals.py`) yürütür; `"kopru"`: eski uyumluluk modu (`/demetal/surus_modu_istek` + `/demetal/surus_ayar`). |
| `gorev_turleri` | `""` | Nokta başına tür eşlemesi (ör. `"gorev_1:yolcu,gorev_2:gecis"`). Verilen noktada en yüksek önceliklidir. |
| `varsayilan_gorev_turu` | `"yolcu"` | `gorev_turleri` içinde olmayan ve ad/açıklama kuralına uymayan noktaların varsayılan türü (`yolcu` \| `gecis`). |
| `tum_gorevler_gecis` | `false` | `true` ise `datum` / `start` / `park*` dışındaki tüm noktaları (`yolcu*`, `durak*`, açıklama ve `gorev_turleri` dahil) `"gecis"` yapar (kokpit rota modu). |
| `rota_adi` | `""` (launch `auto`: CARLA'da `ucuncutur`) | Yalnız eski `uygulayici:="kopru"` modunda `/demetal/surus_modu_istek` konusuna `waypoint:<rota>` / `hibrit:<rota>` yazar; `ortak` mimaride planlamayı `mergen_planlama` (`geojson`) yapar. |

Tür belirleme sırası (`src/gorev_turu.cpp`): `datum` / `start` / `park_giris` / `park*` sabit kalır; diğer noktalar için (1) `tum_gorevler_gecis == true` ise `"gecis"`, (2) `gorev_turleri` eşleşmesi, (3) nokta adının `yolcu*` veya `durak*` ile başlaması (`yolcu`), (4) GEOJSON `description` alanında `"yolcu"` geçmesi (`yolcu`), (5) `varsayilan_gorev_turu`.

---

## Düğümler

### Koşullar (`src/dugumler/kosullar.cpp`)
| Düğüm | Portlar | Ne yapar | Şartname dayanağı |
|---|---|---|---|
| `HedefeVardiMi` | `hedef`, `tolerans_m` (1.0), `yanal_sinir_m` (1.75) | Ön ucun (`front_tip`) hedefe `\|ileri\| <= tolerans_m` VE `\|yanal\| <= yanal_sinir_m` içinde olup olmadığını ölçer | Görev/Yolcu noktaları `±1 m` ileri/geri (s.30) |
| `HedefeVardiVeyaGectiMi` | `hedef`, `tolerans_m` (1.0), `yanal_sinir_m` (1.75), `gecis_yanal_sinir_m` (5.0), `varis_hiz_esigi_ms` (-1.0) | Tolerans içinde varış (hız eşiği sağlanırsa) veya `\|yanal\| <= gecis_yanal_sinir_m` içinde `hedef_gecildi == true` ise `SUCCESS` döner | Görev/Yolcu/Park noktaları (s.28, s.30) |
| `HedefKacirildiMi` | — | Yandan geçilen (`\|yanal\| > gecis_yanal_sinir_m`) hedef `hedef_kacirildi == true` ise `SUCCESS` döner | Yanlış yerde durmayı önleme |
| `FrenMesafesindeMi` | `hedef`, `fren_ivme_ms2` (2.0), `pay_m` (0.0), `gecis_yanal_sinir_m` (5.0) | `\|yanal\| <= gecis_yanal_sinir_m` ve hedef öndeyken `hedef_ileri_mesafe_m <= v²/(2a) + pay_m` ise `SUCCESS` döner | Erken frenle `±1 m` duruş (`TAHMIN`) |
| `HedefTuru` | `tur` (`"yolcu"`) | Mevcut görevin türünün (`yolcu` / `gecis`; eski `durak` adı da `yolcu` ile eşlenir) beklenen türle eşleştiğini denetler | Yolcu durağı / geçiş ayrımı (s.30) |
| `HedefeYakinMi` | `hedef`, `mesafe_m` (8.0) | Ön ucun hedefe yaklaşma bölgesine girdiğini denetler | Kontrollü duruş hazırlığı (`TAHMIN`) |
| `LevhaVarMi` | `tur`, `mesafe_m`, `bekleme_sonrasi_yoksay_s`, `kilit_anahtari` | Algılanan levhanın türünü ve mesafesini denetler (`dur` kilidini tutar ve ayrı `son_dur_levhasi_bitis_s` anahtarıyla tekrar tetiklemeyi önler) | Trafik İşaretleri (s.20–22, s.30) |
| `IsikKirmiziMi` | — | Aktif ışık `"kirmizi"` ise `SUCCESS` | Işık Kuralları (s.27) |
| `IsikSariMi` | `max_fren_ivme_ms2` (3.0) | Işık `"sari"` iken ikilem bölgesi dışında (durma mesafesi yetiyorsa) `SUCCESS` | Sarı ışık ikilem bölgesi (s.27) |
| `IsikDurmaliMi` | `beklenen`, `hedef_mesafe_m` (2.5), `dur_pencere_m` (5.0), `max_fren_ivme_ms2` (3.0) | Durma çizgisine `0–5 m` kala (hedef `2.5 m`) veya fren mesafesi sınırında `SUCCESS` (mesafe yoksa hemen) | Kırmızıda `0–5 m` duruş `+60 p` (s.27) |
| `DinamikEngelVarMi` | — | Yolumuzda `yaya` veya `arac` sınıfı engel algılandıysa `SUCCESS` | Dinamik Engel (s.29) |
| `DinamikEngelDurmaliMi` | `fren_ivme_ms2` (2.0), `pay_m` (3.0) | Dinamik engel mesafesi `< v²/(2a) + 3.0 m` ise `SUCCESS` | Dinamik Engele Çarpmamak (s.29) |
| `EngelYakinMi` | `mesafe_m` (6.0), `sakinma_acil_mesafe_m` (3.0) | Aktif yerel yol koridorundaki (`\|yanal\| < araç yarı genişliği + 0.3`) statik engel mesafesi eşik altındaysa `SUCCESS` (`sakiniyor` iken `3.0 m`) | Statik Engel (s.23–24, s.29) |
| `YerelDurumMi` | `durum` (`"sakiniyor"`) | `/planlama/yerel_durum` `durum` alanı eşleşiyorsa `SUCCESS` | Statik engelden sakınma |
| `StatikEngelKapaliDurmaliMi` | `fren_ivme_ms2` (2.0), `pay_m` (1.5) | `yerel_durum == "kapali"` ve statik engel fren mesafesindeyse `SUCCESS` | İki tarafı kapalı yolda güvenli duruş |
| `TakildiMi` | `sure_s` (4.0), `hedef_hiz_esigi_ms` (0.5), `hiz_esigi_ms` (0.05) | Hedef hız `> 0.5 m/s` iken hız `< 0.05 m/s` `> 4 s` sürerse `takilma_sayisi` artırır ve `SUCCESS` döner | Takılma algılama (A4) |
| `KurtarmaHakkiVarMi` | — | İlk takılmada henüz geri vites kurtarması yapılmadıysa `SUCCESS` | 1 kez kurtarma, 2.'de bekle |
| `YayaVarMi` | — | Eski `/algi/yaya == true` geriye dönük uyum kontrolü | Dinamik Engel / Yaya (s.24, s.29) |
| `KonumGuvenilirMi` | `max_varyans_m2` (4.0), `max_yaw_varyans_rad2` (0.5) | Aktif konum kaynağının (`global`/`local`) taze ve kovaryansının makul olduğunu denetler (`yok`/bayat → `FAILURE`) | Genel Güvenlik + `±1 m` (s.9, s.30) |
| `TumGorevlerBittiMi` | — | Hedefler hazır ve `gorev_indeksi >= toplam_gorev` mi | Yarışma Turları akışı (s.33–34) |
| `LokalizasyonBekliyorMu` | — | `lok_asama == "bekleme"` ise `SUCCESS` | Başlangıç IMU bias / GPS ortalama beklemesi |
| `YonAraniyorMu` | — | `lok_asama == "yon_arama"` ise `SUCCESS` | GPS datum / yön arama sürüşü |
| `RotadanSaptiMi` | `esik_m` (3.0), `sure_s` (1.5), `ters_yon_deg` (90.0) | Yalnız `hazir` ve konum güvenilirken `/plan`'dan `>3.0 m` (`1.5 s`) sapma veya `>90°` ters yönde `SUCCESS` | Yanlış sokağa girme / dönüş kaçırmada otomatik yeniden planlama |
| `GirilmezPlanaGiriyorMu` | `bekleme_s` (0.5) | Mevcut `/plan` levha arkasındaki yola giriyorsa (yasak sonrası `0.5 s` yeni `/plan` beklenerek) `SUCCESS` | Rota zaten o yoldan geçmiyorsa gereksiz durmayı önleme |

### Eylemler (`src/dugumler/eylemler.cpp`)
| Düğüm | Portlar | Ne yapar | Şartname dayanağı |
|---|---|---|---|
| `RotaSur` | `hedef_hiz` (3.0), `neden` (`"rota_sur"`) | `surus_modu` (`waypoint`/`hibrit` — `mergen_kontrol` tarafından `rota`/`hibrit` olarak yürütülür), `min(hedef_hiz, hiz_siniri)` ve `neden` yazar | Görev sürüşü, yürüyüş hızı üstü (s.31) |
| `Dur` | `neden` | `mod="dur"`, `hedef_hiz=0.0` yazar | Işık, durak, levha duruşları |
| `TamDurBekle` | `hiz_esigi_ms` (0.05), `neden` | `StatefulActionNode`; `\|hiz_ms\| < hiz_esigi_ms` olana kadar `"dur"` komutuyla `RUNNING` bekler | Durak beklemesi öncesi tam duruş |
| `Bekle` | `sure_s`, `neden`, `bitis_anahtari`, `kilit_anahtari` | `StatefulActionNode`; kara tahtadaki sim saati (`zaman_s`) ile `sure_s` bekler (`RUNNING` → `SUCCESS`) ve bitişte isteğe bağlı zaman/kilit anahtarını günceller | Yolcu alma/indirme 15–20 s (s.30) |
| `SonucuKaydet` | `tolerans_m` (1.0), `yanal_sinir_m` (1.75) | Durunca `durus_mesafe_m`, `ileri_mesafe_m`, `yanal_mesafe_m`, `\|ileri\| <= 1.0 && \|yanal\| <= 1.75` ve puanı yazar | `±1 m` duruş ölçümü ve günlük |
| `KacirilanGoreviKaydet` | — | Yandan geçilen görevi `"kacirildi"` ve `puan=0` ile kaydeder | Yanlış durmayı engelleme |
| `HizSinirla` | `v` | Kara tahtadaki `hiz_siniri_ms` üst sınırını düşürür | Hız sınırı / yaya geçidi (s.20, s.24) |
| `IsikHizSinirla` | `hedef_mesafe_m` (2.5), `konfor_ivme_ms2` (1.5) | Işığın durma çizgisine `2.5 m` kala duracak `sqrt(2·a·d)` hız profili uygular | Kırmızı/sarı yumuşak fren (s.27) |
| `DinamikEngelHizSinirla` | `pay_m` (3.0), `konfor_ivme_ms2` (1.0) | Dinamik engel mesafesine göre çarpmayacak yaklaşım hızı sınırı uygular | Dinamik engel hız ayarı (s.29) |
| `SiradakiGorev` | — | `gorev_indeksi`'ni 1 ilerletir ve yaklaşma/geçme izini sıfırlar | Sıralı görev noktaları (s.33–34) |
| `ParkEt` | `tolerans_m` (1.0), `yaklasim_hizi` (1.5) | **Yer tutucu:** `park_giris`'e yavaş yaklaşır ve varınca durur | Park Bölgesi (s.28) |
| `AcilDur` | `neden` | `mod="dur"`, `hedef_hiz=0.0` ve `"acil: <neden>"` yazar | Genel Güvenlik / Engel (s.9, s.29) |
| `YenidenPlanla` | `bekleme_s` (5.0) | `/planlama/yeniden_planla` servisini asenkron çağırır (`5 s` cooldown); yeniden planlama sürerken `RotaSur(1.0)` ile yavaş sürüşe izin verir | Rotadan sapma / yeni rota |
| `YasakBildir` | `mesafe_m` (15.0), `tekrar_yaricap_m` (8.0) | `sola_donulmez`/`saga_donulmez`/`girilmez` `<15 m` iken aynı levha için bir kez `/planlama/yasak` yayınlar | Trafik İşaretleri (s.20–22) |
| `TakilmaKurtar` | `geri_hiz_ms` (-0.8), `geri_mesafe_m` (1.5), `max_sure_s` (6.0) | `StatefulActionNode`; `-0.8 m/s` geri vitesle `1.5 m` geri gider, ardından `/planlama/yeniden_planla` çağırır | Takılma kurtarma (A4) |

---

## Topic tablosu

### Dinlenen topic'ler (Girdi)
| Topic | Tip | Açıklama |
|---|---|---|
| `/odometry/global` | `nav_msgs/Odometry` | Birincil konum + kovaryans (`lok_asama == "hazir"` iken; taze değilse `/odometry/local`'a düşer) |
| `/odometry/local` | `nav_msgs/Odometry` | Başlangıçta (`bekleme` / `yon_arama`) birincil, `hazir`da yedek odometri |
| `/odometry/gps` | `nav_msgs/Odometry` | `navsat_transform` datum kurunca yayınlanır; ilk mesaj `lok_asama`'yı `hazir` yapar |
| `/goals` | `geometry_msgs/PoseArray` | `map` çerçevesinde hedefler (`transient_local`, `geojson` ile ad eşlenir) |
| `/plan` | `nav_msgs/Path` | `map` çerçevesinde aktif küresel rota (`transient_local`, sapma ve `girilmez` denetimi için) |
| `/plan_yerel` | `nav_msgs/Path` | `map` çerçevesinde yerel planlayıcı yolu (`transient_local`, güvenlik koridoru için; yoksa `/plan`) |
| `/planlama/yerel_durum` | `std_msgs/String` | Yerel planlayıcı JSON (`durum`, `taraf`, `kaydirma_m`, `engel_s_m`) |
| `/algi/isiklar` | `vision_msgs/Detection3DArray` | `base_link`, `header.stamp` zorunlu. `class_id`: `kirmizi \| sari \| yesil`, `score >= 0.5`, `pose`: durma çizgisi konumu (`algi_kaynagi:=gt` iken `/algi/gt/isiklar`) |
| `/algi/levhalar` | `vision_msgs/Detection3DArray` | `base_link`, `header.stamp` zorunlu. `class_id`: `dur \| yaya_gecidi \| hiz_sinir_20 \| hiz_sinir_30 \| park_yasak \| park \| durak \| girilmez \| sola_donulmez \| saga_donulmez` (`gt`: `/algi/gt/levhalar`) |
| `/algi/engeller` | `vision_msgs/Detection3DArray` | `base_link`, `header.stamp` zorunlu. `class_id`: `statik \| arac \| yaya \| bilinmeyen`, `bbox.size`, `pose` (`gt`: `/algi/gt/engeller`) |
| `/algi/levha` *(eski)* | `std_msgs/String` | Geriye dönük uyum yedek topic (`vision_msgs` öncelikli) |
| `/algi/levha_mesafe` *(eski)* | `std_msgs/Float32` | Levhaya uzaklık (m) |
| `/algi/isik` *(eski)* | `std_msgs/String` | `kirmizi \| sari \| yesil \| yok` |
| `/algi/engel_mesafe` *(eski)* | `std_msgs/Float32` | Önümüzdeki en yakın engel mesafesi (m, yoksa `inf`) |
| `/algi/yaya` *(eski)* | `std_msgs/Bool` | Yaya algılandı mı |
| `/demetal/surus_durum` | `std_msgs/String` | Köprü durumu (JSON: `hiz`, `mod`) |
| `/demetal/arac_olculeri` | `std_msgs/String` | Köprü araç ölçüleri (`transient_local` JSON: `on_uc_m`, `dingil_m`, `uzunluk_m`; `on_uc_ofset_m:="auto"` iken okunur) |

> Tüm algı girdileri `algi_zaman_asimi_s` (varsayılan `1.0` s) içinde yenilenmezse güvenli varsayılana (`"yok"` / `inf` / `false`) düşer.

### Yayınlanan topic'ler (Çıktı)
| Topic | Tip | Sıklık | İçerik |
|---|---|---|---|
| `/demetal/surus_modu_istek` | `std_msgs/String` | Değişince + 1 Hz | `'waypoint'` \| `'hibrit'` (veya `rota_adi` varsa `'<mod>:<rota>'`) \| `'dur'` |
| `/demetal/surus_ayar` | `std_msgs/String` | Değişince + 1 Hz | `{"hedef_hiz": v}` |
| `/karar/komut` | `std_msgs/String` | Değişince + 1 Hz | `{"mod": ..., "hedef_hiz": v, "neden": ...}` |
| `/karar/durum` | `std_msgs/String` | 10 Hz (her tick) | Etkin düğüm yolu (`etkin_dugum`), `neden`, eylem, `yeniden_plan_sayisi`, `son_yeniden_plan` ve kara tahta JSON özeti |
| `/planlama/yasak` | `std_msgs/String` | Olay anında (1 kez) | Dönüş/giriş yasağı JSON: `{"tur", "x", "y"}` |
| `/planlama/yeniden_planla` | `std_srvs/Trigger` (İstemci) | Sapmada (5 s cooldown) | Asenkron küresel yeniden planlama isteği |

---

## Kurulum ve sahte algıyla deneme

### 1. Derleme ve test (Ubuntu / ROS 2 Humble)
```bash
sudo apt install ros-humble-behaviortree-cpp ros-humble-vision-msgs
cd ~/Desktop/Dematal-YZT/mergen_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select mergen_davranis --symlink-install
colcon test --packages-select mergen_davranis
colcon test-result --verbose
```

### 2. CARLA ile çalıştırma ve `sahte_algi.py`
```bash
# Terminal 1: CARLA + adaptör köprü (control:=dur) + lokalizasyon + /goals + ortak kontrol
./carla/calistir.sh control:=dur lane:=false
ros2 launch mergen_localization carla_lokalizasyon.launch.py
ros2 run mergen_localization geojson_goals.py --ros-args -p geojson_file:=carla/ros2_ws/src/demetal_lane/rotalar/ucuncutur.geojson -p use_sim_time:=true
ros2 launch mergen_kontrol ortak_kontrol.launch.py sim:=carla geojson:=carla/ros2_ws/src/demetal_lane/rotalar/ucuncutur.geojson

# Terminal 2: Davranış ağacı (varsayılan uygulayici:=ortak)
source ~/Desktop/Dematal-YZT/mergen_ws/install/setup.bash
ros2 launch mergen_davranis davranis_agaci.launch.py sim:=carla geojson:=carla/ros2_ws/src/demetal_lane/rotalar/ucuncutur.geojson

# Terminal 3: Sahte algı (etkileşimli tuş menüsü; 5 Hz yayınlar + canlı /karar/durum gösterir)
ros2 run mergen_davranis sahte_algi.py --ros-args -p use_sim_time:=true

# veya tek komutla (vision_msgs/Detection3DArray yayinlar):
ros2 run mergen_davranis sahte_algi.py isik kirmizi 15.0 --ros-args -p use_sim_time:=true
ros2 run mergen_davranis sahte_algi.py levha dur 4.5 --ros-args -p use_sim_time:=true
ros2 run mergen_davranis sahte_algi.py engel 6.0 0.0 --tur arac --ros-args -p use_sim_time:=true
ros2 run mergen_davranis sahte_algi.py yaya true 4.5 --ros-args -p use_sim_time:=true

# CARLA ideal algi (/algi/gt/*) ile calistirma:
ros2 launch mergen_davranis davranis_agaci.launch.py sim:=carla algi_kaynagi:=gt

# Tek komutla tam yarisma yigini (lokalizasyon + planlama + kontrol + agac + H1 olcer + H2 rosbag2):
ros2 launch mergen_davranis yarisma.launch.py sim:=carla algi_kaynagi:=gt
ros2 launch mergen_davranis yarisma.launch.py --show-args
```

### 3. Kararı canlı izleme
```bash
ros2 topic echo /karar/durum
ros2 topic echo /karar/komut
```

---

## Groot2 ile canlı izleme

1. `davranis_agaci` düğümü varsayılan olarak `Groot2Publisher`'ı **port 1667** üzerinde açar (`groot:=true`).
2. Groot2 AppImage'ı başlatın:
   ```bash
   ./Groot2-*.AppImage
   ```
3. Üst mod seçicisinden **Monitor** sekmesine geçin, adres `localhost` ve port **`1667`** ile bağlanın.
4. İsterseniz **Editor** modunda `agaclar/yarisma.xml` dosyasını açıp alt ağaçları çevrimdışı da inceleyebilirsiniz.

---

## Bilinen sınırlar

- **Gerçek algı henüz yok:** Trafik ışığı, levha, engel ve yaya algısı şu an `/algi/*` (`vision_msgs/Detection3DArray`, `sahte_algi.py` veya kokpit paneli) ve CARLA testlerinde `ideal_algi:=true` ile `/algi/gt/*` (`algi_kaynagi:=gt`) topic'lerinden beslenir; algı ekibi `/algi/*` topic'lerine yayınladığında karar düğümü doğrudan çalışır.
- **`ParkEt` yer tutucudur:** Gerçek park alanı tespiti (boş göz seçimi, paralel/dik park manevrası, park yasağı levhası) henüz olmadığı için `ParkEt` yalnızca `park_giris` noktasına yavaş yaklaşıp durur.
- **Gazebo'da yürütme:** Gazebo'da (`cart_sim`) `mergen_kontrol/ortak_kontrol.launch.py sim:=gazebo` (`planlayici` + `yol_takip` + `gazebo_adaptor`) ile `/karar/komut` kararları `/arac/komut` → `/cart` olarak yürütülür.
- **Sim saati:** `use_sim_time:=true` iken `/clock` yayınlanmıyorsa düğüm `/clock` gelene kadar bekler (`Bekle` düğümü sim saatine bağlıdır).
