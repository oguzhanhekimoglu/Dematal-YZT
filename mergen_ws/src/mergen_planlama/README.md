# `mergen_planlama` — Simülatör Bağımsız Küresel Yol Planlama Paketi

**Kutu:** Planlama (Küresel rota planlama, ROS 2 Humble).  
**Amaç:** Küresel planlamayı (`planlayici.py`) CARLA API'sinden ve kontrol katmanından ayırarak çalışma anında CARLA'ya bağlanmadan, hem CARLA yol ağı grafında (`graf`) hem de haritasız/Gazebo ortamlarında (`duz`) EKF'nin `map` çerçevesinde `/plan` (`nav_msgs/Path`) üretmek.

---

## Neden CARLA'sız Çalışıyor?

- Eski yapıda `carla_bridge.py` başlarken veya mod değişirken CARLA sunucusundan `generate_waypoints()` çekip `rota.py` (`networkx` + `carla.Map`) ile `/plan` üretiyordu. Bu, planlamayı CARLA sunucusuna bağımlı yapıyordu ve `/plan` ile EKF'nin `map` çerçevesi birbirinden farklı kalabiliyordu.
- Yeni yapıda CARLA yol ağı **tek seferde** `araclar/carla_graf_aktar.py` ile düz JSON'a (`haritalar/gebze_yol_grafi.json`) aktarılır.
- Çalışma anında `planlayici.py` ne CARLA PythonAPI'ye ne de `networkx`'e ihtiyaç duyar; saf Python `heapq` Dijkstra (`graf_planlayici.py`) ile graf dosyasını veya düz çizgi birleştirmeyi (`duz_planlayici.py`) çalıştırır.

---

## Yol Grafını Dışa Aktarma (`carla_graf_aktar.py`)

CARLA sunucusu **açıkken** ve köprü (`carla_bridge`) **kapalıyken** bir kez çalıştırılır:

```bash
# Terminal 1: CARLA sunucusu (gebze haritası hazır olana kadar bekle)
~/.venvs/carla/bin/python carla/sim/sim_baslat.py

# Terminal 2: Yol grafını JSON'a aktar (< 10 MB düz JSON)
~/.venvs/carla/bin/python mergen_ws/src/mergen_planlama/araclar/carla_graf_aktar.py
```

İsteğe bağlı argümanlar: `--host`, `--port`, `--map gebze`, `--aralik 1.0`, `--xodr <gebze.xodr>`, `--cikti <dosya.json>`.

### Çıktı Biçimi (`gebze_yol_grafi.json`)

| Alan | Tip | Açıklama |
|---|---|---|
| `surum` | `int` | Biçim sürümü (`1`) |
| `harita` | `str` | CARLA harita adı (`gebze`) |
| `cerceve` | `str` | `"enu"` (CARLA sol-el `y, yaw` dışa aktarımda `x=Doğu, y=Kuzey, yaw=CCW deg` olarak çevrilir) |
| `aralik_m` | `float` | `generate_waypoints(aralik)` örnekleme aralığı (varsayılan `1.0` m) |
| `georeference` | `str` | `gebze.xodr` başlığındaki PROJ metni (`+proj=tmerc +lat_0=40.7903314 +lon_0=29.50896659 ...`) |
| `datum` | `object` | `{"lat": 40.7903314, "lon": 29.50896659}` |
| `topoloji` | `[[u, v], ...]` | `map.get_topology()` segment başlangıç-bitiş düğüm indeks çiftleri |
| `dugumler` | `list[dict]` | `id, x, y, yaw, road_id, section_id, lane_id, s, lane_change, is_junction, lane_width, sonraki` |

- `sonraki`: `w.next(aralik)` ile aynı şeritte/kavşakta ulaşılan komşu düğüm indeksleri.
- Eksik kısa kavşak uçları (`kopru_m = 2.0`, `kopru_yaw = 60°`) ve gerçek harita kopuklukları (`_atlamali`: `atlama_m = 15.0`, `atlama_yaw = 45°`) çalışma anında `GrafPlanlayici` tarafından graf düğümlerinin `x, y, yaw` ve `sonraki` bilgisiyle kurulur.

---

## Çerçeveler ve Koordinat Dönüşümü

```text
  GEOJSON [boylam, enlem] ──► ll_to_xy (tmerc/ENU) ──┐
  /odometry/global (map)  ──► map_to_ll -> ll_to_xy ─┼─► GrafPlanlayici.rota() (+uzatma_m)
  gebze_yol_grafi.json    ──► (x, y, yaw ENU) ───────┘         │
                                                               ▼
  /fromLL (tek seferde 3 nokta: datum, +100m D, +100m K) ─► MapDonusumu (ENU -> map) ─► /plan (map)
```

1. **Ters `tmerc` / ENU eşdeğeri (`geo_donusum.py`):** Harita ~150 m yarıçapında olduğu için `gebze.xodr` içindeki `tmerc` projeksiyonu WGS84 meridyen/dikey eğrilik yarıçapları `(M, N)` ile datum merkezli doğrusal ENU'ya (`mergen_localization/scripts/geo_utils.py` ile aynı formülasyon) milimetre düzeyinde eşdeğerdir ve gidiş-dönüş hatası `< 1e-7 m` (`< 1 cm`) düzeyindedir.
2. **`navsat_transform` `map` yönü ve `/fromLL` kalibrasyonu:** `dual_ekf.yaml` içinde `yaw_offset: 0.0` tanımlı olsa bile `gps_heading.py` (`mode:=datum`) `/datum` servisine aracın başlangıç ENU yönünü (`theta0`: Gazebo'da `~180°`, CARLA'da `~-139°`) gönderir. Bu nedenle `navsat_transform`'un `map` `+x` ekseni Doğu ile değil, aracın başlangıç yönü `theta0` ile hizalıdır (`map != ENU`). `planlayici.py` her nokta için ayrı servis çağrısı yapmak yerine datum kurulunca (`/odometry/gps` gelince) yalnızca **3 kez** `/fromLL` çağırarak (`datum`, `+100 m Doğu`, `+100 m Kuzey`) 2B `MapDonusumu` matrisini kalibre eder; böylece `theta0` dönüşü, UTM meridyen yakınsaması ve ölçek tek seferde kapsanır.
3. **`on_uc_ofset_m` yok, `uzatma_m = 3.0` var:** `/plan` noktaları aracın ön ucunu değil yolun izini temsil eder; ön uç ölçümünü davranış ağacı (`mergen_davranis`) yapar. Kontrol katmanı hedefe varılmadan erken durmasın diye plan son hedefin `uzatma_m` (varsayılan `3.0 m`) ötesine uzatılır; durma kararını davranış ağacı verir.

---

## Düğüm Arayüzü (`planlayici.py`)

### Parametreler
| Parametre | Varsayılan | Açıklama |
|---|---|---|
| `geojson` | `""` | GEOJSON görev dosyası (`[boylam, enlem]`; `datum`/`start` hariç tutulur) |
| `harita_grafi` | `""` | Yol grafı JSON yolu; `""` ise `duz` mod (0,5 m aralıklı düz çizgi) |
| `uzatma_m` | `3.0` | Planı son hedefin ötesine uzatma mesafesi (m) |
| `aralik_m` | `0.5` | `duz` mod sıklaştırma ve düz kuyruk uzatma adımı (m) |
| `konum_topic` | `"/odometry/global"` | Aracın `map` çerçevesindeki güncel konumu |

### Topic ve Servisler
| Ad | Tip | Yön | Açıklama |
|---|---|---|---|
| `/odometry/gps` | `nav_msgs/Odometry` | Girdi | Datum hazır sinyali (gelene kadar bekler ve loglar) |
| `/odometry/global` | `nav_msgs/Odometry` | Girdi | Başlangıç konumu ve yeniden plan başlangıcı |
| `/karar/durum` | `std_msgs/String` | Girdi | `gorev_indeksi` yalnız yeniden planlama istendiğinde kullanılır |
| `/planlama/yasak` | `std_msgs/String` | Girdi | JSON (`{"tur": "sola_donulmez"\|"saga_donulmez"\|"girilmez", "x", "y"}`); yasak ekler ve yeniden planlar |
| `/fromLL` | `robot_localization/srv/FromLL` | İstemci | Tek seferlik 3 nokta ENU→`map` kalibrasyonu |
| `/plan` | `nav_msgs/Path` (`transient_local`) | Çıktı | `map` çerçevesinde küresel rota |
| `/planlama/durum` | `std_msgs/String` (`transient_local`) | Çıktı | JSON: `kaynak` (`graf`\|`duz`), `uzunluk`, `hedef_sayisi`, `yasak_sayisi`, `uyarilar` |
| `/planlama/yeniden_planla` | `std_srvs/Trigger` | Servis | Aracın o anki konumundan ve yönünden kalan hedeflere yeniden plan üretir |

### Yeniden Planlama (`oturt`) ve Dönüş/Giriş Yasakları (`/planlama/yasak`)
- **Yöne duyarlı oturtma (`oturt`):** Yeniden planlamada araç rotadan 10–20 m sapmış veya iki yönlü yolda ters şeride yakın olabilir. Bu yüzden `oturt()` aracın yönüyle `< 45°` uyumlu düğümleri `4 m → 8 m → 15 m` artan yarıçaplarda arar; ters şeritteki düğüme oturmaz, yalnızca 15 m içinde yön uyumlu düğüm yoksa son çare olarak `argmin` seçip uyarı verir.
- **Yasak kenarlar (`/planlama/yasak`):** `sola_donulmez` / `saga_donulmez` levhasında levhanın önündeki ilk kavşakta giriş–çıkış yön farkı işaretine göre (`+` sol, `-` sağ REP-103; kıvrımlı kavşak kollarında dal boyunca takip ile) dönen kenarlar, `girilmez` levhasında ise levhanın arkasındaki yol parçasına giren kenarlar koşu boyunca kalıcı olarak yasaklanır ve hemen yeniden planlanır. Düz planlayıcıda (graf yok) yasak yalnız loglanır.

---

## Yerel Planlayıcı (`yerel_planlayici.py` — Rota Kaydırma)

### Neden DWA yerine "Rota Kaydırma" (C1)?
- Yarışma parkurundaki statik engeller (dubalar, bariyerler, park etmiş araçlar) sabit konumludur; hareketli engeller için davranış ağacı zaten dur/yavaşla kuralını uygular.
- DWA (Dynamic Window Approach) yerel hız-açı uzayında örnekleme yaparak dar şeritlerde öngörülmesi güç salınımlara yol açabilir ve çok erken manevra başlatabilir (şartname: *"sakınma manevrasına çok erken başlanması durumunda sakınma yapılmadı olarak kabul edilebilir"*).
- **Rota kaydırma** küresel `/plan` omurgasını koruyarak yalnızca engelin `[s0, s1]` aralığında deterministik, yumuşak kosinüs profilli yanal ofset üretir: Pure Pursuit ile doğrudan uyumludur, ayar parametresi azdır ve giriş mesafesini `L_g = clamp(1.5 · v · 3 s, 6, 10) m` aralığında kontrol altında tutar.

### Çalışma ve Arayüz
- **Girdiler:** `/plan` (`nav_msgs/Path`), `/odometry/global`, `/algi/engeller` (`vision_msgs/Detection3DArray`, `base_link` → `map`; `|v| < 0.3 m/s` olan araçlar ve `statik`/`bilinmeyen` sınıfları statik sayılır), `/demetal/arac_olculeri`.
- **Çıktılar (10 Hz):** `/plan_yerel` (`nav_msgs/Path`, `transient_local`: engel yoksa `/plan` kopyası), `/planlama/yerel_durum` (JSON: `durum`: `serbest|sakiniyor|kapali`, `taraf`: `yok|sol|sag`, `kaydirma_m`, `engel_s_m`).
- **Geometri:** Yanal kaydırma `d = engel_yarı_genişliği + araç_yarı_genişliği (1.22/2) + 0.6 m`; tam kaydırma `[s0 - 1, s1 + araç_uzunluğu + 1]`, çıkış `L_c = 8 m`. Önce **SOL**, başka engelle çakışırsa **SAĞ** (araç ayak izi dikdörtgeni ile tüm engellere karşı SAT çarpışma kontrolü); ikisi de doluysa `durum="kapali"`.
- **Hafıza ve Histerezis:** Engeller `map` çerçevesinde `2.0 s` hafızada tutulur (1–2 kare algı düşüşünde yol titremez); konum `> 0.5 m` değişmedikçe yol yeniden hesaplanmaz.

---

## Park Alanı Tanımı ve Park Planlaması (D1–D3)

### Şartname Park Kuralı (2026 Şartnamesi, s. 28)
Araç, GEOJSON'daki `park_giris` noktası üzerindeki şeritten geçtiğinde **+20 puan** alır ve bu noktaya eriştikten sonra en fazla **3 dakika** içinde kurallara uygun park etmek zorundadır (3 dakika aşılırsa park görevi geçersiz sayılır). En az 3 araç kapasiteli park alanında bazı yerlerde önceden konumlandırılmış araçlar, engeller veya park yasağı tabelaları bulunabilir; üzerinde park yasak tabelası veya herhangi bir engel/obje bulunan yere park etmek **uygun olmayan yere park (−20 puan)** sayılır. Doğru park etmiş aracın tekerlekleri park yerini sınırlayan şerit çizgilerine dokunmaz veya taşmaz (**+80 puan**); sağ veya sol iki tekerleğin şerit dışında kalması **eksik park (+20 puan)** kabul edilir.

### Gebze Haritası ve Gerçek Yarışmada Park Alanı Tanımı
- **Simülasyon (`gebze_park_alani.json`):** `gebze.xodr` yol ağında yerleşik park cebi bulunmadığından `araclar/park_alani_uret.py`, `gebze_yol_grafi.json` üzerindeki `park_giris` noktasının ilerisindeki sürüş şeridi yönü ve `lane_width` (`3.0 m`) değerlerinden şeridin sağ yarısı + banketi kapsayacak şekilde art arda 3 paralel park yeri (`2.4 m x 6.5 m`, 2. yer `park_yasak`) ENU koordinatlarıyla `haritalar/gebze_park_alani.json` dosyasına üretir. `planlayici.py` bu yerleri `/fromLL` tabanlı `MapDonusumu` ile `map` çerçevesine çevirip `/planlama/park_alani` konusunda yayınlar; `/planlama/park_plani` (topic/servis) istendiğinde smoothstep yanal kaydırma + hizalanma yolunu (`arka aks yerin içinde, ön uç ön kenara 0.4 m pay`) yerel planlayıcının ayak izi SAT çarpışma kontrolünden geçirerek `/plan` üzerine yazar.
- **Gerçek Yarışma Alanında Tanımlama:** Yarışma günü jüri tarafından paylaşılan park alanı köşe/merkez koordinatları (veya şerit çizgilerinin RTK/total station/şerit metre ile sahada `park_giris` referansına göre ölçülen ENU ofsetleri) doğrudan aynı JSON şemasına (`cerceve: "enu"`, `datum`, `yerler`: `merkez`, `yaw_deg`, `genislik_m`, `uzunluk_m`, `koseler`, `levha`) girilir. Levha ve doluluk bilgileri sabit ön-tanımlı yazılmak yerine çalışma anında kamera/algı katmanından (`/algi/levhalar`, `/algi/engeller`) canlı güncellenir; şerit çizgisi algısı eklendiğinde dikdörtgen sınırları kamera tespitiyle ince hizalanabilir.

---

## Derleme ve Test

```bash
cd ~/Desktop/Dematal-YZT/mergen_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select mergen_planlama mergen_kontrol mergen_davranis
python3 -m pytest src/mergen_planlama/test
```
