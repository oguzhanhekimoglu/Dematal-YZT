# Demetal-YZT Kokpit (CARLA + Gazebo)

```bash
./kokpit.sh
```
*(Hangi klasörden çağrılırsa çalışır; `carla/ros2_ws` veya `mergen_ws` derlenmemişse uyarı verip açılır.)*

Aydınlık tema, solda sayfalar. Arkadaşın panelindeki her özellik burada (eşleme tablosu aşağıda); hiç bilmeyen biri
CARLA'da "Başlarken → Hepsini sırayla aç → Sürüş → Rota + Şerit" ile, Gazebo'da "Başlarken → Gazebo → Gazebo simülatörü → Sürüş → Klavye" ile aracı yürütebilir. Her öğenin yanında **i** düğmesi ne olduğunu anlatır; **Yardım** sayfası kullanım, sözlük ve sorun çözme.

| Sayfa | İçerik |
|---|---|
| **Başlarken** | En üstte **Hangi simülatör?** (**CARLA** varsayılan / **Gazebo**; çalışan sim varken kilitli). CARLA: 1 Simülatör (hava, grafik kalitesi, ekransız, gelişmiş: adres/port) · 2 Araç (Demetal / Bee1 görselli seçim, başlangıç, sensör takımı, RViz'i de aç) · 3 Sür · **Hepsini sırayla aç**. Gazebo: 1 Simülatör ve araç (`cart_sim.launch.py`: `senaryo2.world` / `flat.world` [`x=0 y=0 z=0.3 yaw=0`], `gui`, `rviz`, **TF'i lokalizasyon yayınlasın** [`publish_gt_tf:=false publish_map_tf:=false`], RViz aç düğmesi) · 2 Sür. Sağda "Ne çalışıyor?" |
| **Sürüş** | Kim sürüyor: **Dur · Klavye · Oyun kumandası · Rota takibi · Şerit takibi · Rota + Şerit · Harici** (araç giderken değişir), ayrıca **Karar (Davranış ağacı)** kartı, **Görevler** listesi (seçili rotadaki `start`, `gorev_N` Geçiş/Yolcu seçimi, `park_giris`), **Groot2** (port 1667) ve açılır **Sahte algı** test paneli. **Rota takibi** ve **Davranış ağacı** (`uygulayici:=ortak`) artık **her iki simülatörde** de `Planlama + kontrol` (`ortak_kontrol.launch.py`: `planlayici` + `yol_takip` → `/arac/komut`) üzerinden aynı yoldan çalışır (`Lokalizasyon /odometry/global` gerektirir). Gazebo'da ayrıca **Dur**, **Klavye** (`/cart`), **Harici** ve **Test sürüşü (`drive_pattern`)** aktiftir; yalnız **Oyun kumandası** ve **Şerit algısı** (`Şerit` / `Rota + Şerit` — osm CARLA haritası, YOLO CARLA görüntüsüyle eğitildi) CARLA'ya özeldir. `/kontrol/durum` üzerinden `kaynak`, `kalan_m`, `hedef_hiz` gösterilir |
| **Konum ve VSLAM** | RTAB-Map (yeni harita / kayıtlı haritada konum bul), RTAB-Map penceresi, EKF, anlık hata (VSLAM, EKF), VSLAM kamerası + kuşbakışı. Gazebo modunda **Visual SLAM (RTAB-Map)** (`gazebo_vslam.launch.py`: `stereo_info_fix.py` ile `/zed2/fix/*`, yalnız `senaryo2.world`'de anlamlı; `flat.world`'de doku uyarısı) ve **Lokalizasyon (EKF)** (`gazebo_lokalizasyon.launch.py`: GPS, gerçekçi sensör, GPS durumu `NORTK`/`FIX`/`NONE`, seed, start kalibrasyonu), kuşbakışında `/base_pose_ground_truth` + VSLAM + `/odometry/local` + `/odometry/global` ve canlı hata aktiftir |
| **Senaryo** | Arkadaşın harita düzenleyicisi: başlangıç noktası (şeride oturur), engeller (tür listesi + arama, şerit yönüne çevir, sürükle, Q/E döndür, sil), ad/açıklama, Yeni/Aç/Kaydet/Farklı kaydet, kayıtlılar, simülatöre uygula / engelleri kaldır, canlı araç. Dosyalar `carla/senaryolar/*.json` (iki panel ortak). Gazebo modunda yalnız CARLA (CARLA spawn/engel/hava API'sine bağlı) |
| **Kayıtlar** | rosbag (sensör, arşive) + **CARLA kaydedici** (başlat/durdur, liste, oynat), klasörü aç. Gazebo modunda rosbag (`~/Desktop/Dematal-YZT-arsiv/gazebo/kayit_<zaman>/`, isteğe bağlı ZED stereo) aktiftir; CARLA kaydedici yalnız CARLA (`.log`) |
| **Sistem** | Bütün parçalar + her birinin günlüğü, **gömülü RViz** (CARLA `demetal.rviz`, Gazebo `cart.rviz`), Bee1 ekleri (LiDAR engel, CAN: Humble'a uyarlanmadı, açılamaz ve nedenini söyler), kokpit günlüğü |

Ekranlar (ön kamera, VSLAM, kuşbakışı) **⧉ Ayrı pencere** ile ikinci monitöre alınır, kapatınca geri gelir.
Ayarlar `~/.config/demetal_kokpit.json`'da kalır (son senaryo dahil).

## Sürüş modları ve ortak mimari (CARLA + Gazebo)
```text
  [Kokpit / Davranış ağacı]
     ├──► /kontrol/kaynak ('rota' | 'serit' | 'hibrit') ──┐
     ├──► /kontrol/ayar   ({hedef_hiz, serit_agirlik})  ───┼─► mergen_kontrol/yol_takip ─► /arac/komut
     └──► /karar/komut    ({mod, hedef_hiz, neden})     ───┘        │
  [/plan (mergen_planlama)] ────────────────────────────────────────┤
  [/serit/durum (lane_follow, yalnız CARLA)] ───────────────────────┘
                                                                    ├──► CARLA: carla_bridge (mod='ortak')
                                                                    └──► Gazebo: gazebo_adaptor (/cart)
```
- **Rota / Şerit / Rota + Şerit:** Kokpit çalışmıyorsa `Planlama + kontrol` (`ros2 launch mergen_kontrol ortak_kontrol.launch.py sim:=<carla|gazebo> ...`) modülünü başlatır, `/kontrol/kaynak` yayınlar ve CARLA köprüsünü `ortak` moduna alır (Gazebo'da `gazebo_adaptor` launch içinde açılır). Pure Pursuit `/odometry/global` kullandığından, **Davranış ağacı** kapalıysa kokpit **Lokalizasyon (EKF)**'i (kapalıysa) ve **Davranış ağacı**'nı **"rota modu"** ile (`gorev_turleri:='' varsayilan_gorev_turu:=gecis tum_gorevler_gecis:=true`) otomatik açar: ağaç başlangıcı yönetir (12 s bekleme → GPS yönü için düz sürüş → datum), görev noktalarında durmadan geçer. Kullanıcı **Görevler** listesinde tür seçip **Davranış ağacı**'nı kendisi açtıysa kokpit ağaca dokunmaz.
- **Lokalizasyon gereksinimi:** Pure Pursuit her iki simde de `/odometry/global` kullanır (gerçek araçla aynı). Çalışmıyorsa Sürüş kartı bunu söyler ve **"Lokalizasyonu aç"** düğmesini gösterir (Rota/Şerit/Rota + Şerit seçilince otomatik açılır).
- **Şerit ve Rota + Şerit:** `lane_follow` `/serit/durum` (`{aci_rad, guven, kaynak}`) yayınlar. Gazebo'da gri/kapalıdır (*şerit algısı yalnız CARLA'da: osm CARLA haritası, YOLO CARLA görüntüsüyle eğitildi*).
- **Dur / Klavye / Kumanda:** CARLA'da köprü modları (`dur`, `klavye`, `kumanda`); Gazebo'da `Dur`/`Klavye` `/cart` üzerinden sürer (`Kumanda` yalnız CARLA).
- **Harici:** Kokpit `Planlama + kontrol` modülünü kapatır; CARLA köprüsü `ortak` modda dış düğümün `/arac/komut`'unu bekler, Gazebo `Harici` modunda `/cart`'a basmaz.
- Canlı ayar `/kontrol/ayar` (`{hedef_hiz, serit_agirlik}`) doğrudan `yol_takip`'e gider (köprüye değil). Durum `/kontrol/durum` (`kaynak`, `kalan_m`, `hedef_hiz`) ve `/demetal/surus_durum` üzerinden okunur.

## Davranış ağacı (Karar)
`mergen_davranis` (`davranis_agaci.launch.py`, varsayılan `uygulayici:=ortak`) ve `mergen_localization/geojson_goals.py` birlikte açılır. Ağaç direksiyon çevirmez; konum, `/goals` görev noktaları ve `/algi/*` konularına göre `/karar/komut` üzerinden `yol_takip`'e hız ve dur kararı gönderir. `Planlama + kontrol` kapalıysa kokpit ağacı açarken onu da otomatik başlatır.
- **Bağımlılık:** CARLA'da **Araç (köprü)** + **Lokalizasyon (EKF)**; Gazebo'da **Gazebo simülatörü** + **Lokalizasyon (EKF)**.
- **Rota ve Görevler listesi:** CARLA'da seçili rota (`carla/ros2_ws/src/demetal_lane/rotalar/<rota>.geojson`) **Görevler** kartında sırayla gösterilir (`start`, `gorev_N...`, `park_giris`); her `gorev_N` için **Yolcu (dur 15-20 s)** veya **Geçiş** açılır kutudan seçilir. Seçim `~/.config/demetal_kokpit.json` içinde rota başına saklanır; **Davranış ağacı** başlarken `rota_adi:=<rota>` ve `gorev_turleri:=...` olarak geçirilir (Gazebo'da `geojson:=auto`, `rota_adi:=`). Ağaç çalışırken rota veya görev türü değişirse kokpit yeniden başlatma uyarısı gösterir (otomatik yeniden başlatmaz).
- **Sürüş modu yönetimi:** Ağaç açıkken her iki simde de Sürüş modu kartı **"Davranış ağacı sürüyor"** (veya otomatik açıldıysa **"Rota modu: davranış ağacı başlangıcı yönetir (12 s bekleme, GPS yönü için düz sürüş), görev noktalarında durmaz."**) bilgisini gösterir (kararlar `/karar/komut` üzerinden `yol_takip`'e gider). Kullanıcı elle Dur/Klavye/Kumanda/Harici seçerse kokpit uyarır ve ağacı durdurmayı önerir. Ağaç kullanıcı tarafından kapatılırsa ve `Planlama + kontrol` çalışıyorsa kokpit tutarlılık için `Planlama + kontrol`'ü kapatıp sürüş modunu **Dur**'a alır ve günlüğe yazar.
- **Karar kartı ve öncelik renkleri:** `/karar/durum` üzerinden etkin dal yolu (`Güvenlik` kırmızı · `Işık` turuncu · `Levha` sarı · `Görev` yeşil; 2 s veri gelmezse gri), ağaç durumu, son komut (`mod`, `hedef_hiz`, `neden`), görev indeksi/toplam, sıradaki hedefe mesafe, konum kaynağı (`global`/`local`) ve algı özetleri gösterilir.
- **Sahte algı (test):** Sürüş sayfasındaki açılır **Sahte algı** paneli doğrudan kokpit ROS düğümünden `/algi/*` konularını **5 Hz** tekrar yayınlar (ağacın algı zaman aşımı 1 s). Gerçek algı yoktur; yalnızca test içindir.
- **Groot2:** Ağaç port **1667**'de `Groot2Publisher` açar. Karttan `~/Applications/Groot2*.AppImage` seçilip **Groot2'yi aç** ile Monitor → `localhost:1667` bağlanılabilir (kurulu değilse `https://www.behaviortree.dev/groot`).

### CARLA'da deneme adımları
1. **Başlarken** → **Hepsini sırayla aç** (simülatör + senaryo + köprü hazır olsun).
2. **Konum ve VSLAM** → araç **Dur** modundayken **Lokalizasyon (EKF)** anahtarını aç.
3. **Sürüş** → **Karar (Davranış ağacı)** kartından **Davranış ağacı** anahtarını aç.
4. **~12 s bekle** — lokalizasyon (jiroskop sapması + GPS datum/kalibrasyonu) hazır olana kadar ağacın `Guvenlik > ... > KonumAcilDur` (`konum_guvenilmez -> dur`) dalında beklemesi normaldir; hazır olunca **Görev** (yeşil) dalıyla araç kalkar.
5. **Sahte algı (test)** bölümünü aç → ışık **Kırmızı** seç → kart **Işık** (turuncu) olur ve araç durmalı; **Yeşil** (veya **Yok**) seç → araç tekrar kalkmalı.
6. Araç rotadaki bir **durak** noktasına (±1 m) vardığında **Görev** dalında **17 s** yolcu bekleme (`DurakGorevi > YolcuBekle`) yapıp sonraki göreve geçmesini izle.
7. İşin bitince **Hepsini temizle** ile sahte algıyı sıfırla.

## Elle tek komutla başlatma (kokpitsiz)
Kokpit kendi modüllerini tek tek yönetir. Kokpit olmadan tüm yarışma yığınını (lokalizasyon + `geojson_goals` + `planlayici` + `yerel_planlayici` + `yol_takip` + `davranis_agaci` + şerit ihlal ölçer + rosbag2 kaydı) tek launch dosyasıyla başlatmak için `mergen_davranis/launch/yarisma.launch.py` kullanılır. Bu launch CARLA sunucusunu ve köprüsünü **başlatmaz**; CARLA'da iki komut yeterlidir:

```bash
# Terminal 1: CARLA sunucusu + köprü (ideal algı ve isteğe bağlı engeller köprüye verilir)
~/.venvs/carla/bin/python carla/sim/sim_baslat.py --ekransiz
./carla/calistir.sh control:=dur lane:=false sensors:=bee1 publish_tf:=false gnss_sigma:=0.0 gnss_hz:=10.0 ideal_algi:=true

# Terminal 2: Tüm yarışma yığını (otomatik rosbag2 kaydı + H1 şerit ihlal ölçer dahil)
source /opt/ros/humble/setup.bash && source mergen_ws/install/setup.bash
ros2 launch mergen_davranis yarisma.launch.py sim:=carla algi_kaynagi:=gt
```

- **Gazebo:** `cart_sim` açıkken `ros2 launch mergen_davranis yarisma.launch.py sim:=gazebo`
- **Gerçek araç (yer tutucu + uyarı):** `ros2 launch mergen_davranis yarisma.launch.py sim:=arac geojson:=/yol/rota.geojson`
- **Kayıt:** `kayit:=true` (varsayılan) ile `~/Desktop/Dematal-YZT-arsiv/kayitlar/yarisma_<tarih>/` altına sıkıştırmasız `sqlite3` rosbag2 kaydı alınır; kamera görüntüleri varsayılan kapalıdır (`kayit_kamera:=true` ile yalnız sıkıştırılmış ön kamera eklenir).
- **Tam otomatik ekransız test:** `./tools/carla/tam_tur_testi.sh` (sunucu + köprü + `yarisma.launch.py` + özet rapor).
- Tüm seçenekler için: `ros2 launch mergen_davranis yarisma.launch.py --show-args`

## Gazebo modu
### Neler yapılabilir?
- **Simülatör ve araç (`cart_sim.launch.py`):** `senaryo2.world` veya `flat.world` (`x=0, y=0, z=0.3, yaw=0`), GUI, RViz (`cart.rviz`, gömülü veya ayrı).
- **Sürüş:** **Dur** (20 Hz fren), **Klavye** (`W/A/S/D/R/Boşluk` → `/cart`), **Harici** (kokpit `/cart`'a hiçbir şey yayınlamaz; terminalden `drive_pattern.py`, `cart_teleop_key.py` vb. sürebilir) ve **Test sürüşü (`drive_pattern`)** düğmesi (otomatik Harici'ye geçer, bitince/durdurulunca Dur'a döner). Gazebo kokpit dışından açılmışsa başlangıç modu otomatik **Harici** olur.
- **Lokalizasyon (EKF):** Çalışan `cart_sim`'e bağlanan `mergen_localization/gazebo_lokalizasyon.launch.py` ile yerel EKF veya Dual-EKF + GPS. Seçenekler: GPS (`gps`), gerçekçi sensör (`realistic`: kapalıyken bile GPS RTK'sız `sensor_model` üzerinden geçer), GPS durum tablosu (`0:NORTK` varsayılan; `0:FIX` yalnız eski RTK karşılaştırması için — aracımızda RTK yok), `seed`, start GPS ofset kalibrasyonu (`gps_kalibrasyon`, ham `/gps/fix` referansına göre).
- **Visual SLAM (RTAB-Map):** `mergen_localization/gazebo_vslam.launch.py` ile stereo görsel odometri ve haritalama/konum bulma. İçindeki `stereo_info_fix.py`, Gazebo ZED multicamera eklentisinin `/zed2/stereo/*` mesajlarındaki `P[3]` (`Tx`) ve sağ `frame_id` hatasını RELIABLE QoS ile `/zed2/fix/*` üzerine düzeltir. `stereo_odometry` TF yayınlamaz (`publish_tf:=false`, böylece `odom → base_link` tek yayıncıda kalır), `rtabmap` ise kendi `vslam_map → vo_odom` çerçevesini kullanır. VSLAM kamerası (`/zed2/fix/left/image_raw` + `/rtabmap/odom_info`) ve kuşbakışında GT ile hizalı mor VSLAM izi + canlı hatası gösterilir. **Not:** Görsel doku olmadığı için `flat.world`'de uyarı gösterilir (açmayı engellemez); anlamlı sonuç için `senaryo2.world` kullanın.
- **Kuşbakışı ve canlı hata:** `/base_pose_ground_truth` (yeşil), VSLAM `/vo` (mor, ilk GT poza hizalı), `/odometry/local` (mavi, ilk eşleşen poza hizalı) ve `/odometry/global` (turuncu, GPS datumu sonrası 2D Kabsch ile **hizalanmış** iz ve hata + hizalanmamış **ham** hata).
- **Kayıtlar (rosbag):** `~/Desktop/Dematal-YZT-arsiv/gazebo/kayit_<zaman>/` altına `/clock`, `/tf`, `/tf_static`, `/imu`, `/joint_states`, `/gps/fix`, `/base_pose_ground_truth`, `/cart`, `/wheel/odometry`, `/odometry/local`, `/odometry/global`, `/odometry/gps`, `/real/imu`, `/real/joint_states`, `/real/gps/fix` (isteğe bağlı `/zed2/stereo/left|right/image_raw` ve `camera_info`) kaydedilir.

### Neler yalnız CARLA?
- **Oyun kumandası (Beemobs):** Kumanda sürücüsü CARLA köprüsüne bağlıdır.
- **Şerit algılama, Şerit takibi, Rota + Şerit ve Ön kamera:** Şerit algısı yalnız CARLA'da (`osm` CARLA haritası, `YOLO` CARLA görüntüsüyle eğitildi).
- **Senaryo düzenleyici:** Başlangıç noktası, engel yerleştirme ve hava ayarları CARLA API'sine bağlıdır.
- **CARLA kaydedici:** CARLA sunucusunun kendi `.log` dünya kaydını kullanır.

### TF seçeneği (`TF'i lokalizasyon yayınlasın`)
- Varsayılan olarak **açıktır**: `cart_sim.launch.py` `publish_gt_tf:=false publish_map_tf:=false` ile başlatılır; böylece her dönüşümün tek yayıncısı kuralı korunur (`ekf_local` `odom → base_link`, `ekf_global` `map → odom` yayınlar).
- **Uyarı:** Bu seçenek açıkken EKF kapalıysa TF ağacında `odom → base_link` olmaz (RViz Fixed Frame uyarısı verebilir).
- Seçenek kapalıyken açılmış bir sim'e karşı **Lokalizasyon (EKF)** başlatılamaz ("Gazebo'yu bu seçenekle yeniden aç" uyarısı).

### Gazebo deneme adımları
1. **Başlarken** → **Gazebo** seç → dünya (`flat.world` veya VSLAM için `senaryo2.world`), **TF'i lokalizasyon yayınlasın** açık → **Gazebo simülatörü** anahtarını aç.
2. **Konum ve VSLAM** → **Lokalizasyon (EKF)** ayarlarını seç (`GPS`, `Gerçekçi sensör`, `0:NORTK`) → araç **Dur** modundayken anahtarı aç ve **~12 s bekle** (jiroskop sapması + GPS kalibrasyonu). VSLAM denemek için (`senaryo2.world`'de) **Visual SLAM (RTAB-Map)** anahtarını da aç (`mergen_ws` derlenmiş olmalı).
3. **Sürüş** → **Test sürüşü (`drive_pattern`)** düğmesine bas (mod otomatik **Harici** olur) veya **Klavye** ile en az 15 m düz sür → **Konum ve VSLAM**'de VSLAM kamera özelliklerini, kuşbakışı izleri ile VSLAM ve yerel/global (hizalanmış ve ham) hataları izle.
4. İstersen **Kayıtlar**'dan rosbag kaydı al (`~/Desktop/Dematal-YZT-arsiv/gazebo/`).

## Arkadaşın paneli → kokpit eşlemesi
Sunucu/port/kalite/ekransız → Başlarken 1 · Sim başlat/durdur → anahtar ·
Bağlan → otomatik (simülatör hazır olunca, köprüden önce) · Hepsini aç/kapat → Başlarken / üst şerit · Araç seçimi →
Başlarken 2 · Hedef hız → Sürüş (canlı) · Şerit takibi + Dedektör + Pencere → Sürüş "Şerit algılama" · Kontrol
(kumanda/otonom/waypoint/harici) → Sürüş modları · RViz kutucuğu + RViz sekmesi → Başlarken 2 Gelişmiş + Sistem ·
Rota → Sürüş · Kumanda durum yazısı → Sürüş "Oyun kumandası" kartı · LiDAR/CAN → Sistem (uyarlanmadı) · Senaryo +
Engeller + Harita → Senaryo · Kaydı başlat → Kayıtlar · Günlük → Sistem.

## Kokpit yazılırken öğrenilenler (06.12.2026)
1. **CARLA portuna "açık mı?" diye TCP ile bağlanma.** Kokpit ilk sürümde saniyede onlarca boş bağlantı açıp kapatıyordu; CARLA 1 s içinde segfault verdi. Port durumu artık `/proc/net/tcp`'den (= `ss -ltn`) okunuyor.
2. **Port açık ≠ CARLA hazır.** `sim_baslat.py` haritayı yükleyip havayı ayarlarken köprü bağlanınca CARLA yine çöktü. Kokpit, `sim_baslat.py` "hazır" deyip çıkana kadar bekliyor.
3. ROS parametre tipi: `gnss_sigma:=0` tamsayı sayılır, köprü ondalık bekler → `0.0` yaz.
4. **Köprü bağlantısı:** köprü senkron moddayken yeni istemci sunucuyu kilitler. Kokpit CARLA bağlantısını (senaryo, hava, kayıt) köprüden **önce** kurar ve tutar.
5. **Çift Ctrl-C aracı dünyada bırakıyordu.** Ctrl-C (terminal ya da kokpit) tüm süreç grubuna gider, `ros2 launch` köprüye bir tane daha iletir; ikinci sinyal köprünün `destroy()`'unu yarıda kesiyordu (`KeyboardInterrupt` günlükte). Kalan araç, başlangıcın 4 m önünde takılıysa yeni araç ona çarpıp kalkamıyordu. Düzeltme: köprü temizlikte SIGINT'i yok sayar, açılışta kalan aracı silip doğrular.
6. **osm şerit takibi bu başlangıç noktasından güvenilmez:** ilk 2 s'de direksiyonu +25° sonra −25° kırıyor; denemelerin yaklaşık yarısında ilk 4 m'de bariyere girdi (hız 0, açı −30°). Rota ve Rota + Şerit her denemede gitti. Kokpit, otonom modda araç 4 s ilerleyemezse uyarı verir.
