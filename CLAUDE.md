# CLAUDE.md — Demetal-YZT Robotaksi / Lokalizasyon

Bu dosya projenin bağlamını taşır. Yeni oturumda önce bunu oku. Kullanıcı hem **Windows** hem **Ubuntu**'da Claude Code kullanıyor; iki makine bu repo üzerinden senkron (son güncelleme: 28.11.2026).

## Proje
- **TEKNOFEST Robotaksi**, takım **Demetal - YZT** (Bursa Uludağ Üni. Yapay Zeka Topluluğu), kategori **Özgün Araç** (kendi aracımız, yapılmış durumda).
- Takımın tezi: **LiDAR yok**, radar + kamera füzyonu.

## Kullanıcı ve görevi
- Takımda **lokalizasyon + Visual SLAM** sorumlusu. Konunun tamamını öğrenmek istiyor.
- **ORTAK AMAÇ: projeyi bitirmek DEĞİL, projeyi kullanıcıya ÖĞRETMEK** (28.11.2026, kullanıcının sözü). Sistemi kullanıcı anlamazsa yarışmada ve araçta kendi başına çözemez; bitmiş ama anlaşılmamış kod başarı sayılmaz.
  - Her adımda önce **neden** ve **nasıl çalıştığını** anlat, sonra yap. Büyük işleri tek seferde otomatik bitirme; küçük, anlaşılır adımlara böl.
  - Kullanıcıyı işin içine kat: sonucu önce **tahmin ettir**, küçük hesapları / komutları **ona yaptır**, sonra birlikte kontrol et.
  - Bir şey bozulduğunda hata ayıklamayı göstererek yap (hangi ölçüme baktık, neden).
  - Adım sonunda kısa özet: ne öğrendik, hangi kavram, nerede işe yarar. Ara sıra kısa soru sorarak pekiştir.
- **Türkçe** konuş. Önce kavramı sade anlat, sonra adım adım uygula.
- Sim ve ROS 2 yalnızca **Ubuntu**'da çalışır. Windows'ta doküman, okuma, kod düzenleme.

## Repo ve yedek (GitHub)
- Uzak repo: `github.com/oguzhanhekimoglu/Dematal-YZT` (**private**, sadece kullanıcının). Amaç: Ubuntu'ya bir şey olursa hiçbir çalışma kaybolmasın.
- **Oturum başı `git pull`, oturum sonu commit + push.** Kullanıcı "kaydet" derse: `git add -A`, anlamlı mesajla commit, push, ne gönderildiğini söyle.
- Repoya girmeyenler (`.gitignore`): `mergen_ws/build|install|log`, `__pycache__`. Büyük ve kullanılmayan dosyalar repoya değil `~/Desktop/Dematal-YZT-arsiv/`'e (yedeklenmiyor; içinde BENIOKU.txt).
- GitHub tek dosya sınırı 100 MB; 50 MB üstü uyarı verir. Büyük veri (rosbag vb.) git'e **girmez**; kullanıcıya sor.
- Satır sonları `.gitattributes` ile LF'e sabit (Windows CRLF, Python shebang'ini bozar).
- Boş bir Ubuntu'yu kurmak: `setup/install_ubuntu.sh`, sonra `mergen_ws`'te `colcon build`.

## Klasör haritası
| Yol | İçerik |
|---|---|
| `CLAUDE.md` | bu dosya |
| `README.md` | repo özeti, kurulum, geri yükleme |
| `setup/install_ubuntu.sh` | ROS 2 Humble + Gazebo + gerekli paketler |
| `tools/` | test yardımcıları (`clean_sim.sh`, `run_gps_test.sh`, `run_yaw_check.sh`, `run_err_test.sh`) |
| `mergen_ws/` | ROS 2 workspace. Ayrıntı: `mergen_ws/README.md` |
| `mergen_ws/src/cart_sim` | TALOS sim'in ROS 2 portu (Gazebo 11), `cart_sim_msgs` |
| `mergen_ws/src/mergen_localization` | teker odometrisi, EKF, Dual-EKF + GPS, değerlendirme araçları |
| `mergen_ws/results/` | test koşularının sonuçları; dizin ve güncellik: `mergen_ws/results/README.md` |
| `docs/ogrenme/harita/` | **Teknoloji haritası** (README: dört kutu, üç soru, T şekli derinlik, park listesi, mentöre not) + konu notları (`algi-serit-osm`, `kontrol-pure-pursuit`, `kontrol-pid`, `planlama-davranis-agaci`, `lokalizasyon-rtabmap`). Yeni öğrenilen teknoloji buraya satır olarak eklenir; konuya kutusunu ve girdi/çıktısını söyleyerek başla |
| `docs/ogrenme/vslam-plan.md` | **Visual SLAM planı** (05.12.2026): CARLA + RTAB-Map, 0–8 aşama, sim ekran düzeni, araç ekranı gereksinimi, günlük. Kayıtlar `~/Desktop/Dematal-YZT-arsiv/vslam/` |
| `docs/ogrenme/localization-01.md` | odometri, RTK, IMU, Kalman/EKF/UKF, `robot_localization`, Dual-EKF |
| `docs/ogrenme/localization-02.md` / `.pdf` | ROS 2, TF2, kamera geometrisi, VO/VSLAM, WGS84→ENU, GEOJSON, mimari, `evo` |
| `docs/ogrenme/04-...yol-haritasi.md` | 1 haftalık günlük plan |
| `docs/ogrenme/lokalizasyon_ogrenme_plani.pdf`, `lokalizasyon_anlatimli_rehber.pdf` | aşağıdaki iki Claude Docs belgesinin PDF kopyası |
| `docs/ogrenme/medium/` | Medium yazı serisi. 1. yazı **yayında** ("Otonom Bir Araç Nerede Olduğunu Nasıl Bilir?", medium.com/@ogzhekimoglu): `.md` kaynak, `01-medium-yapistir.html` (Medium'a yapıştırmalık, görsel yerleri işaretli), `gorseller/01-N-*.png/jpg` (yazıdaki sırayla). Sıradaki yazı: Kalman filtresi (RTK'sız gerçek durumu da anlatmalı; 1. yazıdaki 3,6 cm sonucu RTK varsayımlı sim) |
| `docs/takim/raporlar_2026/` | `kritik_tasarim_raporu_KTR.pdf`, simülasyon raporu, sunum, TYF. **Gerçek donanımın kaynağı KTR** |
| `docs/takim/arac_olculeri/` | araç ölçü ve teknik çizim fotoğrafları |
| `docs/ogrenme/01..03` | genel notlar. 01 **Hazır Araç** için yazılmış, başka bir depoya gönderme yapıyor; bu projenin kodu sanma |
| `docs/takim/sartnameler/` | 2022–2026 şartnamelerinin metin halleri + `2026_sartname.pdf` |
| `carla/kokpit.sh`, `carla/kokpit/` | **Kokpit** (06.12.2026, sürüm 2): aydınlık tema, sayfalar (Başlarken, Sürüş, Konum ve VSLAM, Senaryo, Kayıtlar, Sistem, Yardım). Arkadaşın panelinin tüm özellikleri + sürüş modları Dur/Klavye/Kumanda/Rota/Şerit/**Rota + Şerit**/Harici (çalışırken değişir). Senaryo sayfası `carla/panel/` modüllerini içe aktarır. Ayrıntı `carla/README.md` "Kokpit" |
| `carla/` | arkadaşın CARLA 0.9.15 Bilişim Vadisi (Gebze) parkuru, **Humble'a uyarlanmış**: `panel.sh` (kontrol paneli), `calistir.sh`, `ros2_ws/` (köprü, waypoint, şerit takibi), `betikler/`. Ayrıntı `carla/README.md`. Kurulum arşivi + arkadaşın videosu `~/Desktop/Dematal-YZT-arsiv/carla/` |

Claude Docs (bulutta, repoda değil):
- Lokalizasyon Öğrenme Planı (8 modül, 8 hafta): https://claude.ai/artifact/JFyyxn9WP76GpkvJdGnxBJ
- Otonom Araçta Lokalizasyon — Anlatımlı Rehber: https://claude.ai/artifact/NwYiVrst4Km1xZ4z7UREvf

## Donanım (kaynak: KTR + kullanıcı onayı)
| Parça | Model | Not |
|---|---|---|
| Ana bilgisayar | NVIDIA Jetson Orin Nano 8GB | |
| Stereo kamera | **ZED** (Stereolabs) | Raporlarda geçmiyor ama araçta var. Model bilinmiyor, şimdilik ZED 2i varsay. |
| Derinlik kamerası | Orbbec Gemini 336 | KTR'de VSLAM kaynağı. IR tabanlı, güneşte zayıflar |
| IMU | WitMotion WT901 | I2C, 100 Hz. Manyetometre **kullanılmıyor** |
| GPS | u-blox ZED-F9P (KTR'de; model doğrulanmalı) | 10 Hz. **RTK YOK** (28.11.2026, kullanıcı): sapma **~80 cm**. GPS sadece kaba global düzeltme |
| Enkoder | Omron E6B2-CWZ6C, 2000 PPR | Arka tekerlekler, STM32F4 VCU okuyor |
| Motor sürücü | VESC | RPM → `/vesc/sensors/core`, CAN |
| Radar | TI AWR1843 | |
| Şerit kameraları | Arducam OV9782 global shutter | |

**Dikkat:** "ZED" iki ayrı şey olabilir: ZED **kamera** ya da ZED-F9P **GPS**.

## ⚠️ GPS gerçeği (28.11.2026)
**Aracımızda RTK yok.** GPS sapması ~80 cm. **Ana kaynak IMU** (+ teker odometrisi; IMU tek başına konum vermez, yön/dönüş hızı verir). GPS sadece yavaş, kaba global düzeltme.
- Yarışma toleransı ±1 m, GPS hatası ~0,8 m: **hata bütçesi neredeyse tamamen GPS'e gidiyor.** Hassasiyet başka yerden gelmeli: görsel odometri / görsel harita (RTAB-Map), bilinen noktada GPS ofset kalibrasyonu, şerit gibi yerel referanslar.
- GPS hatası **ilintili** (dakikalarca aynı yöne kayar); ortalama almak ve EKF bunu silmez.
- GPS hareketinden yön bulma (15 m düz yol) 0,8 m hatayla ~4° hata verir; daha uzun yol veya başka kaynak gerekir.
- 26–27.11 GPS/global EKF sonuçları **RTK varsayımıyla** (2 cm) alındı; gerçek araç için iyimser. `sensor_model.py`'de RTK'sız profil (~0,8 m) ile yeniden ölçülmeli.

## Alınan kararlar
1. VSLAM sırası: **ZED Positional Tracking** → **ZED GNSS fusion** veya **Dual-EKF** (`robot_localization` + `navsat_transform`) → **RTAB-Map** (localization modu) / **cuVSLAM** karşılaştırması.
2. TF zinciri REP-105: `map → odom → base_link`. **Her dönüşümün tek yayıncısı** olur.
3. `base_link` = **arka aks ortası, yer seviyesi**.
4. EKF'e tekerlek ve VO'dan **hız** verilir, konum verilmez. IMU'dan sadece yaw hızı alınır.
5. Yön (heading) GPS hareketinden: araç start'ta **dururken** datum alınır, 15 m düz gidince yön bulunur (`gps_heading.py`, datum modu). RTK'sız GPS'le yeniden değerlendirilecek.
6. **RTK yok → ana kaynak IMU + teker** (dead reckoning). GPS kaba global düzeltme; hassasiyet için görsel kaynaklar öncelikli (28.11.2026).

## Takımın karar/planlama mimarisi (KTR 7.2.6, 7.3)
Davranış Ağacı (Behavior Tree) → Hybrid A* / D* Lite (küresel yol) → DWA (yerel engel) → Pure Pursuit (direksiyon, arka aks referans = bizim `base_link`, bakma k=0,45·v + min) + PID (gaz/fren, VESC + STM32 fren). Karar kısmında ML yok. Lokalizasyonun çıktısı (konum + yön, GEOJSON waypoint'leri `map`'te) bunların girdisi.

## Bilinen tuzaklar
- Manyetometre yok → mutlak heading yok; GPS hareketinden veya ZED GNSS fusion'dan.
- GEOJSON **`[boylam, enlem]`** sırasında. Noktalar **aracın ön ucunu** gösteriyor: ~1,5 m `front_tip` ofseti gerekli, tolerans ±1 m.
- Gerçek araçta enkoderden `nav_msgs/Odometry` yayınlayan düğüm **yok** (sim'de `wheel_odometry.py` var; JointState'e çevrilirse aynısı çalışır).
- Gazebo Classic dünyası ENU'ya göre **180° dönük**. `navsat_transform`'da `use_local_cartesian` Humble'da çöküyor (UTM modu yakınsamayı zaten düzeltiyor).
- `odom_eval`'in hizalamasız hatası global EKF için yanıltıcı; gerçek hata için `traj_align.py`.
- Gazebo `/clock` varsayılan **10 Hz** → sim saatli zamanlayıcılar 10 Hz'e kilitlenir. `cart_sim/config/gazebo_params.yaml` ile 100 Hz yapıldı; yeni launch yazarken bu params dosyasını kullan.
- Sim sensörleri kusursuz: gerçekçi sonuç için `realistic:=true` (`sensor_model.py`). Varsayılan hata değerleri TAHMİN; gerçek ölçü gelince parametreden değiştir.
- GPS sürücüsü mesajı **geldiği an** damgalar (gecikme 5 m/s'de ~25 cm). `gps_stamp_fix.py`'nin `latency`'si gerçek araçta ölçülmeli.
- `robot_localization` jiroskop sapmasını **tahmin etmez** (`imu_bias.py` durunca ölçüyor). Global EKF'te yön süreç gürültüsü 0,001 (sim için ayarlandı); gerçek araçta IMU sapması ölçülünce yeniden bak.
- CARLA paketinin `pip.txt`'sini `--user` kurma: numpy/opencv'i ezip ROS 2 Humble'ı bozabilir. `~/.venvs/carla` kullan. Sunucuyu `pkill -f CarlaUE4` ile değil `sim_baslat.py --durdur` ile kapat.
- CARLA köprüsü çalışırken CARLA'ya ikinci istemci bağlanma (sunucu donabilir, senkron modda `get_actors()` yanıltır); durumu ROS'tan oku. Betikten kapatma `timeout --foreground -s INT`. Pencereli sunucu `VK_ERROR_DEVICE_LOST` ile çöküyordu (hibrit grafik) → `sim_baslat.py` Vulkan'ı yalnız NVIDIA'ya kısıtlıyor.
- CARLA sim saati: köprü `/clock`'u her sim adımında (20 Hz) yayınlar → EKF zamanlayıcısı da 20 Hz'e kilitlenir; sensörler de en fazla 20 Hz. `imu_bias` 100 örneği 5 s'de toplar → start beklemesi ≥ 12 s (`gps_ofset_kalibrasyon` 4 s + `gps_heading` 5 s). Uzun testte CARLA sunucusu segfault olabiliyor: koşu başına yeniden başlat.
- **Köprüyü kapatırken çift Ctrl-C** (süreç grubuna + `ros2 launch`'ın ilettiği) aracı dünyada bırakıyordu; sonraki araç ona çarpıp kalkamıyordu. Köprü artık temizlikte SIGINT'i yok sayar ve açılışta kalan aracı silip doğrular (06.12.2026).
- osm **şerit takibi** ucuncutur başlangıcından ~her iki denemenin birinde ilk 4 m'de bariyere giriyor (ilk kararlar ±25°). Rota ve Rota + Şerit güvenilir.
- **CARLA portuna TCP ile "açık mı" diye bağlanma** (boş bağlantı → CARLA segfault, 06.12.2026); `/proc/net/tcp` / `ss -ltn` kullan. **Port açık ≠ hazır:** `sim_baslat.py` "hazır" demeden köprü bağlanırsa CARLA çöküyor.
- ROS parametre tipi: köprüye `gnss_sigma:=0` değil `0.0` (tamsayı/ondalık uyuşmazlığı düğümü öldürür).
- CARLA sunucusu log yazmadan hemen kapanıyorsa `nvidia-smi`'ye bak: "Driver/library version mismatch" = Ubuntu NVIDIA sürücüsünü arka planda güncellemiş (04.12.2026: 580.178 → 580.196), çekirdekte eski modül var. Çözüm: **yeniden başlat**.
- `ros2 topic` hiçbir şey göremiyor ama düğümler çalışıyorsa: `ros2 daemon stop; ros2 daemon start`.
- Test ipucu: temizlikte `pkill -f` kullanan komutu, metninde "ros2 launch" geçen bir komutla aynı satırda çalıştırma (kendi kabuğunu öldürüyor). `tools/clean_sim.sh`'yi tek başına çağır.

## Açık sorular (takıma sorulacak)
1. Jetson'daki JetPack / Ubuntu / ROS sürümü (KTR "Noetic + JetPack 5.1.2" diyor ama "ROS2" de geçiyor).
2. ZED kameranın modeli (`lsusb | grep -i stereolabs`).
3. ~~RTK kaynağı~~ → RTK yok (28.11). Yeni sorular: GPS modülü tam olarak ne? "80 cm" nasıl ölçüldü (dururken saçılma mı, bilinen noktaya göre mi)? Yarışmada başlangıç noktasının koordinatı verilecek mi (bilinen noktada GPS ofset kalibrasyonu için)?
4. Enkoder ve direksiyon açısı ROS'a hangi topic'le geliyor?
5. Sensör montaj ölçüleri, tekerlek yarıçapı, arka aks → ön uç mesafesi. (Dingil mesafesi KTR 7.2.6'da **L = 1,15 m**; sim aracı daha büyük.)

## ⏰ Kullanıcının takım görevleri (HATIRLAT, unutturma)
- **Harita notlarını OKUT** (03.12.2026, kullanıcı istedi: "okutmayı unutma"): `docs/ogrenme/harita/` altındaki 6 md (README, algi-serit-osm, kontrol-pure-pursuit, kontrol-pid, planlama-davranis-agaci, lokalizasyon-rtabmap). Birer birer okut, her birinden sonra 1–2 kısa soru sor, durum işaretlerini (●◐○) birlikte güncelle. Okunanı burada işaretle: (henüz hiçbiri)
- **ROS 2 dağıtım seçimi** (01.12.2026 haftası, takım verdi): **testler bitti, rapor hazır** (04.12): `docs/takim/ros2_dagitim_raporu.md`, durum `tools/dagitim/README.md`. Humble/Iron/Jazzy/Kilted: paketler, TurtleBot3 9 senaryo (Docker; `mergen-klasik/`, `mergen-jazzy/` `DAGITIM=`), lokalizasyon kayıt oynatma (`seviye3/`, global EKF 4 dağıtımda 1 cm içinde aynı), dış kriterler (`dis_kriterler.md`). Öneri **Jazzy**, iki koşul: Jetson'a JetPack 7.2 kurulabilmeli (Orin Nano NVMe?) ve yarışma 05.2027 sonrası olmalı; değilse Humble. **Açık:** kaptana JetPack (`cat /etc/nv_tegra_release`) + NVMe + yarışma tarihi; takım Jazzy istiyor, kullanıcı Humble taraftarı (argümanı soruldu, cevap yok); raporu takıma sunmak. Park: yerel EKF koşudan koşuya 0,1–0,4 m (muhtemelen `imu_bias` başlangıcı), w7 koşudan koşuya değişiyor.

## Nerede kalındı
- **26.11.2026:** Sim ROS 2 Humble + Gazebo 11'e taşındı (`mergen_ws`). Teker odometrisi, yerel EKF, Dual-EKF + GPS yapıldı ve test edildi: global mutlak hata ort ~5 cm, max 0,18 m (171 m rota). Ayrıntı ve tüm sonuç tabloları: `mergen_ws/README.md`.
- **27.11.2026:** Repo GitHub'a taşındı. Orijinal `talos sim v 0.2` ve kullanılmayan 319 MB'lık `senaryo2` mesh'i `~/Desktop/Dematal-YZT-arsiv/`'de.
- **27.11.2026 (2): IMU → EKF doğrulandı** (`yaw_rate_check.py`): IMU giriyor ve baskın. Yerel EKF kayması **sim fiziğinden**: Gazebo'nun gövde hızı (IMU'nun okuduğu) konum değişimiyle tutarsız (virajda ~%1-2 eksik, düzde +0,08 °/s). Kök neden: teker temas ERP'si ≈ 0,91. **Düzeltildi:** teker kd 100 → 5000 (ERP ≈ 0,17); IMU hatası virajda %0,07'ye, yerel EKF 171 m sonu hatası 3,76 → 0,82 m. 27.11 öncesi teker/yerel EKF sonuçları eski ayarla, karşılaştırma. Test: `tools/run_yaw_check.sh <etiket>`. Tablo: `mergen_ws/README.md`.
- **27.11.2026 (3): GEOJSON → map bitti.** `geojson_goals.py` (fromLL, sıra kontrolü), `goal_eval.py` (sim değerlendirme), `front_tip` URDF'te TF (sim 2,082 m). Hedef yanında hata ≤ 8 cm, 5/5 hedef ±1 m içinde; yaklaşırken 0,2–0,5 m anlık sapma (açık konu: gecikme mi, yön mü). Test: `ros2 launch mergen_localization goals_test.launch.py`.
- **27.11.2026 (4): Yaklaşırken anlık sapma çözüldü** (`err_record.py` + `err_analyze.py`, `tools/run_err_test.sh`). Gecikme değil, **global EKF'in yön titremesiydi** (std 1,1°): yön süreç gürültüsü 0,06 iken her GPS ölçümü yönü 2–4° çekiyordu; hedefe d m kala bu (d + front_tip)·Δψ yanal sapma olarak görünüyordu. Q yön 0,06 → 0,001: yön std 0,23°, yaklaşırken en kötü 0,21–0,32 → 0,06–0,13 m. 0,29°/s jiroskop sapmasıyla da denendi (0,001 yine en iyisi). Ayrıca Gazebo `/clock` 10 → 100 Hz (EKF artık gerçekten 50 Hz). Tablo: `mergen_ws/README.md`.
- **27.11.2026 (5): evo kuruldu, 5 koşu istatistiği** (`tools/evo_report.sh`, `~/.venvs/evo`). Global EKF APE RMSE 0,036 ± 0,006 m (max 0,20), yerel EKF 0,32 m, sadece teker 3,6 ± 3,0 m. Grafikler: `mergen_ws/results/evo_20261127/evo/`.
- **27.11.2026 (6): Gerçekçi sensör modu** (`sensor_model.py`, `realistic:=true`): jiroskop sapması/ölçek, teker yarıçap hatası + enkoder nicemleme, RTK GPS durumları (FIX/FLOAT/SINGLE/NONE, `gps_schedule`), ilintili GPS hatası, 50 ms sürücü gecikmesi. İki gerçek sorun çıktı ve gerçek araçta da çalışacak iki düğümle çözüldü: `gps_stamp_fix.py` (+ `smooth_lagged_data`) ve `imu_bias.py` (durunca jiroskop sapması). Gerçekçi modda global APE 0,152 → 0,043 m, yerel EKF 11,5 → 1,19 m, hedefe yaklaşırken en kötü 0,07–0,14 m. `goal_eval` eşleşme hatası düzeltildi.
- **27.11.2026 (7):** Lokalizasyon RViz'i (`mergen_localization/rviz/localization.rviz`, `goals_test ... rviz:=true`). `goals_test` include'u scoped grupta (yoksa `rviz:=false` sızıyordu). Görsel için `map == world` statik TF (sadece rviz:=true).
- **28.11.2026:** Kullanıcı: **RTK yok, GPS ~80 cm sapma, ana kaynak IMU.** Plan buna göre değişti (yukarıdaki "GPS gerçeği" bölümü).
- **28.11.2026 (2): Sim stereo hazırlığı.** ZED artık tek `multicamera` sensörü (`stereo_sync`, varsayılan true): sol/sağ aynı damga, `/zed2/stereo/{left,right}/image_raw`. Düz dünyada nokta yok (ORB 0) → VSLAM için `senaryo2` (ORB ~920). **QoS dersi:** 1280x720'de best_effort abone ~%20 kare kaybediyor (büyük mesaj UDP'de parçalanıyor), reliable 30 Hz ve %100 eşleşme (`stereo_check.py`). VO/RTAB-Map aboneleri reliable olmalı; gerçek araçta `net.core.rmem_max`'a da bak. **Açık hata:** iki camera_info'da da Tx = −53,78 ve frame sol optik (sol Tx = 0, sağ frame sağ optik olmalı) → RTAB-Map öncesi düzeltilecek.
- **30.11.2026:** `sensor_model.py`'ye **NORTK** GPS durumu (beyaz 0,10 m + ilintili 0,55 m/eksen, τ 300 s) ve launch'a `seed` (her koşu farklı hata yönü). 3 koşu: `results/nortk_20261130/` (**kullanıcıyla henüz yorumlanmadı**; kullanıcıdan tahmin istendi). Dikkat: `err_analyze` hizalaması sabit GPS kaymasını gizler, gerçek hata `goal_eval.csv`'de. Aynı gün dersler: ROS 2 temel (düğüm/konu/remap), karar/planlama mimarisi, Pure Pursuit. Kalman 1B Adım 1 sorusu (K, x, σ) cevapsız.
- **01.12.2026:** Repo düzenlendi: `DEMETAL/` → `docs/takim` (raporlar ASCII adlı: `kritik_tasarim_raporu_KTR.pdf` vb.) + `docs/ogrenme`. `mergen_ws/results/README.md` (hangi sonuç güncel). Arkadaşın **CARLA Bilişim Vadisi** paketi `carla/` (notlar; 107 MB arşiv repo dışında). **CARLA 0.9.15 kuruldu** (`~/carla`, Python `~/.venvs/carla`, ayrıntı `carla/README.md`). İlk kare ORB 2000 / GFTT 375. ROS köprüsü (Foxy) Humble'a uyarlanmadı.
- **01.12.2026 (2): CARLA otonom sürüş.** `carla/betikler/otonom_surus.py` (ROS'suz, kusursuz konum + arkadaşın rota.py/waypoint_takip.py). Arkadaşın `demetal_lane` **Humble'a uyarlandı** (`carla/ros2_ws`, `carla/calistir_humble.sh`): dingil hesabı düzeltmesi (1,13 → 1,50 m, çerçeve hatası) + Humble shutdown farkı. birincitur haritadaki kopuklukta bariyere çarpıyor (rota sorunu); **ucuncutur köprüyle baştan sona tamam** (yanal ort 0,20 / max 1,01 m). Ayrıntı: `carla/README.md`.
- **01.12.2026 (3): Panel Humble'a uyarlandı** (`carla/panel.sh`; `calistir.sh` Humble; arkadaşın videosu arşivde). Şerit takibi (otonom) Humble'da çalışıyor; bir kavşakta şeridi kaybedip bariyere dayandı (arkadaşın algoritmasının sınırı). Pencereli sunucu çökmesi için Vulkan yalnız NVIDIA. Panel düğmeyle uçtan uca kullanıcıya bırakıldı (test etmedi, PC kapatıldı).
- **03.12.2026: Bizim lokalizasyon CARLA'da.** Köprüye `/clock` + sim saati damgası (duvar saatiyle %10 fazla yol ölçüldü), `publish_tf:=false`, `baslangic_bekleme_s`, GNSS ayarları. `carla_adaptor.py` (sanal enkoder) + `carla_lokalizasyon.launch.py` (Gazebo zincirinin aynısı). IMU işaret testi geçti (sola + , korelasyon 0,998). Sonuç (ucuncutur 149 m): yalnız teker 16,8 m, yerel EKF 1,16 m (max 1,74), global EKF + RTK'sız GPS **ort 0,57 m** (GPS kaymasına kilitli). **Start ofset kalibrasyonu** (`gps_ofset_kalibrasyon.py`, `gps_kalibrasyon:=true`) ile **ort 0,30 m, max 0,64 m** (3 seed). Etkisi τ'ya bağlı → gerçek araçta dururken 20–30 dk GPS kaydı ile τ ölç. YOLO kuruldu: görüyor ama direksiyon kötü (68 m vs osm 245 m), hipotezler `carla/README.md`. Ayrıntı ve tablolar `mergen_ws/README.md` "CARLA'da lokalizasyon". Kullanıcı tahminleri: yerel EKF "daha fazla" (kısmen doğru), GPS ekleyince "(b) GPS kadar" (doğru). Kullanıcıya sorulacak: kalibrasyonla hata kaç m'ye iner tahmini (sonuç hazır, önce tahmin iste).
- **03.12.2026 (2):** Kullanıcı "boğuluyorum, her şey her şeye karışıyor" dedi → **teknoloji haritası** (`docs/ogrenme/harita/`). Kural: her teknoloji bir kutuya, üç soru, bir oturumda tek kutu, yan konu park listesine, cevaplar kısa. Repo bir mentöre gösterilecek (README'de "Mentöre not"). osm'nin açılımı bilinmiyor (arkadaşa sorulacak). KTR'de gerçek araç şerit yöntemi **UFLD**, karar BT (`behaviortree_cpp_v3`, Noetic).
- **03.12.2026 (3): ROS 2 dağıtım testi.** Docker kuruldu. Seviye 1 (paketler) + Jazzy portu (seviye 2, 4) bitti; durum `tools/dagitim/README.md`. Kullanıcı bekleyen sorular: Jetson JetPack 6 ise hangi dağıtım kurulumsuz (cevap: Humble); kaptana JetPack + yarışma tarihi sorulacak. Harita notları henüz okutulmadı.
- **04.12.2026:** CARLA otonom waypoint + Lane Follow + RViz izlendi; klavye sürüşü (`manual_control.py`) ~54 s'de segfault (açık, `carla/README.md`). Dağıtım testleri + rapor (yukarıda ⏰).
- **05.12.2026: Visual SLAM başladı (plan, kod yok).** Isaac ROS/cuVSLAM notu haritaya eklendi. Plan `docs/ogrenme/vslam-plan.md`: CARLA (Bee1 ZED2 640×360 15 Hz), önce RTAB-Map. Kullanıcı VSLAM'i şerit takibindeki gibi canlı pencerelerle (CARLA + kamera/nokta penceresi + RViz yolları) görmek istiyor. **Araca direksiyon yanına ekran takılacak**: VSLAM durumu ve takip edilen yol orada izlenecek (ekran donanımı takıma sorulacak). Sıradaki: Aşama 0 (`lokalizasyon-rtabmap.md` okut) → Aşama 1 veri kontrolü. Aşama 3 tahmin sorusu (a/b/c) cevapsız.
- **06.12.2026: İlk VSLAM koşusu** (RTAB-Map stereo, CARLA ucuncutur): görsel odometri 82 m'de son hata 0,13 m (%0,16), kayıp yok; CARLA görüntüsü kusursuz, iyimser. Ayrıntı ve komut: `docs/ogrenme/vslam-plan.md` günlük. Kullanıcı ayrı bir **VSLAM ekranı** istiyor (şimdilik rtabmap_viz; kendi ekranı sırada).
- **06.12.2026 (2): Kokpit.** Kullanıcı sürekli "otonom sür / kendim süreceğim / şerit ekranını aç / VSLAM'i göster" demek zorunda kalıyordu; eski panelde mod açılışta seçiliyordu ve ne çalıştığı belli değildi. `carla/kokpit.sh`: modüller ayrı ayrı aç/kapat + ışık (veri geliyor mu), sürüş modu çalışırken değişir (köprüye `/demetal/surus_modu_istek`, `/demetal/klavye`, `/demetal/arac_sifirla`), klavye köprü içinden (manual_control segfault'u yok), gömülü şerit/VSLAM/kuşbakışı ekranları + canlı hata. Uçtan uca ekransız test edildi (sim → köprü → şerit + VSLAM + EKF + kayıt + rtabmap_viz → rota). Kullanıcı arayüzü henüz kendisi denemedi.
- **06.12.2026 (3): Kokpit sürüm 2.** Kullanıcı: "arkadaşın paneldeki her özellik olsun, görüntü işleme (osm) / waypoint / ikisi birden seçilebilsin, aydınlık, profesyonel, hiç bilmeyen anlasın, pencerelere bölebilirsin". Yeniden yazıldı (`tema.py`, `sayfalar.py`, `senaryo.py`, `kokpit.py`). Köprüye **`hibrit`** modu (açı = w·şerit + (1−w)·rota, şerit güveni düşük / komut yok / 12°'den fazla ayrışma → yalnız rota), çalışırken kumanda/harici, `/demetal/surus_ayar` (hız, şerit payı), `/demetal/surus_durum`; şerit düğümü `/demetal/serit/guven`. Ekransız uçtan uca + gerçek ekranda (RViz gömme, ayrı pencere) test edildi; kullanıcı henüz kendisi denemedi. Eşleme tablosu `carla/README.md`.
- **06.12.2026 (4): Proje taraması planlandı.** Kullanıcı kokpit v2'yi beğendi. Ayrı bir sohbette (Antigravity CLI, Claude modelleri) projeyi baştan sona taratacak. Kurallar: önce bu dosyayı oku; ilk tur **salt okuma** (dosya değiştirme, CARLA/ROS çalıştırma yok); sıra mergen_localization → demetal_lane → carla/kokpit → tools → docs; her bölümde rapor (ne işe yarar, hatalar dosya:satır, ölü kod, belge-kod uyuşmazlığı, "şüpheli" ayrı), bölüm sonunda kullanıcı onayı. Rapor gelirse bulgular kullanıcıyla birlikte geçilecek, düzeltmeye kullanıcı karar verir.
- **Sıradaki:** kullanıcı kokpiti kendisi denesin (Başlarken → Hepsini sırayla aç → Sürüş → Rota + Şerit; Konum ve VSLAM); kullanıcı paneli iki modda denesin (şerit takibi / waypoint ucuncutur); CARLA'da bizim lokalizasyonu bağlamak (köprü bizim araç için IMU/GNSS/teker yayınlamıyor; `sensors: none`); RTK'sız sonuçları kullanıcıyla yorumlamak; stereo VO / RTAB-Map (CARLA görüntüsüyle).
- **Bekleyenler:** GPS kesintisi / bozulma testi (`gps_schedule` hazır), gerçek araçta IMU sapması ve teker yarıçapı kalibrasyonu, gerçek GPS gecikmesinin ölçülmesi ölçümü (+ gerekirse başlangıçta sapma kalibrasyonu), viraj çıkışı yaw sıçraması (muhtemelen ERP + Q düzeltmesiyle gitti, doğrulanmadı), `evo`, stereo VO / RTAB-Map.
- Bu PC (Ubuntu): 22.04, ROS 2 Humble, Gazebo 11, RTX 4070 Laptop. sudo şifreli; apt kurulumlarını kullanıcı yapar.
