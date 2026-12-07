# CLAUDE.md — Demetal-YZT Robotaksi / Lokalizasyon

Bu dosya projenin bağlamını taşır. Yeni oturumda önce bunu oku. Kullanıcı hem **Windows** hem **Ubuntu**'da Claude Code kullanıyor; iki makine bu repo üzerinden senkron (son güncelleme: 28.11.2026).

## Proje
- **TEKNOFEST Robotaksi**, takım **Demetal - YZT** (Bursa Uludağ Üni. Yapay Zeka Topluluğu), kategori **Özgün Araç** (kendi aracımız, yapılmış durumda).
- Takımın tezi: **LiDAR yok**, radar + kamera füzyonu.

## Kullanıcı ve görevi
- Kullanıcı **Oğuz Hekimoğlu** (Oğuz; elektronikteki **Oğuzhan Erkuş** başka kişi, karıştırma).
- **Hafta 3'ten (05.12.2026) itibaren görevi: Karar & Kontrol** (5 senaryonun hepsi): karar yapısı, direksiyon + hız kontrolü prototipi, diğer modüllerden gereken girdilerin listesi; çıktı araca hız/direksiyon komutu + aktif sürüş durumu (ROS 2 topic). Önceden lokalizasyon + VSLAM sorumlusuydu; şimdi VSLAM **Kerem**, Lokalizasyon & Global Path **Azra–Enes**, algı (levha/ışık, şerit, stereo engel) **Bera**. **Takımdaki dağılım yalnız öğrenme amaçlı (07.12, kullanıcı): bu repo kullanıcının uçtan uca projesi; algı/planlama/lokalizasyon/karar/kontrol eksikleri burada birlikte kapatılır, kullanıcı her katmana hakim olmak istiyor.** Haftalık görev PDF'leri `docs/takim/haftalik/haftaN/`; sprint öncesi kısa doküman + ekran kaydı istenir. Arayüz taslağı: `docs/takim/haftalik/hafta3/karar_kontrol_arayuz.md`.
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
| `mergen_ws/src/mergen_davranis` | **davranış ağacı** (BehaviorTree.CPP v4, `agaclar/yarisma.xml`, sahte algı, 23 test) |
| `mergen_ws/src/mergen_planlama` | küresel planlama, CARLA'sız (yol grafı JSON / düz) → `/plan` |
| `mergen_ws/src/mergen_kontrol` | Pure Pursuit + hız PID + şerit harmanlama → `/arac/komut`; `gazebo_adaptor.py` |
| `mergen_ws/results/` | test koşularının sonuçları; dizin ve güncellik: `mergen_ws/results/README.md` |
| `docs/ogrenme/harita/` | **Teknoloji haritası** (README: dört kutu, üç soru, T şekli derinlik, park listesi, mentöre not) + konu notları (`algi-serit-osm`, `kontrol-pure-pursuit`, `kontrol-pid`, `planlama-davranis-agaci`, `lokalizasyon-rtabmap`). Yeni öğrenilen teknoloji buraya satır olarak eklenir; konuya kutusunu ve girdi/çıktısını söyleyerek başla |
| `docs/ogrenme/eksikler-plani.md` | **Eksikleri kapatma planı** (07.12.2026): A planlama → B karar doğrulama → C engelden kaçma → D park → E algı → F lokalizasyon → G gerçek araç; adım, "Sen" payı, bitti ölçütü, durum, günlük. **Oturum başında buradan devam et** |
| `docs/ogrenme/vslam-plan.md` | **Visual SLAM planı** (05.12.2026): CARLA + RTAB-Map, 0–8 aşama, sim ekran düzeni, araç ekranı gereksinimi, günlük. Kayıtlar `~/Desktop/Dematal-YZT-arsiv/vslam/` |
| `docs/ogrenme/localization-01.md` | odometri, RTK, IMU, Kalman/EKF/UKF, `robot_localization`, Dual-EKF |
| `docs/ogrenme/localization-02.md` / `.pdf` | ROS 2, TF2, kamera geometrisi, VO/VSLAM, WGS84→ENU, GEOJSON, mimari, `evo` |
| `docs/ogrenme/04-...yol-haritasi.md` | 1 haftalık günlük plan |
| `docs/ogrenme/lokalizasyon_ogrenme_plani.pdf`, `lokalizasyon_anlatimli_rehber.pdf` | aşağıdaki iki Claude Docs belgesinin PDF kopyası |
| `docs/ogrenme/medium/` | Medium yazı serisi. 1. yazı **yayında** ("Otonom Bir Araç Nerede Olduğunu Nasıl Bilir?", medium.com/@ogzhekimoglu): `.md` kaynak, `01-medium-yapistir.html` (Medium'a yapıştırmalık, görsel yerleri işaretli), `gorseller/01-N-*.png/jpg` (yazıdaki sırayla). Sıradaki yazı: Kalman filtresi (RTK'sız gerçek durumu da anlatmalı; 1. yazıdaki 3,6 cm sonucu RTK varsayımlı sim) |
| `docs/takim/raporlar_2026/` | `kritik_tasarim_raporu_KTR.pdf`, simülasyon raporu, sunum, TYF. **Gerçek donanımın kaynağı KTR** |
| `docs/takim/arac_olculeri/` | araç ölçü ve teknik çizim fotoğrafları |
| `docs/ogrenme/01..03` | genel notlar (şartname özeti, otonom araç nasıl yürür, sözlük). **Başka bir proje** (Hazır Araç, eski Gazebo deposu) için yazıldı; "bu depodaki" dediği kod bu repoda yok (dosyaların başında uyarı) |
| `docs/takim/proje_taramasi_2026-12-06.md` | proje taraması Bölüm 1–5, öncelikli bulgu listesi, ne düzeltildi / ne kararda |
| `docs/takim/haftalik/` | haftalık görev dağılımı PDF'leri + bizim haftalık çıktılarımız (Hafta 3: 5 senaryo, Karar & Kontrol arayüz taslağı) |
| `docs/takim/sartnameler/` | 2022–2026 şartnamelerinin metin halleri + `2026_sartname.pdf` |
| `kokpit.sh`, `kokpit/` | **Kokpit** (06.12.2026, sürüm 3; başlat: `./kokpit.sh`): **CARLA / Gazebo seçimi** (Başlarken en üstü). Aydınlık tema, sayfalar (Başlarken, Sürüş, Konum ve VSLAM, Senaryo, Kayıtlar, Sistem, Yardım). Arkadaşın panelinin tüm özellikleri + sürüş modları Dur/Klavye/Kumanda/Rota/Şerit/**Rota + Şerit**/Harici (çalışırken değişir). Arkadaşın paneli 06.12'de kaldırıldı; senaryo düzenleyici dosyaları kokpitte. Gazebo'da: sim, Dur/Klavye/Harici, test sürüşü (`drive_pattern`), EKF (`gazebo_lokalizasyon.launch.py`), kuşbakışı + canlı hata, rosbag, VSLAM (`gazebo_vslam.launch.py` + `stereo_info_fix.py`); Kumanda/Rota/Şerit/Senaryo yalnız CARLA. Ayrıntı `kokpit/README.md` |
| `carla/` | arkadaşın CARLA 0.9.15 Bilişim Vadisi (Gebze) parkuru, **Humble'a uyarlanmış**: `calistir.sh` (köprü), `ros2_ws/` (köprü, waypoint, şerit takibi), `betikler/`. Ayrıntı `carla/README.md`. Kurulum arşivi + arkadaşın videosu `~/Desktop/Dematal-YZT-arsiv/carla/` |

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
- agy'nin Python değişikliklerinden sonra `python3 -m pyflakes` çalıştır (`py_compile` silinmiş import'u yakalamaz; 06.12 köprü `ColorRGBA` ile çöktü).
- ROS parametre tipi: köprüye `gnss_sigma:=0` değil `0.0` (tamsayı/ondalık uyuşmazlığı düğümü öldürür).
- CARLA sunucusu log yazmadan hemen kapanıyorsa `nvidia-smi`'ye bak: "Driver/library version mismatch" = Ubuntu NVIDIA sürücüsünü arka planda güncellemiş (04.12.2026: 580.178 → 580.196), çekirdekte eski modül var. Çözüm: **yeniden başlat**.
- **Testte `timeout ros2 run ...` yalnız `ros2` sarmalayıcısını öldürür, Python düğümü YETİM kalır** (07.12: 16 `geojson_goals` + eski `planlayici` birikti; eski planlayıcının kalıcı `/plan`'ı yeni koşuyu bozdu). Test sonunda düğümleri PID ile kapat (`ps -eo pid,args | awk`), `pkill -f` desenini komut satırına yazma.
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

## Nerede kalındı (özet; sayılar ve tablolar ilgili README'lerde, tam günlük git geçmişinde)
- **26–27.11 · Gazebo lokalizasyonu** (`mergen_ws/README.md`): sim Humble + Gazebo 11'e taşındı; teker odometrisi, yerel EKF, Dual-EKF + GPS, GEOJSON → `map` (`front_tip`), gerçekçi sensör modu (`sensor_model.py`), `evo`. Bulunan kök nedenler: teker teması ERP (kd 100 → 5000), global EKF yön Q 0,06 → 0,001 (yön titremesi = hedefe yaklaşırken yanal sapma), `/clock` 10 → 100 Hz, GPS gecikmesi (`gps_stamp_fix.py`), jiroskop sapması (`imu_bias.py`). **Bu sonuçlar RTK varsayımlı** (global APE ~4 cm); gerçek araç için iyimser. Sonuç klasörleri 06.12'de silindi (git `b5c841f`); dersler `mergen_ws/README.md`'de.
- **28.11 · RTK yok** → plan değişti ("GPS gerçeği"). Gazebo stereo hazırlığı: ZED tek `multicamera` sensörü, abone QoS **reliable** olmalı (best_effort 1280x720'de ~%20 kare kaybı). **Açık hata:** Gazebo ZED camera_info'larında Tx/frame yanlış (ikisinde de Tx = −53,78, frame sol optik). **06.12: `stereo_info_fix.py` düzeltiyor** (sol P[3]=0, sağ −fx·0,12; `/zed2/fix/*`).
- **30.11 · RTK'sız GPS modu** (`NORTK`: beyaz 0,10 m + ilintili 0,55 m/eksen, τ 300 s; `seed`). 3 koşu `results/nortk_20261130/` **kullanıcıyla yorumlanmadı** (önce tahmin iste). Dersler: ROS 2 temel, karar mimarisi, Pure Pursuit. Kalman 1B Adım 1 sorusu (K, x, σ) cevapsız.
- **01.12 · CARLA** (`carla/README.md`): CARLA 0.9.15 kuruldu (`~/carla`, `~/.venvs/carla`); arkadaşın `demetal_lane`'i Humble'a uyarlandı (dingil hesabı düzeltmesi 1,13 → 1,50 m). Rota **ucuncutur** güvenilir; birincitur harita kopukluğunda takılır.
- **03.12 · Bizim lokalizasyon CARLA'da** (`carla_adaptor.py`, `carla_lokalizasyon.launch.py`; `mergen_ws/README.md` "CARLA'da lokalizasyon"): ucuncutur 149 m'de yalnız teker 16,8 m, yerel EKF 1,16 m, global EKF + RTK'sız GPS ort 0,57 m; **start ofset kalibrasyonuyla** (`gps_ofset_kalibrasyon.py`) **ort 0,30 m, max 0,64 m**. Etkisi GPS hatasının τ'suna bağlı → gerçek araçta dururken 20–30 dk GPS kaydıyla τ ölç. Kullanıcıya sorulacak: kalibrasyonla hata kaç m'ye iner (sonuç hazır, önce tahmin). Aynı gün kullanıcı "boğuluyorum" dedi → **teknoloji haritası** (`docs/ogrenme/harita/`; kural: bir oturumda tek kutu, yan konu park listesine, cevaplar kısa). YOLO şerit dedektörü görüyor ama direksiyonu kötü (park).
- **03–04.12 · ROS 2 dağıtım testi ve raporu** (⏰ bölümü).
- **05–06.12 · Visual SLAM** (`docs/ogrenme/vslam-plan.md`): CARLA + RTAB-Map. İlk koşu: stereo görsel odometri 82 m'de son hata 0,13 m (%0,16), kayıp yok; CARLA görüntüsü kusursuz, iyimser. Aşama 3 tahmin sorusu (a/b/c) cevapsız. Araca direksiyon yanına ekran takılacak (donanım takıma sorulacak).
- **06.12 · Kokpit** (şimdi `./kokpit.sh`, ayrıntı `kokpit/README.md`): sürüm 2 — aydınlık, sayfalı, arkadaşın panelinin tüm özellikleri, 7 sürüş modu (yeni **Rota + Şerit**: açı = w·şerit + (1−w)·rota). Kullanıcı beğendi, **kendisi henüz uçtan uca denemedi**; şerit payı sorusu (%0 / %100 / kavşak) cevapsız.
- **06.12 · Temizlik** (kullanıcıyla soru-cevapla): arkadaşın paneli kaldırıldı (kokpitin kullandığı dosyalar kokpite taşındı; eski panel git'te `b355168`), Foxy belgeleri arşive, `docs/ogrenme/01–03`'e "başka proje" uyarısı, RTK'lı sonuçlara uyarı, köprüde eski adlara açıklama, bu dosya sadeleştirildi. **İki simülatör de kalıyor** (Gazebo: hızlı lokalizasyon testleri; CARLA: görüntü, VSLAM, parkur).
- **Proje taraması planlandı:** ayrı sohbette (Antigravity CLI `agy`, Claude modelleri; 06.12'de kuruluyordu). Kurallar: önce bu dosya; ilk tur **salt okuma** (dosya değiştirme, CARLA/ROS çalıştırma yok); sıra `mergen_localization` → `demetal_lane` → `carla/kokpit` → `tools` → `docs`; her bölümde rapor (ne işe yarar, hatalar dosya:satır, ölü kod, belge-kod uyuşmazlığı, "şüpheli" ayrı), bölüm sonunda kullanıcı onayı. Bulgular kullanıcıyla geçilir, düzeltmeye kullanıcı karar verir.
- **06.12 · Proje taraması (bu sohbette) + kokpit sürüm 3.** Tarama: Bölüm 1 (`mergen_localization`) ve 2 (`demetal_lane`) kullanıcıya sunuldu, onay bekliyor; 3–5 (kokpit, tools, docs) kaldı. Önemli bulgular: varsayılan GPS hâlâ RTK (`gps_test`/`goals_test` `0:FIX`), `gps_ofset_kalibrasyon` ref verilmezse (0,0), belgede `gnss_sigma:=0` (0.0 olmalı), osm şerit takibi dingili 2,10 m + ×1,85 (köprü 1,50). İşler `agy` ile (Gemini; agy'deki Claude kotası küçük). Kokpit `kokpit/`'e taşındı, Gazebo eşdeğerliği eklendi; ekransız duman testi geçti (EKF zinciri + TF `map→base_link` 50 Hz; VSLAM VO 10 Hz, camera_info P[3] düzeltildi; kokpit iki modda açılıyor). **Kullanıcı arayüzden henüz denemedi.**

- **06.12 · Davranış ağacı** (`mergen_ws/src/mergen_davranis`, BehaviorTree.CPP v4, `ros-humble-behaviortree-cpp`; ayrıntı paket README): kök ReactiveFallback: Güvenlik > Trafik ışığı > Başlangıç (12 s bekle → yerel EKF'le 2 m/s yön arama → datum gelince global) > Levhalar > Görev (yolcu/geçiş/park; en yakın yaklaşma + fren mesafesi v²/2a). 23 birim testi. Kokpitte Karar kartı, sahte algı düğmeleri, Görevler listesi (gorev_N başına Geçiş/Yolcu, `gorev_turleri`). CARLA tam rota (ucuncutur, kalibrasyonlu): iki durak + kırmızı ışık + park çalıştı; durak GT hatası gorev_1 0,54 m, gorev_2 ileri 0,66 / **yanal 1,45 m** (nokta şerit merkezinin yanında; köprü şerit merkezine oturtuyor). Bulunan kök nedenler: ağaç lokalizasyon hazır olmadan kalkıyordu; yerel EKF kovaryansı (sürüklenme) güvenilirlik ölçüsü değil; ±1 m penceresi kaçınca görev kilitleniyordu; **`*.geojson` `local_x/local_y` UTM 35 gridinde (1,64° dönük, 0,8–1,8 m hata) → rota artık `coordinates`'ten** (gebze.xodr tmerc, datum merkezli = ENU); CARLA aracının ön ucu 1,80 m (2,10 değil; köprü `/demetal/arac_olculeri` yayınlıyor). Analiz (eksikler, şartname benzerliği): algı katmanı yok (`/algi/*` yalnız sahte), DWA/park/dönüş yasağı/gerçek araç arayüzü/UMS yok; CARLA ~%60–65, Gazebo ~%25–30 şartnameye benzer (TAHMIN). **±1 m cevabı şartnamede (07.12): yalnız ileri-geri** (`eksikler-plani.md` B4). **Takıma sor:** KTR'deki YOLO/radar/D* Lite kodları başka repoda mı?
- **06.12 · Ortak modül mimarisi BİTTİ** (kullanıcı istedi: modüller CARLA'nın altına değil, sim bağımsız; adım 1–5). Akış: `mergen_planlama/planlayici` (GEOJSON `coordinates` + yol grafı `haritalar/gebze_yol_grafi.json` (CARLA'dan BİR KEZ `araclar/carla_graf_aktar.py` ile dışa aktarıldı) ya da grafsız düz çizgi → `/plan`, `map`) → `mergen_kontrol/yol_takip` (Pure Pursuit + `surus_kaynagi` rota/serit/hibrit, `/odometry/global` → `/arac/komut` AckermannDriveStamped: açı rad REP-103 + hedef hız) → **adaptör** (CARLA köprüsü yalnız `dur/klavye/kumanda/ortak`; Gazebo `gazebo_adaptor.py` → `/cart`; gerçek araç: VESC+STM32 adaptörü YAZILACAK). Şerit düğümü `/serit/durum` (aci_rad, guven) yayınlar. Durma kararı YALNIZ davranış ağacında (plan son hedefin 3 m ötesine uzar). Kokpitte Rota/Şerit/Rota + Şerit seçilince ağaç da açılır (`tum_gorevler_gecis`): başlangıç sırası (12 s + yön arama) ağaçta. Doğrulama (aynı kod): CARLA ucuncutur ağaç+rota, ağaç+hibrit, rota modu tam tur; Gazebo flat 5 hedef ±1 m içinde (0,23–0,75 m). Testler: 39 pytest + 23 ağaç. osm dingil düzeltildi (06.12 akşam: dingil auto 1,50, ×1,85 yok, bakış arka aksa taşındı) → Rota + Şerit'te şerit kullanılıyor; yalnız Şerit kavşakta güven düşünce güvenli duruyor (rota bilmez). **Açık:** köprüde lockstep kaldırıldı (şerit gecikmesi izlenmeli); kokpit yeni akışı kullanıcı ekrandan denemedi.

- **07.12 · Eksikler planı (D13–D18, agy yazdı, CARLA'da doğrulandı)** (`docs/ogrenme/eksikler-plani.md`): RTK'sız varsayılan, yeniden planlama, dönüş yasağı, `vision_msgs` algı + CARLA ideal algı, ışıkta 0–5 m, şartname toleransı, statik/dinamik engel (yerel planlayıcı), takılma, park (yol sonunda 3 yer, 4/4 teker), şerit ihlali ölçer, otomatik rosbag, tek komut `yarisma.launch.py` + `tools/carla/tam_tur_testi.sh`. Son tam tur: iki durak +70, park tam, ihlal 0. **Kullanıcı kararı (07.12): takımı bekleme, algı/VSLAM/lokalizasyon dahil her şeyi birlikte yap** → sıradaki E1 (ışık + levha algısı).

**Sıradaki:**
0. Kullanıcı kokpiti ekrandan denesin (Rota modu artık lokalizasyon + ağaçla: ~30 s başlangıç normal). Takıma: ±1 m yönü, KTR kodları nerede, gerçek araç adaptörü.
1. Proje taraması BİTTİ: `docs/takim/proje_taramasi_2026-12-06.md` (Bölüm 1–5 + öncelikli liste; bugünkü kodun hataları düzeltildi). Kullanıcı eski bulgulardan hangilerinin düzeltileceğine karar versin (RTK varsayılanı, kalibrasyon (0,0), CARLA klavye odak freni, launch argüman tipleri...).
2. ~~Kokpite simülatör seçimi~~ **yapıldı (06.12, sürüm 3)** → kullanıcı arayüzden denesin (`kokpit/README.md` deneme adımları). Eski not: Başlarken'in en üstünde "Hangi simülatör?". Gazebo modunda: sim aç (`cart_sim.launch.py`, araç dünyayla gelir), klavye → `/cart` (`CartControl`), lokalizasyon `ekf_test`/`gps_test`/`goals_test` (+ `realistic:=true`, NORTK, `gps_schedule`), RViz, rosbag, kuşbakışı + canlı hata. CARLA'ya özgü olanlar (şerit/osm, Rota + Şerit, senaryo, CARLA kaydedici) Gazebo'da gri + "yalnız CARLA". VSLAM Gazebo'da `senaryo2` ister ve camera_info hatası önce düzeltilmeli. Küçük adımlarla: önce sim + klavye + RViz, sonra EKF, sonra kayıt/kuşbakışı. Taramadan sonra yap. **Kullanıcıya sorulacak:** Gazebo'da kokpitten ne yapmak istiyor (elle sürüp EKF izlemek mi, hazır testleri düğmeyle başlatıp sonuç görmek mi)? Sayfa tasarımı buna göre.
3. Kullanıcı kokpiti kendisi denesin (Başlarken → Hepsini sırayla aç → Sürüş → Rota + Şerit; Konum ve VSLAM).
4. RTK'sız sonuçları yorumlamak (`nortk_20261130`, CARLA kalibrasyon tahmini).
5. VSLAM: `vslam-plan.md`'deki sıradaki aşama (RTAB-Map lokalizasyon modu, EKF'e VO hızı, cuVSLAM karşılaştırması).
6. Harita notlarını okutmak (⏰).

**Bekleyenler (çoğu gerçek araç ister):** GPS kesintisi / bozulma testi (`gps_schedule` hazır); gerçek araçta IMU sapması, teker yarıçapı, GPS gecikmesi ve GPS hata τ'su ölçümü; Gazebo camera_info hatası; viraj çıkışı yaw sıçraması (muhtemelen ERP + Q ile gitti, doğrulanmadı); gerçek araç enkoderinden `nav_msgs/Odometry` düğümü.
- Bu PC (Ubuntu): 22.04, ROS 2 Humble, Gazebo 11, RTX 4070 Laptop. sudo şifreli; apt kurulumlarını kullanıcı yapar.
