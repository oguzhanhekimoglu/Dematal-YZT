# demetal-carla: GebzeSim (CARLA 0.9.15) + ROS2 Foxy — Demetal Robotaksi / Beemobs Bee1

## Hızlı başlangıç
```
bash kur.sh            # CARLA (yoksa indirir) + Gebze v3 + araçlar + pip + ros2_ws derlemesi   [--test]
./panel.sh             # sunucu, araç, senaryo, ROS köprüsü, RViz tek pencereden
```
Geri alma: `bash kaldir.sh` (CARLA'yı resmi haline döndürür). Ayrıntı: aşağıda **Kurulum**.

## Klasör yapısı
| Yol | İçerik |
|---|---|
| `kur.sh`, `kaldir.sh` | Tek komutla kurulum / geri alma |
| `panel.sh`, `panel/` | PyQt5 kontrol paneli: `panel.py` (ana pencere), `ortak.py` (yollar, ayarlar, araçlar), `carla_baglanti.py`, `harita.py`; `gorseller/`, `onbellek/` (harita önbelleği) |
| `calistir.sh` | ROS2 başlatıcı (temiz ortam, yalnız Foxy): köprü / `rviz` / `engel` / `can` |
| `sim/` | `sim_baslat.py` (sunucu başlat/durdur, kalite/hava ön ayarı), `ayarlar.json` |
| `ros2_ws/src/` | `demetal_lane` (köprü, şerit, waypoint, kumanda, Bee1 sensörleri, araç profilleri), `bee1_can_carla` + `smart_can_msgs` (CAN emülatörü), `gebze_engel` + `talos_lidar_filter` / `talos_ground_removal` / `talos_obstacle_detector` + `jsk_recognition_msgs` (lidar engel zinciri) |
| `carla_ek/` | CARLA'ya eklenenler: Gebze v3 haritası, pak'siz araç yaması (Demetal + Bee1 + VehicleFactory, md5'li), `python/` (PythonAPI/gebze araçları), v3 belgesi |
| `gereksinimler/` | `pip.txt`, `apt.txt` |
| `araclar/` | `paket_olustur.sh` (kurulum paketi), `pak_ac.py` (UE4 pak açıcı), `arac_gorseli.py`, `izle.py` |
| `senaryolar/` | Panel senaryoları (`*.json`) |
| `veri/` | **Paketlenmez.** `loglar/`, `kayitlar/` (CARLA recorder), `bagler/`, `karsilastirma/`, `test_verisi/`, `goruntu_isleme/` |
| `arsiv/` | **Paketlenmez.** Eski v1/v2 paketleri, dosya yedekleri, `talos_paket/` (gerçek araç konteyner kodu), `kumanda_drive/` |

## Kurulum
Gereksinim: Ubuntu 20.04, NVIDIA sürücü + Vulkan, ROS2 Foxy (`ros-foxy-desktop`), Python 3.8, ~22 GB (CARLA yoksa).
```
bash kur.sh [CARLA_KLASORU] [--pip-atla] [--derleme-atla] [--carla-atla] [--test]
```
1. Resmi CARLA 0.9.15 yoksa indirir (8.4 GB). Varsayılan klasör `$CARLA_ROOT` ya da `~/carla`; başka yere kurulursa `~/carla` bağlantısı açılır.
2. Gebze v3 haritası + GebzeVarlıklar (eski Gebze içeriği silinir).
3. Araçlar **açık dosya** olarak: `vehicle.demetal.robotaksi`, `vehicle.beemobs.bee1`, VehicleFactory (md5 doğrulamalı).
   Resmi Linux CARLA loose-cooked olduğu için gelen `*_P.pak` kullanılmaz (Paks'a pak konursa sunucu açılmaz; bulunursa kenara alınır).
4. `DefaultEngine.ini`: yalnız 4 harita satırı → gebze. `DefaultInput.ini`: fare hassasiyeti 0.07 → 0.014.
5. `PythonAPI/gebze` + Gebze `manual_control.py`.
6. pip paketleri; apt eksikleri için komutu yazar (sudo kullanmaz).
7. `ros2_ws` derlemesi Noetic'siz temiz ortamla (`env -i`), `--symlink-install`.

Üzerine yazılanların ilk hali `<CARLA>/.demetal_yedek/` altında. Pakete girmeyenler (indirilebilir): resmi CARLA, ROS/apt, pip (ultralytics → torch ~2 GB).
Yeni paket: `bash araclar/paket_olustur.sh [SURUM] [CIKTI]` → `demetal_sim_kurulum_<SURUM>.tar.gz` (+ `MD5SUMS`, kur.sh doğrular).

Elle derleme gerekirse: `env -i HOME=$HOME PATH=/usr/bin:/bin bash -c 'source /opt/ros/foxy/setup.bash && cd ros2_ws && colcon build --symlink-install'`
(ROS1 kullanılmıyor; Noetic'li terminalde derlenirse `install/setup.bash` noetic'i zincirler.)

## Sunucu
`python3 sim/sim_baslat.py [--kalite Dusuk|Orta|Yuksek|Epic] [--hava gebze_sabah] [--ekransiz]`, durdurma `--durdur`.
Log: `veri/loglar/carla_<zaman>.log`. Sunucuyu `pkill -f CarlaUE4` ile durdurmayın (çağıran kabuk da eşleşir).

## ROS köprüsü (`./calistir.sh`)
- `carla_bridge`: aracı Gebze start noktasında (`-0.31,1.24,139`) oluşturur, senkron modda tick atar, ön kamerayı
  `/demetal/front_camera/image_raw/compressed`'e yayınlar, `/line` (derece, + = sağ) ile direksiyon, PI ile sabit hız (`target_speed`).
- `lane_follow`: `detector:=osm` (varsayılan; `osm_serit.py` + sim uyarlaması `osm_uyarlama.py`), `yolo` (`best.pt`), `cv` (modelsiz).
- Seçenekler: `host:= port:= vehicle:= spawn:=x,y,yaw target_speed:= lane:=true|false detector:= kp:= show:= control:= rota:= joy_dev:=`
- Topic'ler: `/line`, `/lane_offset`, `/road_center`, `/vehicle_center`, `/demetal/speed`, `/demetal/odom`, `/demetal/harita`, `/demetal/engeller`.
- Araca özgü ayarlar `demetal_lane/arac_profilleri/<araç>.yaml` içinde (Demetal ve Bee1 ayrı dosyalar).

### Kontrol modları (`control:=`)
- `kumanda` (panel varsayılanı): Beemobs kumandası, mantık Drive'daki `beemobs.py` ile birebir (`beemobs_kumanda.py`).
  START kontak, X/1 ileri, A/2 geri, Y/4 el freni çek, B/3 el freni indir, sol çubuk direksiyon motoru (bırakınca düzleşir),
  sağ çubuk yukarı gaz / aşağı fren, SELECT stop. Logitech Dual Action konumsal olarak XInput'a çevrilir. Araç el freni çekili başlar.
- `otonom`: şerit takibi sürer.
- `waypoint rota:=birincitur|ikincitur|ucuncutur`: yalnız rota (`rotalar/<rota>.geojson` → `rota.py` A*, haritadaki kopukluklarda
  ≤15 m / ≤45° atlama) → pure pursuit (Ld = 3 + 0.8·v), virajda `sqrt(1.5/k)` hız sınırı, rota sonunda durur. RViz: `/demetal/rota`,
  `/demetal/rota_hedef`; durum `/demetal/waypoint_durum`.
- `harici`: köprü araca komut basmaz (ör. CAN emülatörü sürer).

### Bee1 (`vehicle:=vehicle.beemobs.bee1`)
`bee1_sensorler.py` gerçek aracın sensör takımını takar (Drive TALOS `extrinsic.txt`, `topic.txt`, `rosparam_dump.yaml`, ZED kaydı); topic adları gerçek araçla aynı:
- ZED2 (640x360, fx=261.62 / FOV 101.46°, 2.87° aşağı, 15 Hz): `/zed2/zed_node/{rgb,left,right}/image_rect_color[/compressed]`, `camera_info`, `depth/depth_registered`, `point_cloud/cloud_registered`, `imu/data[_raw]`
- VLP-16 (16 kanal ±15°, 10 Hz, 0.4–100 m): `/velodyne_points`, `/scan`
- Xsens MTi-680: `/imu/*`, `/filter/*`, `/gnss`, `/pressure`, `/temperature`; `/tf_static` base_link → velodyne, xsens_imu, zed2_*
- Haritanın geoReference'ı UKF datumuyla aynı (40.7903314, 29.50896659). `sensors:=none` kapatır, `lane_camera:=front` eski ön kamera.

Bee1 ek zincirleri (köprü açıkken; panelde Bee1 seçiliyken iki onay kutusu, köprüyle birlikte açılıp kapanır):
- `./calistir.sh engel [rviz:=true]`: `/velodyne_points` → pass/voxel filtre → Patchwork++ zemin → DBSCAN + OBB → `/obstacles` (`/obstacles/markers`, `/poses`).
- `./calistir.sh can`: `bee1_can_carla` — aracı gerçek CAN mesajlarıyla (`/beemobs/AUTONOMOUS_*`, `RC_THRT_DATA`) sürer, geri beslemeleri
  (`/beemobs/FB_*`, `FeedbackSteeringAngle` …) yayınlar. Köprü `control:=harici` ile açılmalı (panel bunu kendisi yapar).

## Panel (`./panel.sh`)
- **▶ Hepsini aç**: sunucu (varsa "yeniden başlat / mevcut olanı kullan" sorar) → senaryo → ROS köprüsü (+ RViz, + Bee1 zincirleri).
  **■ Hepsini kapat**: kayıt → köprü → engeller → sunucu. "Ekransız" işaretliyse CARLA penceresi açılmaz.
- **Araç**: görselli seçim (Demetal / Bee1). **Kontrol**: kumanda / otonom / waypoint + rota / harici.
- **Harita**: sol tık engel koy, sol sürükle taşı, sağ tık sil, Shift+tekerlek / Q-E döndür, B+sol tık başlangıç, sağ sürükle kaydır.
  Kırmızı ok = canlı `hero` araç. Harita `panel/onbellek/`'e yazılır (sunucusuz düzenleme).
- **Senaryo**: `senaryolar/*.json` (araç, başlangıç, hava, hedef hız, engeller); "CARLA'ya uygula" engelleri `role_name=panel_engel` ile oluşturur.
- **Kayıt**: CARLA recorder → `veri/kayitlar/<senaryo>_<zaman>.log`.
- **RViz** sekmesi: gömülü RViz2 (`./calistir.sh rviz`).

## Bilinen durumlar
- Köprü senkron moddayken CARLA'ya **yeni istemci** bağlanması sunucuyu (aralıklı) kilitler: engelleri köprüden önce koyun; başka araçlar köprü kapalıyken bağlansın.
- Köprü SIGINT ile kapanınca senkron modu geri alır; `kill -9` edilirse sunucu senkron modda kalır (async'e elle alın).
- Gebze xodr'unda yolların çoğu birbirine bağlı değil; CARLA GlobalRoutePlanner rota bulamaz (waypoint modu kendi A*'ını kullanır).
- Start yönü **yaw 139** (v3 belgesindeki -41'in 180° tersi).
