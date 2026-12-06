# mergen_ws — TALOS sim (ROS 2 Humble + Gazebo 11)

> **İki simülatör (06.12.2026):** bu Gazebo simi ve `carla/` (CARLA, Bilişim Vadisi) ikisi de kullanılır. Gazebo: hızlı,
> kontrollü lokalizasyon testleri (sonuçların çoğu burada). CARLA: gerçekçi görüntü (VSLAM, şerit), yarışma parkuru.
> ⚠️ Aşağıdaki 26–27.11 sonuçlarının çoğu **RTK varsayımıyla** (GPS ~2 cm); araçta RTK yok (~0,8 m). Hangi sonuç güncel:
> [`results/README.md`](results/README.md).

`talos sim v 0.2` (ROS 1 Noetic) klasörünün ROS 2 portu. Orijinal klasör `~/Desktop/Dematal-YZT-arsiv/talos sim v 0.2`'de (taşınmayan LiDAR scriptleri, `harita`/`cart` modelleri orada; repoya girmez).

## Kurulum (bir kez)
```bash
# Opsiyonel: sadece LiDAR kullanılacaksa
sudo apt install ros-humble-velodyne-description ros-humble-velodyne-gazebo-plugins

cd ~/Desktop/Dematal-YZT/mergen_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install
```

## Çalıştırma
```bash
cd ~/Desktop/Dematal-YZT/mergen_ws && source install/setup.bash
ros2 launch cart_sim cart_sim.launch.py
```
Argümanlar: `gui:=false rviz:=false use_lidar:=true use_depth:=false use_front_camera:=false publish_gt_tf:=false paused:=true`

## Sürüş
- **Gazebo penceresine tıklayıp** tuşu basılı tut: `W` gaz, `S` fren, `A/D` direksiyon, `C/X/Z` ileri/boş/geri vites, `Space` acil fren, `R` bırak.
- Ya da terminalden: `ros2 run cart_sim cart_teleop_key.py`
- Kodla: `/cart` (`cart_sim_msgs/msg/CartControl`: throttle 0..1, brake 0..1, steer -1..1, shift_gears 2=ileri). Komut 0,3 s gelmezse pedallar sıfırlanır, en az 10 Hz yayınla.

## Topic'ler
| Topic | Tip | Hz | Not |
|---|---|---|---|
| `/zed2/left/image_raw`, `/zed2/right/image_raw` (+ `camera_info`) | Image | 30 | 1280x720, HFOV 110°, baseline 0,12 m |
| `/zed2/depth/image_raw`, `/zed2/rgb/image_raw`, `/zed2/point_cloud/cloud_registered` | Image / PointCloud2 | 15 | 640x360 (performans için) |
| `/cart/front_camera/image_raw` | Image | 30 | eski ön kamera |
| `/imu` | Imu | 100 | WT901 benzeri, frame `imu_link` |
| `/gps/fix`, `/gps/vel` | NavSatFix / Vector3Stamped | 10 | Ham Gazebo GPS (σ = 2 cm); **araçta RTK yok** → lokalizasyon launch'ları varsayılan `sensor_model` `0:NORTK` (~0,8 m) ile bozar |
| `/joint_states` | JointState | 100 | teker hızları (enkoder yerine) + direksiyon |
| `/base_pose_ground_truth` | Odometry | 100 | **kusursuz konum**, frame `world` — kıyaslama (evo) için |
| `/cart/center_laser/scan` | PointCloud2 | 10 | sadece `use_lidar:=true` |

## TF
`map →(static, birim) odom →(ground truth) base_link → chassis → sensörler`
- `base_link` = **arka aks ortası, yer seviyesi** (orijinalde şasi orijiniydi).
- Kendi EKF'in `odom→base_link` yayınlayacaksa: `publish_gt_tf:=false`, map→odom'u da başka biri yayınlayacaksa `publish_map_tf:=false`.

## ROS 1 → ROS 2 değişiklikleri
- `cart_control.msg` → ayrı paket `cart_sim_msgs/msg/CartControl`.
- `CartPlugin`: `ros::NodeHandle` → `gazebo_ros::Node`. Fizik aynı.
- URDF → `golf.urdf.xacro`, tüm plugin'ler ROS 2 sözdiziminde.
- Stereo: multicamera yerine iki ayrı kamera sensörü. GPS eklendi. LiDAR opsiyonel.
- senaryo2 pisti dünya dosyasına gömüldü (`worlds/senaryo2.world`).
- `fake_localization` → static TF. `fix_gazebo_cloud.py`, `cloud_transformer` taşınmadı (ROS 2 velodyne plugin'i doğru boyutta bulut veriyor; `cloud_transformer` var olmayan `camera_link`'e bakıyordu).
- Taşınmayanlar: `scripts/` altındaki LiDAR haritalama/kümeleme/D* kodları, joystick `controller`. Gerekirse sonra.

## Karar ve davranış ağacı (`mergen_davranis` paketi)
BehaviorTree.CPP v4 tabanlı yarışma karar düğümü (`davranis_agaci`, 10 Hz, Groot2 port 1667) ve sahte algı aracı (`sahte_algi.py`). Ayrıntılar: [`src/mergen_davranis/README.md`](src/mergen_davranis/README.md).

## Ortak kontrol (`mergen_kontrol` paketi)
Simülatör bağımsız Pure Pursuit (`yol_takip.py`), ortak `HizPID` ve Gazebo adaptörü (`gazebo_adaptor.py`) ile `/odometry/global` üzerinden `/arac/komut` (`ackermann_msgs/AckermannDriveStamped`) sürüşü sağlar; ayrıntılar: [`src/mergen_kontrol/README.md`](src/mergen_kontrol/README.md).

## Küresel planlama (`mergen_planlama` paketi)
CARLA'dan dışa aktarılan yol grafı (`carla_graf_aktar.py` → `gebze_yol_grafi.json`) veya düz çizgi modu (`duz`) ile çalışma anında CARLA'sız çalışan `planlayici.py`, `/fromLL` kalibrasyonu ile EKF `map` çerçevesinde `/plan` yayınlar; ayrıntılar: [`src/mergen_planlama/README.md`](src/mergen_planlama/README.md).

## Lokalizasyon (`mergen_localization` paketi)
| Dosya | Ne yapar |
|---|---|
| `wheel_odometry.py` | `/joint_states` arka teker hızları → `/wheel/odometry` (diferansiyel model, base_link = arka aks). TF yayınlamaz. |
| `launch/gazebo_lokalizasyon.launch.py` | Çalışan `cart_sim`'e bağlanan lokalizasyon (Dual-EKF veya `gps:=false` ile yerel EKF, `realistic`, `gps_schedule`, `seed`, `gps_kalibrasyon`, `degerlendirme`). Kokpitin Gazebo lokalizasyonu bunu çalıştırır. |
| `odom_eval.py` | Bir tahmini ground truth ile karşılaştırır, her saniye hata yazar, `results/eval_<zaman>/` altına TUM yörünge kaydeder (`evo` için). |
| `drive_pattern.py` | Tekrarlanabilir test rotası (hız hedefli, düz → sol → düz → sağ → düz → fren, ~170 m). |
| `config/ekf_odom.yaml` | Yerel EKF: teker vx, vy=0, vyaw + IMU vyaw → `odom→base_link`. |
| `config/dual_ekf.yaml` | Dual-EKF: `ekf_local` (odom→base_link) + `ekf_global` (GPS dahil, map→odom) + `navsat_transform`. |
| `gps_heading.py` | Manyetometre yerine **GPS hareketinden yön**: 15 m düz hatta GPS yönü ile odometri yönünü kıyaslar. Varsayılan `mode:=datum`: araç dururken GPS ortalaması + yön → `navsat_transform` `/datum` servisi (anten ofseti TF'ten çıkarılır). |
| `yaw_rate_check.py` | Yaw hızı kaynaklarını (IMU, teker, EKF, fizik motoru) ground truth ile kıyaslar: dururken bias, hareket hatası, kümülatif yön hatası; CSV kaydeder. |
| `geojson_goals.py` | GEOJSON hedeflerini `navsat_transform` `fromLL` ile `map`'e çevirir (aracın konumuyla **aynı kapı**), `/goals` + `/goals/markers` yayınlar. `[boylam, enlem]` sırası ters girilmişse uyarır. |
| `goal_eval.py` | (sim) Hedefleri aracın gövde çerçevesinde tahmin vs gerçek karşılaştırır; "tahmine göre hedefteyken gerçekte ne kadar uzak" sorusunu cevaplar. |
| `make_test_geojson.py`, `geo_utils.py` | Sim test hedefleri üretir (Gazebo dünyası → `[boylam, enlem]`); WGS84 ↔ ENU dönüşümleri (harici kütüphanesiz). |
| `err_record.py`, `err_analyze.py` | (sim) Hata **zaman serisi**: tahmin, GPS, teker ve GT'yi tam hızda kaydeder; gövde çerçevesinde ileri/yanal/yön hatası, gecikme testi, GPS fazı, yayın hızları. Koşu: `tools/run_err_test.sh <etiket>`. |
| `sensor_model.py` | (sadece sim) **Gerçekçi sensör modu**: GPS her zaman `0:NORTK` (~0,8 m, **RTK'sız varsayılan**) ile `/real/gps/fix`'e bozulur (`0:FIX` yalnız eski RTK sonuçlarıyla karşılaştırma içindir, araçta RTK yok). `realistic:=true` ayrıca `/imu` ve `/joint_states`'e gerçek hatalar ekler (`gps_only:=false`). |
| `imu_bias.py` | Araç **dururken** jiroskop sapmasını ölçüp çıkarır → `/imu/corrected` (EKF'ler bunu okur). Gerçek araçta da çalışır. |
| `gps_stamp_fix.py` | GPS zaman damgasından bilinen sürücü gecikmesini düşer → `/gps/fix_corrected` (navsat, gps_heading). Gerçek araçta da çalışır. |
| `rec_to_tum.py` | `err_record` kaydını `evo`'nun okuduğu TUM dosyalarına çevirir (gt, global, local, wheel, gps). |
| `traj_align.py` | Kayıtlı yörüngeleri rijit hizalayıp gerçek mutlak hatayı verir (`evo_ape -a` gibi). |

```bash
# 1) Sadece tekerlek odometrisi
ros2 launch mergen_localization wheel_odom_test.launch.py
# 2) Teker + IMU EKF (önce: sudo apt install ros-humble-robot-localization)
ros2 launch mergen_localization ekf_test.launch.py
# 3) GPS'li global lokalizasyon (Dual-EKF + navsat_transform; varsayılan GPS 0:NORTK, RTK yok)
ros2 launch mergen_localization gps_test.launch.py            # yaw:=2.0; realistic:=true ile IMU/teker de bozulur
# 3b) Çalışan cart_sim'e bağlanan lokalizasyon (kokpitin Gazebo modülü bunu kullanır)
ros2 launch mergen_localization gazebo_lokalizasyon.launch.py  # gps:=true realistic:=true gps_schedule:=0:NORTK
# sonra: ros2 run mergen_localization traj_align.py results/<klasör> global
# 4) GEOJSON hedefleri (gps_test + geojson_goals + goal_eval; varsayılan GPS 0:NORTK)
ros2 launch mergen_localization goals_test.launch.py gui:=false eval_duration:=88.0
# görsel: Gazebo + lokalizasyon RViz'i (GT gri, global EKF yeşil, yerel mavi, GPS kırmızı, hedefler turuncu)
ros2 launch mergen_localization goals_test.launch.py rviz:=true realistic:=true
# her ikisinde de, ayrı terminalde:
ros2 run mergen_localization drive_pattern.py --ros-args -p use_sim_time:=true
```
Testler `worlds/flat.world` (düz, engelsiz zemin) üzerinde koşar.

### Ölçülen sonuçlar (26.11.2026, düz dünya, drive_pattern)
| Yöntem | Yol | Konum hatası | Yaw hatası | Not |
|---|---|---|---|---|
| Teker odometrisi (sabit gaz, ~40 km/h) | 507 m | 60 m (%12) | ±20° | virajda kayma |
| Teker odometrisi (hız kontrollü, tam gaz kalkış) | 173 m | 19 m (%11) | +11° | kalkışta patinaj: 0,4 s'de 8 m sahte yol |
| Teker odometrisi (hız kontrollü, gaz ≤ 0,4) | 171 m | 10,6 m (%6,2) | −5° | mesafe iyi (~%1,5), yaw koşudan koşuya ±5° kayıyor |
| Teker odometrisi (aynı koşu, EKF ile yan yana) | 171 m | 7,7 m (%4,5) | −0,2° (arada −16°) | koşudan koşuya değişiyor |
| **EKF: teker + IMU yaw hızı** | 171 m | **4,2 m (%2,4)** | +6° | 124 m'ye kadar <1,5 m; sağ viraj çıkışında +4,5° yaw sıçraması (**açık konu**) |

Güncelleme öncesi referans koşu: `results/baseline_pre_upgrade_20261126/`.
Güncelleme sonrası (apt upgrade, 26.11.2026) aynı test: EKF 4,23 m (%2,5), teker 3,62 m (%2,1) → `results/post_upgrade_20261126/`. EKF referansla aynı → güncelleme bir şey bozmadı.
**Açık konu:** bu koşuda EKF tekerden iyi değil ve EKF'in yaw hatası her noktada tekerinkine çok yakın. IMU yaw hızı EKF'e beklenen ağırlıkla girmiyor olabilir → sinyalleri (IMU z, teker ω, GT yaw hızı) yan yana çizip kontrol et.

Ders: tekerden mesafe iyi, **yaw kötü** (iz 1,07 m: teker hızları arasındaki %0,3'lük fark ≈ 1°/s sahte dönüş). Yaw hızı IMU'dan alınmalı → EKF.

### GPS (Dual-EKF) sonuçları — 26.11.2026, düz dünya, 171 m (⚠️ RTK varsayımlı — iyimser)
> **Not:** Aşağıdaki 26–27.11 tabloları RTK (`0:FIX`, ~2 cm) varsayımıyla alındı; gerçek araçta RTK **yok** (~0,8 m `0:NORTK`). Eski sonuçlar yöntem doğrulaması içindir, gerçek araç doğruluğu için iyimserdir.
TF: `map →(ekf_global) odom →(ekf_local) base_link`. Araç başlangıçta ~2 s durur (datum), sonra 15 m düz gidince yön bulunur.

| Sürüm | Başlangıç yönü | θ0 hatası | Hizalamalı mutlak hata ort / max |
|---|---|---|---|
| imu modu, 6 m hat | 2,0 rad | 0,56° | — (hizalamasız 0,84 m) |
| imu modu, 15 m hat | 0 / 2,0 rad | 0,11° / 0,63° | 7,1 cm / 0,41 m — 3,5 cm / 0,44 m |
| **datum modu + anten düzeltmesi** | 0 / 2,0 rad | — | **4,7 cm / 0,14 m — 5,8 cm / 0,18 m** |

Öğrenilenler:
- **Gazebo Classic'in dünya çerçevesi ENU'ya göre 180° dönük** (x = batı, y = güney). Ölçüldü: dönme 179,999°, ölçekler 0,99818 / 1,00113 (WGS84 elipsoidi). Yön tespiti bunu kendisi buluyor (θ0 ≈ +180°).
- `odom_eval`'in **hizalamasız** sayısı global EKF için yanıltıcı: harita çerçevesi GPS gelince kuruluyor ve EKF'in o ana kadarki ~0,5° yaw kaymasını içine alıyor. Gerçek mutlak hata için `traj_align.py` kullan.
- `navsat_transform` UTM modunda **meridyen yakınsamasını kendisi düzeltiyor** (burada −0,92°). `use_local_cartesian: true` Humble 3.5.5'te `publish_filtered_gps` ile **çöküyor** ("MGRS string too short") → kullanma.
- imu modunda harita araç hareket halindeyken kuruluyor; GPS (10 Hz) ile odometri arasındaki zaman farkı 0–0,4 m sabit kayma bırakabiliyor (yaw 0 koşusunda 0,41 m). Datum modu bunu ortadan kaldırıyor. **Gerçek araçta da start'ta birkaç saniye dur.**
- Datum modunda `navsat_transform` datum'u `base_link` konumu sayıyor; anten ofseti çıkarılmazsa harita orijini 0,3 m kayıyor.
- Açık: yerel EKF ilk saniyelerde ~0,1°/s yaw kayıyor (IMU σ = 0,002 rad/s ile beklenenden çok). IMU yaw hızının EKF'e ağırlığını kontrol et.

### IMU → EKF doğrulaması (27.11.2026, `yaw_rate_check.py`, düz dünya, 80 s)
Sonuç: **IMU EKF'e giriyor ve baskın** (EKF yaw hızı IMU'yu birebir izliyor; aboneliği var, uyarı yok). Önceki "EKF tekeri izliyor" şüphesi yanlıştı.
Yerel EKF'in yön kaymasının kaynağı **sim fiziği**: GT'yi konumdan türetince, Gazebo'nun fizik motorunun raporladığı gövde hızı (p3d) ile IMU aynı hatayı taşıyor.

| Evre | IMU hata | p3d (fizik) hata | Teker hata |
|---|---|---|---|
| Dururken | +0,018 °/s | +0,021 °/s | +0,011 °/s |
| Düzlük | +0,077 °/s | +0,074 °/s | +0,039 °/s |
| Sağ viraj | −%1,80 | −%1,84 | −%1,37 |
| Sol viraj | −%0,88 | −%0,89 | −%1,53 |

80 s'de kümülatif yön hatası: IMU +6,5°, EKF +6,3°, teker +0,6° (iki koşu tutarlı).
**Kök neden doğrulandı ve düzeltildi:** teker temas ERP'si. `ERP = dt·kp / (dt·kp + kd)`; teker kp 10⁶, kd 100, zemin kd 1, dt 1 ms → ERP ≈ 0,91. ODE konumu her adımda sert düzeltiyor, bu düzeltme raporlanan gövde hızına girmiyor. Teker `kd` değeri değiştirilerek (`golf.urdf.xacro`, `tools/run_yaw_check.sh`):

| Teker kd (ERP) | IMU kümülatif yön hatası (80 s) | EKF kümülatif | Virajda ölçek hatası (sağ/sol) | Hareket std |
|---|---|---|---|---|
| 100 (0,91), eski | +6,5° | +6,3° | −%1,80 / −%0,88 | 0,69 °/s |
| 1000 (0,50) | +1,8° | +1,4° | −%0,82 / −%0,47 | 0,38 °/s |
| **5000 (0,17), yeni varsayılan** | **+0,28° / +0,12°** (2 koşu) | **+0,09° / −0,29°** | **−%0,08 / −%0,06** | 0,16 °/s |

Duran araçtaki artefaktlar da azaldı: sahte dikey hız −0,38 → −0,06 m/s, sahte pitch hızı −0,079 → −0,017 rad/s.
Regresyon (GPS testi, yaw 2,0): global EKF hizalamalı ort 3,1 cm / max 0,10 m (değişmedi); **yerel EKF 171 m sonunda 3,76 → 0,82 m** (hizalamasız). Ham veri: `results/imu_erp_deney_20261127/`, `results/gps_erp017_yaw2/`.
**Not:** 27.11 öncesi tüm sonuçlar (teker, yerel EKF tabloları) eski temas ayarıyla alındı; yenileriyle doğrudan karşılaştırma.

### GEOJSON hedefleri (27.11.2026, `goals_test.launch.py`, düz dünya, 5 hedef, 2 koşu)
`front_tip` artık URDF'te gerçek bir TF çerçevesi: sim aracında `base_link`'ten **2,082 m** ileride (`chassis.dae` mesh'inden ölçüldü). Gerçek araçta metreyle ölçülüp `golf.urdf.xacro`'daki `front_tip_x`'e yazılacak.

| Ölçü | Sonuç (2 koşu) |
|---|---|
| Gövde çerçevesinde hedef hatası, araç hedefin yanındayken | ≤ 0,08 m (ileri/geri ve yanal) |
| Hedefe 5 m'den yaklaşırken en kötü an | 0,14–0,46 m |
| "Tahmine göre hedefteyken gerçekte uzaklık" | 0,11–0,39 m, 5/5 hedef ±1 m içinde |

- Son satır büyük ölçüde rota farkı: hedefler eski bir koşunun rotasından alındı, `drive_pattern` hedefe gitmiyor, yanından geçiyor. Tahmin–gerçek farkı ≤ 0,05 m.
- Yaklaşırken anlık sapmalar (0,14–0,46 m) **çözüldü**, bkz. aşağıdaki bölüm (yön titremesi; düzeltmeden sonra 0,06–0,13 m).
- `[boylam, enlem]` sırası ters girilince `geojson_goals` hatayı yakalıyor ("araca 6251 km uzak → SIRA TERS olabilir").

### Yaklaşırken anlık sapma: kök neden (27.11.2026, `err_record.py` + `err_analyze.py`)
Hata tam hızda kaydedilip gövde çerçevesinde zaman serisi olarak incelendi (`results/err_20261127/`, 06.12'de silindi: RTK varsayımlı).

1. **Gecikme değil.** Tahmin(t) en iyi GT(t + 0 ms) ile örtüşüyor; ileri/geri hata hızla orantılı değil. GPS fazına göre (son ölçümden beri geçen süre) hata değişmiyor.
2. **Sim saati 10 Hz'di.** `gazebo_ros_init` `/clock`'u varsayılan 10 Hz yayınlıyor; EKF'in 50 Hz döngüsü dahil sim saatli tüm zamanlayıcılar 10 Hz'e kilitliydi. `cart_sim/config/gazebo_params.yaml` ile `publish_rate: 100` → EKF artık 50 Hz. (Konum hatasına etkisi küçük; ama kontrolcü testleri için önemli.)
3. **Asıl neden: global EKF'in yön titremesi.** Yön hatası std 1,1° (GPS'siz yerel EKF'te 0,25°). Yön süreç gürültüsü 0,06 iken filtre yönüne güvenmiyor; her GPS ölçümü (2 cm gürültü, 4,6 m/s'de iki ölçüm arası 46 cm) yönü 2–4° çekiyor. Konum hatası küçük kalıyor (~3 cm), ama hedefe `d` metre kala gövde çerçevesindeki hedef vektörü `(d + front_tip) · Δψ` kadar yana kayıyor: 5 m'de 2,4° → 0,29 m. Görülen "anlık sapma" buydu.

**Düzeltme:** `ekf_global` yön süreç gürültüsü 0,06 → **0,001**. `robot_localization` jiroskop sapmasını tahmin etmediği için sim IMU'suna geçici 0,29°/s sapma eklenerek de denendi:

| Yön Q | Jiroskop | Yön hatası ort / std | Hedefe 5 m'den yaklaşırken en kötü | Konum (ileri/yanal std) |
|---|---|---|---|---|
| 0,06 (eski) | kusursuz | −0,06° / 1,11° | 0,21–0,32 m | 3,2 / 2,3 cm |
| 0,0001 | kusursuz | +0,01° / 0,25° | 0,07–0,08 m | 3,4 / 1,9 cm |
| **0,001** | kusursuz | +0,07° / 0,23° | **0,06–0,13 m** | 3,3 / 1,9 cm |
| 0,06 | 0,29°/s sapma | +0,16° / 1,09° | 0,14–0,33 m | 4,7 / 2,4 cm |
| 0,0001 | 0,29°/s sapma | **+1,55°** / 0,74° | 0,14–0,32 m | 4,0 / 2,1 cm |
| **0,001** | 0,29°/s sapma | +0,54° / 0,32° | **0,08–0,14 m** | 4,0 / 2,2 cm |

Çok düşük Q sapmayı düzeltemiyor, yüksek Q titriyor; 0,001 iki durumda da en iyisi. **Gerçek araçta:** WT901'in dururken jiroskop sapması ölçülmeli; büyükse başlangıçta (datum beklerken) sapma kalibrasyonu eklenip Q yeniden ayarlanmalı. 27.11 öncesi GPS tabloları 10 Hz saat ve Q 0,06 ile.

### evo ile 5 koşu (27.11.2026, son ayarlar: kd 5000, `/clock` 100 Hz, global yön Q 0,001)
Koşu: `tools/run_err_test.sh evo_20261127/kosuN` (×5), rapor: `tools/evo_report.sh mergen_ws/results/evo_20261127`.
Çıktı (06.12'de silindi, RTK varsayımlı; git: `b5c841f`) `results/evo_20261127/evo/`: `ozet.txt`, kosu başına tablolar (`tablo_*.csv`), evo sonuç zip'leri, grafikler (`yorunge_trajectories.png`, `ape_global_map.png`, …). `evo` ayrı virtualenv'de: `~/.venvs/evo` (kurulum `setup/install_ubuntu.sh`'de).

| Kaynak | APE RMSE (5 koşu ort ± std) | APE max (en kötü koşu) | RPE 10 m RMSE |
|---|---|---|---|
| **Global EKF (GPS + teker + IMU)** | **0,036 ± 0,006 m** | 0,20 m | 0,061 m |
| Ham GPS ölçümü (`/odometry/gps`) | 0,030 ± 0,001 m | 0,09 m | — |
| Yerel EKF (teker + IMU) | 0,32 ± 0,03 m | 0,49 m | 0,098 m |
| Sadece teker | 3,6 ± 3,0 m | 10,0 m | 0,138 m |

- Global/GPS: SE(3) Umeyama hizalamalı (`-a`, map ≠ Gazebo dünyası). Yerel/teker: başlangıca hizalı (`--align_origin`), kayma hata sayılır.
- **Global EKF, ham GPS'ten konumda daha iyi değil.** Sim GPS'i 2 cm beyaz gürültü, gerçek RTK'dan iyimser. EKF'in kazancı konum değil: 50 Hz çıktı, yön, GPS kesintisinde köprü. Bunu ölçmek GPS kesintisi testinin işi.
- **Sadece teker iki gruba ayrılıyor:** 3 koşuda 1,4 m, 2 koşuda 6,7–7,2 m. Teker yönü koşudan koşuya rastgele kayıyor (26.11'deki bulgu); IMU'nun gerekliliğinin kanıtı. Yerel EKF'te bu yayılma yok (±3 cm).
- Global hatanın en büyük olduğu yer (~0,13–0,20 m): ilk döngüden çıkıp çapraz düzlüğe girilen kısım.

### Gerçekçi sensör modu (27.11.2026, `realistic:=true`)
Sim sensörleri neredeyse kusursuz; sonuçlar iyimser çıkıyordu. `sensor_model.py` tahmini (veri sayfası / tipik) hatalar ekler. Gerçek ölçüler gelince sadece parametreleri değişir:

| Sensör | Eklenen hata (varsayılan) |
|---|---|
| IMU (WT901) | jiroskop z sapması 0,29°/s + yavaş kayma, ölçek %0,5, gürültü 0,003 rad/s |
| Teker / enkoder | yarıçap hatası sol %0,5, sağ %0,2; 2000 PPR nicemleme |
| GPS (ZED-F9P) | durum tablosu FIX (~2 cm) / FLOAT (~0,3 m) / SINGLE (~1,5 m) / NONE; **ilintili** (yavaş kayan) hata + beyaz gürültü; gerçekçi kovaryans; sürücü gecikmesi 50 ms (mesaj geldiği an damgalanır) |

Gerçekçi mod iki gerçek sorunu ortaya çıkardı; ikisi için de gerçek araçta da çalışacak düğüm yazıldı:
1. **GPS gecikmesi:** ölçüm 45 ms eski damgalanıyor → global EKF aracı sürekli 16 cm geride sanıyor (hedeflerde ileri/geri +0,27–0,36 m). Düzeltme: `gps_stamp_fix.py` (damga − gecikme) + `ekf_global` `smooth_lagged_data: true`, `history_length: 1.0`.
2. **Jiroskop sapması:** GPS'siz yerel EKF'in yönü 90 s'de ~10° kayıyor. Düzeltme: `imu_bias.py` (her duruşta sapmayı ölç, ölçüm ~0,30°/s, gerçek 0,29°/s).

| (`evo`, 171 m rota) | Düzeltmesiz (1 koşu) | **Düzeltmeli (3 koşu)** | Kusursuz sensör (5 koşu) |
|---|---|---|---|
| Global EKF APE RMSE | 0,152 m (max 0,33) | **0,043 ± 0,002 m** (max 0,20) | 0,036 m |
| Global EKF ileri/geri hata ort. | −0,160 m | **+0,000 ± 0,01 m** | −0,011 m |
| Global yön hatası std | 0,99° | **0,32–0,46°** | 0,23° |
| Yerel EKF (GPS'siz) APE RMSE | 11,5 m | **1,19 ± 0,48 m** | 0,32 m |
| Sadece teker APE RMSE | 16,1 m | 15,2 ± 0,9 m | 3,6 m |
| Hedefe yaklaşırken en kötü (5 m içinde) | 0,24–0,36 m | **0,07–0,14 m** | 0,06–0,13 m |
| Hedefler ±1 m içinde | 5/5 | 5/5 (×3) | 5/5 |

- Düzeltmeler kusursuz modda da zincirde (`imu_bias` sapmayı ~0 ölçüyor, gecikme 0); gerileme yok (kontrol koşusu: global APE 0,031 m).
- Sadece teker gerçekçi modda 15 m: sol–sağ %0,3 yarıçap farkı düzde sahte dönüş üretiyor. Gerçek araçta teker yarıçapları ayrı ayrı kalibre edilmeli (100 m düz yol).
- `goal_eval.py` hatası düzeltildi: tahmin bazen GT'den 1 ms önce geliyor ve koşunun tamamında eşleşme kayboluyordu ("veri yok"). Artık tahminler GT gelene kadar bekletiliyor.
- Koşu: `tools/run_err_test.sh <etiket> realistic:=true [gps_schedule:=0:NORTK,60:NONE,75:NORTK]` (varsayılan RTK'sız `0:NORTK`; `0:FIX` yalnız eski RTK karşılaştırması içindir, aracımızda RTK yok). Eski RTK varsayımlı `results/gercekci_20261127/` (06.12'de silindi; git: `b5c841f`) gerçek araç için iyimserdir.

### CARLA'da lokalizasyon (03.12.2026, Bilişim Vadisi `ucuncutur`, 149 m, gerçekçi sensör)
Zincir Gazebo ile aynı düğümler: `carla_lokalizasyon.launch.py` + adaptör köprü (`carla/calistir.sh control:=dur lane:=false sensors:=bee1 publish_tf:=false gnss_sigma:=0.0 gnss_hz:=10.0`) + ortak sürüş zinciri (`geojson_goals.py` + `mergen_kontrol/ortak_kontrol.launch.py sim:=carla` + `mergen_davranis/davranis_agaci.launch.py sim:=carla uygulayici:=ortak tum_gorevler_gecis:=true`). Başlangıç beklemesi (≥ 12 s) ve 15 m yön arama artık köprüde değil `mergen_davranis` (`Baslangic` dalı) içindedir.
`carla_adaptor.py` köprünün kusursuz hızından sanal arka teker enkoderi üretir (patinaj yok); hataları `sensor_model.py` ekler. GPS: CARLA `/gnss` (gürültüsüz) → `sensor_model` NORTK (~0,8 m ilintili + 50 ms). Test: `tools/carla/lok_toplu.sh`.

**Önce saat:** köprü duvar saatiyle damgalıyordu; sim 0,91× hızda koşunca hız×dt **%10 fazla yol** veriyordu. Köprü artık `/clock` + sim saati damgası (fark %0,3).

| Kaynak | Sonuç (mutlak, hizalamasız) |
|---|---|
| Yalnız teker | son 16,8 m, yön −23° (sol/sağ yarıçap farkı = sürekli dönüş) |
| Yerel EKF (IMU + teker) | son 1,16 m (%0,8), max 1,74 m. IMU 14× iyileştiriyor |
| Global EKF + RTK'sız GPS, **kalibrasyonsuz** (3 seed) | ort **0,57 m**, %95 0,78, max 1,08, ±1 m içinde %96 |
| Global EKF + RTK'sız GPS, **start kalibrasyonlu** (3 seed) | ort **0,30 m**, %95 0,46, max 0,64, ±1 m içinde %100 |

Koşu koşu (`tools/carla/kal_analiz.py mergen_ws/results/carla_gps_kal_20261203`):
| seed | ham GPS ort | EKF kalibrasyonsuz ort / kayma | EKF kalibrasyonlu ort / kayma | start'ta ölçülen GPS kayması |
|---|---|---|---|---|
| 1 | 0,45–0,51 | 0,53 / 0,52 | 0,47 / 0,45 | 0,93 m |
| 2 | 0,49–0,55 | 0,36 / 0,32 | 0,22 / 0,06 | 0,50 m |
| 3 | 0,87–1,33 | 0,80 / 0,75 | 0,20 / 0,13 | 1,06 m |

Öğrenilenler:
- **Kalman rastgele hatayı siler, ilintili kaymayı silemez:** kalibrasyonsuz EKF'in ortalama kayması GPS'inkine kilitli (ilk koşu: EKF −0,56/−0,64, GPS −0,45/−0,58 m).
- **Start kalibrasyonu** (`gps_ofset_kalibrasyon.py`, `gps_kalibrasyon:=true`): araç dururken GPS'i bilinen noktaya göre ölç, çıkar. Ortalama hatayı yarıya indirdi. Etkisi kaymanın ne kadar hızlı değiştiğine bağlı: seed 1'de bir dakikada kayma 0,45 m değişmiş (model τ = 300 s). **Gerçek araçta τ ölçülmeli** (dururken 20–30 dk GPS kaydı) ve **start koordinatı verilmeli/ölçülmeli** (açık soru 3); referans ANTEN konumu olmalı.
- Aynı seed farklı zamanlamada farklı GPS hatası üretiyor (start beklemesi 8 → 12 s: seed 1 EKF 0,87 → 0,53 m). Tek koşudan sonuç çıkarma.
- Sınırlar: sanal enkoderde patinaj yok; sensörler en fazla 20 Hz (sim adımı); referans nokta simde kusursuz.

## Bilinen sorunlar
- **Gazebo, sabit eklemli link'leri birleştirirken sensörün `<pose>` etiketini eziyor.** Bu yüzden her sensör kendi link'ine bağlı. Yeni sensör eklerken de `<pose>` kullanma, link aç.
- Araç dururken `/base_pose_ground_truth` dikey hız ≈ −0,06 m/s, `/imu` pitch hızı ≈ −0,017 rad/s (ODE temas artefaktı; 27.11'deki kd düzeltmesinden önce −0,38 / −0,08 idi). EKF'e IMU'dan sadece yaw hızı ver.
- IMU montajı orijinal dosyadaki gibi (şasiye göre 1,1,1). Gerçek ölçü gelince düzelt.
- Dünya koordinatı (`spherical_coordinates`) orijinal Prius demosundan (Fransa). Yarışma pistinin enlem/boylamı gelince güncelle.
- Tam gazda kalkışta arka tekerler patinaj yapıyor; teker odometrisi bunu gerçek hareket sanıyor. Test sürücüsünde gaz 0,4 ile sınırlı.
