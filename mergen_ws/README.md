# mergen_ws — TALOS sim (ROS 2 Humble + Gazebo 11)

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
| `/gps/fix`, `/gps/vel` | NavSatFix / Vector3Stamped | 10 | RTK benzeri (σ = 2 cm) |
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

## Lokalizasyon (`mergen_localization` paketi)
| Dosya | Ne yapar |
|---|---|
| `wheel_odometry.py` | `/joint_states` arka teker hızları → `/wheel/odometry` (diferansiyel model, base_link = arka aks). TF yayınlamaz. |
| `odom_eval.py` | Bir tahmini ground truth ile karşılaştırır, her saniye hata yazar, `results/eval_<zaman>/` altına TUM yörünge kaydeder (`evo` için). |
| `drive_pattern.py` | Tekrarlanabilir test rotası (hız hedefli, düz → sol → düz → sağ → düz → fren, ~170 m). |
| `config/ekf_odom.yaml` | Yerel EKF: teker vx, vy=0, vyaw + IMU vyaw → `odom→base_link`. |
| `config/dual_ekf.yaml` | Dual-EKF: `ekf_local` (odom→base_link) + `ekf_global` (GPS dahil, map→odom) + `navsat_transform`. |
| `gps_heading.py` | Manyetometre yerine **GPS hareketinden yön**: 15 m düz hatta GPS yönü ile odometri yönünü kıyaslar. Varsayılan `mode:=datum`: araç dururken GPS ortalaması + yön → `navsat_transform` `/datum` servisi (anten ofseti TF'ten çıkarılır). |
| `yaw_rate_check.py` | Yaw hızı kaynaklarını (IMU, teker, EKF, fizik motoru) ground truth ile kıyaslar: dururken bias, hareket hatası, kümülatif yön hatası; CSV kaydeder. |
| `traj_align.py` | Kayıtlı yörüngeleri rijit hizalayıp gerçek mutlak hatayı verir (`evo_ape -a` gibi). |

```bash
# 1) Sadece tekerlek odometrisi
ros2 launch mergen_localization wheel_odom_test.launch.py
# 2) Teker + IMU EKF (önce: sudo apt install ros-humble-robot-localization)
ros2 launch mergen_localization ekf_test.launch.py
# 3) GPS'li global lokalizasyon (Dual-EKF + navsat_transform)
ros2 launch mergen_localization gps_test.launch.py            # yaw:=2.0 ile başka başlangıç yönü
# sonra: ros2 run mergen_localization traj_align.py results/<klasör> global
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

### GPS (Dual-EKF) sonuçları — 26.11.2026, düz dünya, 171 m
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

## Bilinen sorunlar
- **Gazebo, sabit eklemli link'leri birleştirirken sensörün `<pose>` etiketini eziyor.** Bu yüzden her sensör kendi link'ine bağlı. Yeni sensör eklerken de `<pose>` kullanma, link aç.
- Araç dururken `/base_pose_ground_truth` dikey hız ≈ −0,06 m/s, `/imu` pitch hızı ≈ −0,017 rad/s (ODE temas artefaktı; 27.11'deki kd düzeltmesinden önce −0,38 / −0,08 idi). EKF'e IMU'dan sadece yaw hızı ver.
- IMU montajı orijinal dosyadaki gibi (şasiye göre 1,1,1). Gerçek ölçü gelince düzelt.
- Dünya koordinatı (`spherical_coordinates`) orijinal Prius demosundan (Fransa). Yarışma pistinin enlem/boylamı gelince güncelle.
- Tam gazda kalkışta arka tekerler patinaj yapıyor; teker odometrisi bunu gerçek hareket sanıyor. Test sürücüsünde gaz 0,4 ile sınırlı.
