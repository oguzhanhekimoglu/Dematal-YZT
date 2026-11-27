# Lokalizasyon + Visual SLAM — 1 Haftalık Yol Haritası

**Hedef tarih:** 28.11.2026 Cumartesi
**Donanım (bilinen):** ZED stereo kamera · Orbbec RGB-D kamera · NVIDIA Jetson
**Kategori:** Özgün Araç (sensör sınırı yok)

---

## 0. Önce cevaplanması gereken 3 donanım sorusu

| Soru | Neden önemli |
|---|---|
| **Hangi Jetson + JetPack sürümü?** (Orin Nano / NX / AGX) | JetPack 6 → Ubuntu 22.04 → **ROS 2 Humble**. JetPack 5 → Ubuntu 20.04 → Foxy. Tüm kurulum buna göre değişir. |
| **Hangi ZED ve hangi Orbbec modeli?** (ZED 2i / X? Gemini 2 / Femto / Astra?) | IMU'su var mı, menzili ne, güneşte çalışır mı? |
| **Araçta GPS/GNSS alıcısı var mı? RTK?** | **Kritik.** Görevler GEOJSON ile **GPS koordinatı** olarak veriliyor. GPS yoksa bu noktaları haritaya bağlamanın yolu yok. Tekerlek enkoderi var mı, onu da sor. |

---

## 1. Büyük resim — otonom aracın tüm yazılımı (1 gün)

Bir otonom araç 5 katmanlı bir döngüdür: **Algılama → Konumlama → Planlama → Karar → Kontrol.**
Ayrıntı: `02-otonom-arac-nasil-yurur.md`. Altyapı tarafı: ROS 2, TF, launch, rosbag, Docker.

**İzle / oku:**
- **Coursera – Self-Driving Cars Specialization (University of Toronto)** → Kurs 1 (genel mimari) ve **Kurs 2 "State Estimation and Localization"** (senin işin tam olarak bu). Ücretsiz izlenebilir (audit).
- **Autoware dokümantasyonu → "Architecture"** sayfası: gerçek bir açık kaynak otonom araç yığını nasıl bölünmüş, gör.
- YouTube: **"Articulated Robotics"** kanalı — ROS 2'yi sıfırdan, pratik.

---

## 2. Temeller — Windows'ta öğrenilebilenler

### 2a. ROS 2 (WSL2 ile)
Windows'ta **WSL2 + Ubuntu 22.04 + ROS 2 Humble** kur. RViz bile çalışır (WSLg). Öğrendiğin her şey Ubuntu'ya birebir taşınır.
- ROS 2 Humble resmi "Beginner: CLI tools" + "Beginner: Client libraries" tutorial'ları
- **TF2** ve **REP-105** (`map → odom → base_link` çerçeve zinciri) — lokalizasyoncunun en temel kavramı
- `ros2 bag record/play`

### 2b. Kamera geometrisi
- Pinhole model, iç parametreler (intrinsics), distorsiyon, stereo derinlik, **dış parametreler (extrinsics)**
- Kamera-IMU kalibrasyonu: **Kalibr** (`github.com/ethz-asl/kalibr`)
- Ara: *"camera calibration OpenCV tutorial"*, *"stereo vision disparity depth"*

### 2c. Visual Odometry / Visual SLAM teorisi
- YouTube: **Cyrill Stachniss** — "Visual SLAM", "Bundle Adjustment", "Loop Closure", "Graph-based SLAM" dersleri (Bonn Üniversitesi). En iyi ücretsiz kaynak.
- Kitap: **"14 Lectures on Visual SLAM"** (Gao Xiang) — İngilizce sürümü `github.com/gaoxiang12/slambook-en`
- Anahtar kavramlar: feature (ORB), eşleştirme, PnP, bundle adjustment, keyframe, **loop closure**, drift, VO vs SLAM farkı
- **Uygulama:** Python + OpenCV ile KITTI veri seti üzerinde basit stereo VO yaz (*"monocular visual odometry python KITTI"* diye ara, onlarca örnek var). 1 günde biter, kavramı oturtur.

### 2d. Sensör füzyonu (Kalman / EKF)
- **"Kalman and Bayesian Filters in Python"** — Roger Labbe, Jupyter notebook (`github.com/rlabbe/Kalman-and-Bayesian-Filters-in-Python`). Windows'ta direkt çalışır. Bölüm 1–8 + EKF bölümü yeter.
- `kalmanfilter.net` — sezgisel anlatım
- GPS → yerel koordinat: **WGS84 → ENU** dönüşümü (*"geodetic to ENU python pymap3d"*)

---

## 3. Araç üzerinde — Ubuntu / Jetson

### 3a. Sürücüler
- **ZED:** ZED SDK (Jetson sürümü) + `github.com/stereolabs/zed-ros2-wrapper`
- **Orbbec:** `github.com/orbbec/OrbbecSDK_ROS2`
- Her ikisini aç, RViz'de görüntü + derinlik + IMU gör, **rosbag kaydı al** (sonraki her şeyi bu kayıtla masada test edersin).

### 3b. Visual SLAM — 3 seçenek (bu sırayla dene)

| Seçenek | Ne | Artı | Eksi |
|---|---|---|---|
| **1. ZED Positional Tracking** | ZED SDK'nın içindeki hazır visual-inertial odometri | Sıfır emek, wrapper'ı açınca `/odom` hazır. **Baseline** olarak ilk gün çalışır. | Kara kutu, ayar sınırlı |
| **2. Isaac ROS Visual SLAM (cuVSLAM)** | NVIDIA'nın GPU hızlandırmalı stereo+IMU SLAM'i | **Jetson için yapıldı**, çok hızlı, ZED destekli | Isaac ROS kurulumu (Docker) biraz uğraştırır |
| **3. RTAB-Map** | Stereo/RGB-D SLAM, loop closure, **önceden çıkarılmış haritada lokalizasyon modu** | ROS 2 desteği çok iyi, Orbbec ile de çalışır, haritayı kaydedip yarışmada tekrar kullanabilirsin | Ağır, parametre çok |

Referans (araştırma amaçlı): **ORB-SLAM3** — makalesini oku, kavram için en iyisi. Ama ROS 2 entegrasyonu zahmetli, ilk hafta için önermiyorum.

**Önerim:** ZED tracking ile başla (çalışan bir şey olsun) → cuVSLAM veya RTAB-Map'e geç → ikisini karşılaştır.

### 3c. Füzyon
- **`robot_localization`** paketi: `ekf_node` (VO + IMU + tekerlek odometrisi) + `navsat_transform_node` (GPS'i ekle).
- Klasik kurulum: **iki EKF** — biri `odom` çerçevesi (sürekli, kaymalı), biri `map` çerçevesi (GPS'li, sıçrayabilir).
- Ara: *"robot_localization dual ekf navsat_transform tutorial"*

### 3d. Ölçme
- **`evo`** aracı (`github.com/MichaelGrupp/evo`) — ATE / RPE hatası, yörünge grafikleri. KTR raporunun 7.2 "Konumlandırma" bölümüne grafik buradan çıkar.

---

## 4. Yarışmaya özel dikkat

- **Tünel (+200):** GPS kesilir → burada visual/LiDAR odometrisi taşır. Tünel karanlıksa kamera zorlanır; IMU füzyonu şart.
- **±1 m tolerans** (görev noktası +30, yolcu +70): RTK'sız GPS ~±1.5 m. Ya RTK, ya da SLAM haritası + GPS füzyonu.
- **GEOJSON:** `[boylam, enlem]` sırası; nokta aracın **ön ucu**, merkezi değil → `base_link` ile ön uç arasındaki ofseti TF'e ekle.
- **Dış ortam:** Orbbec gibi IR tabanlı kameralar güneşte derinlik kaybedebilir → uzak menzil/lokalizasyon için ZED, yakın menzil (park) için Orbbec mantıklı bir paylaşım.

---

## 5. Günlük plan

| Gün | Tarih | İş | Ortam |
|---|---|---|---|
| Paz | 22.11 | Büyük resim (Toronto Kurs 1 özeti, Autoware mimarisi) + WSL2/ROS 2 Humble kurulumu | Windows |
| Pzt | 23.11 | ROS 2 temelleri, **TF2 + REP-105**, rosbag | WSL2 |
| Sal | 24.11 | Kamera modeli + Visual SLAM teorisi (Stachniss), KITTI'de Python VO | Windows |
| Çar | 25.11 | Kalman/EKF (Labbe notebook), WGS84→ENU, `robot_localization` dokümanı | Windows/WSL2 |
| Per | 26.11 | Jetson: ZED + Orbbec sürücüleri, RViz, **rosbag kaydı**, ZED tracking baseline | Ubuntu/Jetson |
| Cum | 27.11 | cuVSLAM veya RTAB-Map + EKF füzyonu, kayıt üzerinde test | Ubuntu/Jetson |
| Cmt | 28.11 | Araçta deneme, `evo` ile hata ölçümü, KTR 7.2 için not/grafik | Araç |

**Cumartesi "bitti" tanımı (önerim):** araçta `map → odom → base_link` TF zinciri yayınlanıyor, VSLAM + IMU füzyonlu odometri çalışıyor, bir tur kaydının `evo` ile ölçülmüş hata grafiği var.
