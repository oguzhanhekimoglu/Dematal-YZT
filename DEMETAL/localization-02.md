# Lokalizasyon Çalışma Notları — 02

`localization-01.md` sensörleri (odometri, RTK-GPS, IMU) ve füzyonu (Kalman, EKF, `robot_localization`, Dual-EKF) anlatıyordu. Bu dosya geri kalan her şeyi, **bizim araca göre** sırayla anlatır:

| # | Konu | Neden lazım |
|---|---|---|
| 0 | Büyük resim: lokalizasyon kime ne verir? | İşinin sınırını bil |
| 1 | ROS 2 temelleri (sadece lokalizasyoncunun ihtiyacı) | Her şey topic + mesaj |
| 2 | Koordinat sistemleri ve TF2 (REP-103 / REP-105) | Lokalizasyonun omurgası |
| 3 | Kamera geometrisi ve stereo derinlik | VSLAM'in temeli |
| 4 | Visual Odometry → Visual SLAM | Senin asıl görevin |
| 5 | Bizim araçtaki 3 VSLAM seçeneği (ZED / cuVSLAM / RTAB-Map) | Neyi kuracağız |
| 6 | GPS'i haritaya bağlamak (WGS84 → ENU, GEOJSON, heading) | Görev noktaları ±1 m |
| 7 | Bizim aracın tam lokalizasyon mimarisi | Hepsi bir arada |
| 8 | Ölçmek: `evo`, ATE/RPE | "Çalışıyor" demenin kanıtı |
| 9 | Sahada kontrol listesi + kendini test et | Cumartesi |

> **Bizim donanım:** Jetson Orin Nano 8GB · ZED stereo kamera · Orbbec Gemini 336 · WitMotion WT901 IMU · u-blox ZED-F9P RTK-GPS · Omron 2000 PPR enkoder (STM32) · VESC · TI AWR1843 radar.
> Dikkat: "ZED" iki ayrı şey — **ZED kamera** (Stereolabs) ve **ZED-F9P** (u-blox GPS çipi). Karıştırma.

---

## 0. Büyük Resim — Lokalizasyon Kime Ne Verir?

Otonom araç bir döngüdür:

```text
Algılama ──► LOKALİZASYON ──► Planlama ──► Karar ──► Kontrol ──► (araç hareket eder) ──┐
   ▲                                                                                   │
   └───────────────────────────────────────────────────────────────────────────────────┘
```

Lokalizasyon tek bir soruya cevap verir: **"Şu an tam olarak neredeyim ve hangi yöne bakıyorum?"**
Cevap 3 sayıdır (düz zeminde): **`x`, `y`, `yaw` (yön açısı)** + bunların ne kadar güvenilir olduğu (**kovaryans**).

Senin çıktını kim kullanır?

| Kullanıcı | Ne ister | Hangi çerçeveden |
|---|---|---|
| **Kontrolcü** (Pure Pursuit, direksiyon) | Pürüzsüz, sıçramayan konum + hız | `odom → base_link` |
| **Planlayıcı** (D* Lite / Hybrid A*) | Haritadaki mutlak konum | `map → base_link` |
| **Görev yöneticisi** | "Görev noktasına / yolcu durağına geldim mi?" (±1 m) | `map` (GPS'e bağlı) |
| **Algılama** | Engeli haritaya doğru yere koymak | TF ağacının tamamı |

> **Senin işin bitti** demek: bu dört kullanıcı ihtiyacı olan veriyi doğru çerçevede, doğru zamanda alıyor demektir.

---

## 1. ROS 2 Temelleri (Lokalizasyoncu Paketi)

### 1.1. 5 kavram

- **Node (düğüm):** Tek bir iş yapan program. Örn: `zed_node` (kamera sürücüsü), `ekf_node` (füzyon).
- **Topic (konu):** Düğümlerin veri yayınladığı "radyo kanalı". Örn: `/imu/data`.
- **Message (mesaj):** Kanalda akan verinin tipi. Örn: `sensor_msgs/msg/Imu`.
- **Parameter:** Düğümün ayarları (genelde bir YAML dosyasından).
- **Launch dosyası:** Birçok düğümü ayarlarıyla birlikte tek komutla başlatan dosya.

### 1.2. Senin hayatındaki mesaj tipleri

| Mesaj | Kim yayınlar | İçinde ne var |
|---|---|---|
| `sensor_msgs/Imu` | WT901, ZED kamera | yönelim (quaternion), açısal hız, ivme + kovaryansları |
| `sensor_msgs/NavSatFix` | ZED-F9P sürücüsü | enlem, boylam, yükseklik, **status** (fix tipi), kovaryans |
| `nav_msgs/Odometry` | tekerlek, ZED, EKF | **pose** (x,y,yaw) + **twist** (vx, ωz) + kovaryanslar |
| `sensor_msgs/Image` + `CameraInfo` | kameralar | görüntü + kalibrasyon (fx, fy, cx, cy, distorsiyon) |
| `sensor_msgs/PointCloud2` | ZED, Orbbec | 3B nokta bulutu |
| `tf2_msgs/TFMessage` (`/tf`, `/tf_static`) | herkes | çerçeveler arası dönüşümler |

Her mesajın başında **`header`** vardır:
- `header.stamp` → verinin **ölçüldüğü an** (yayınlandığı an değil!)
- `header.frame_id` → verinin **hangi çerçevede** olduğu (örn. `imu_link`)

> Bu iki alan yanlışsa füzyon sessizce bozulur. Hata mesajı bile görmeyebilirsin.

### 1.3. Her gün kullanacağın komutlar

```bash
ros2 topic list                       # hangi topic'ler var
ros2 topic echo /imu/data             # içeriği göster
ros2 topic hz /imu/data               # kaç Hz geliyor (100 olmalı)
ros2 topic info -v /odom              # kim yayınlıyor, kim dinliyor, QoS ne
ros2 run tf2_ros tf2_echo map base_link   # iki çerçeve arası anlık dönüşüm
ros2 run tf2_tools view_frames        # TF ağacını PDF olarak çiz
ros2 bag record -a -o tur1            # her şeyi kaydet
ros2 bag play tur1                    # kaydı masada tekrar oynat
rviz2                                 # görselleştir
```

### 1.4. Rosbag neden hayat kurtarır?

Araçla pistte 5 dakikalık bir tur at, `ros2 bag record` ile **tüm sensörleri** kaydet. Artık o turu masada yüzlerce kez tekrar oynatıp EKF ayarlarını, VSLAM parametrelerini değiştirip deneyebilirsin. **Araç olmadan çalışmanın tek yolu budur.**

> Oynatırken `use_sim_time:=true` ve `ros2 bag play --clock` kullan; yoksa düğümler bilgisayarın saatini kullanır, kaydın saatini değil → TF "geçmişten veri" hataları alırsın.

### 1.5. QoS (kısa)
Sensör topic'leri genelde **Best Effort** yayınlanır (kayıp olsa da en tazesi gelsin). Dinleyen düğüm **Reliable** isterse bağlantı kurulmaz ve veri hiç gelmez — hata da vermez. `ros2 topic info -v` ile ikisini karşılaştır.

---

## 2. Koordinat Sistemleri ve TF2 — Lokalizasyonun Omurgası

### 2.1. Neden bu kadar önemli?

Her sensör dünyayı **kendi gözünden** görür. Kamera "engel 3 m önümde" der — ama kamera aracın merkezinde değil, ön camda, 1.2 m yukarıda. GPS anteni tavanda. IMU şasinin ortasında. Hepsinin söylediğini **tek bir ortak dile** çevirmek gerekir. Bu dil **TF ağacıdır**.

### 2.2. REP-103: Eksen kuralları (ezberle)

**Araç gövdesi (`base_link`):**
- **X = ileri**, **Y = sol**, **Z = yukarı** (sağ el kuralı)
- Yaw pozitif = **sola dönüş** (saat yönünün tersi)

**Dünya (`map`, `odom`):** **ENU** = X Doğu, Y Kuzey, Z Yukarı.
> Dikkat: yaw = 0 **doğuya** bakmak demek, kuzeye değil! Pusula alışkanlığıyla (kuzey = 0) karıştırma.

**Kamera optik çerçevesi (`*_optical_frame`):** **Z = ileri**, X = sağ, Y = aşağı.
> Bu yüzden her kamera sürücüsü iki çerçeve yayınlar: `zed_left_camera_frame` (ROS standardı) ve `zed_left_camera_optical_frame` (görüntü standardı). Aradaki dönüşümü sürücü halleder; sen karıştırma.

### 2.3. REP-105: `map → odom → base_link` (en önemli kavram)

```text
map ──────────► odom ──────────► base_link ──► sensör çerçeveleri
     (kim?)            (kim?)                    (statik, sen ölçersin)
 Global lokalizer   Odometri kaynağı
 (GPS'li EKF /      (Tekerlek+IMU EKF /
  VSLAM)             ZED VIO)
```

| Çerçeve | Anlamı | Özelliği |
|---|---|---|
| `map` | Dünyaya sabitlenmiş harita | Uzun vadede doğru. **Sıçrayabilir.** |
| `odom` | Aracın başladığı yer gibi düşün | **Asla sıçramaz**, pürüzsüz. Ama zamanla kayar (drift). |
| `base_link` | Aracın gövdesi | Araçla birlikte hareket eder |

**Benzetme:** Bir haritada yürüyorsun.
- `odom → base_link` = adım sayarak yaptığın tahmin. Pürüzsüz ama gittikçe kayıyor.
- `map → odom` = "Sapmanı düzelten yama". GPS veya VSLAM "aslında 40 cm sağdasın" deyince **sadece bu yama değişir**; adım sayan kısım bozulmaz.

Sonuç: `map → base_link` = yama × adım tahmini = **hem doğru hem (kısa vadede) pürüzsüz** konum.

### 2.4. Altın kural: Her çerçevenin TEK babası, her dönüşümün TEK yayıncısı olur

Klasik hata: ZED wrapper `odom → base_link` yayınlıyor, EKF de yayınlıyor. TF ağacı iki kaynaktan gelen dönüşüm arasında titrer, araç RViz'de iki yer arasında zıplar.

Kural:
- `odom → base_link` → **ya** ZED **ya** yerel EKF. İkisi birden değil.
- `map → odom` → **ya** ZED (GNSS fusion/area memory) **ya** global EKF **ya** RTAB-Map. Tek biri.
- Kullanmadığın yayıncıyı parametreyle kapat (ZED'de `pos_tracking.publish_tf`, `pos_tracking.publish_map_tf`; EKF'te `publish_tf`).

### 2.5. Statik dönüşümler (sensör montajı) — senin ölçmen gereken şey

`base_link`'ten her sensöre olan uzaklık ve açı **elle ölçülür** ve sabit yayınlanır:

```bash
# Örnek: ZED kamera, base_link'in 1.10 m önünde, 1.20 m yukarıda, 5° aşağı bakıyor
ros2 run tf2_ros static_transform_publisher \
  --x 1.10 --y 0 --z 1.20 --roll 0 --pitch 0.087 --yaw 0 \
  --frame-id base_link --child-frame-id zed_camera_link
```

Gerçek projede bunlar tek tek komutla değil, bir **URDF** dosyasında tanımlanır ve `robot_state_publisher` yayınlar.

**`base_link` nereye konmalı?** Ackermann (direksiyonlu) araçta standart: **arka aks orta noktası, yerde.** Çünkü araç bu nokta etrafında döner, Pure Pursuit bu noktayı varsayar ve tekerlek odometrisi en basit burada hesaplanır.

Ölçmen gereken liste (şasi çizimlerinden + metreyle):

| Çerçeve | Ölçülecek |
|---|---|
| `base_link` | arka aks merkezi (referans) |
| `zed_camera_link` | x, y, z, pitch |
| `orbbec_link` (Gemini 336) | x, y, z, pitch |
| `imu_link` (WT901) | x, y, z + **montaj yönü** (eksenleri araca göre nasıl dönük?) |
| `gps_link` (ZED-F9P anteni) | x, y, z (KTR: tavanın ortası) |
| `front_tip` | aracın **en ön noktası** (GEOJSON bunu ister, bkz. §6.4) |

> **2° hata = 10 m ileride 35 cm.** Pitch ve yaw açılarını özenle ölç. IMU ekseni ters takılmışsa (örn. Y ekseni sağa bakıyor) EKF dönüşleri ters görür ve patlar.

---

## 3. Kamera Geometrisi ve Stereo Derinlik

### 3.1. Pinhole (iğne deliği) modeli

Kamera, 3B dünyadaki bir noktayı `(X, Y, Z)` 2B görüntüdeki bir piksele `(u, v)` düşürür:

```text
u = fx · (X / Z) + cx
v = fy · (Y / Z) + cy
```

- `fx, fy` → **odak uzaklığı** (piksel cinsinden)
- `cx, cy` → görüntü merkezi
- Bu 4 sayı = **iç parametreler (intrinsics)**, `CameraInfo` mesajının `K` matrisinde durur.
- Gerçek lensler ayrıca görüntüyü kenarlarda büker → **distorsiyon katsayıları**. Sürücü bunu düzeltilmiş (`rect`) görüntüde zaten çıkarır.

**Kritik çıkarım:** Tek kamerada `Z` (derinlik) bölende kaybolur. 1 m'deki küçük kutu ile 10 m'deki büyük kutu aynı pikselde görünebilir → **tek kamera mesafeyi (ölçeği) bilemez.** Çözüm: ikinci kamera (stereo), derinlik sensörü (Orbbec) veya IMU.

### 3.2. Stereo derinlik — ZED nasıl mesafe ölçer?

İki gözün var. Parmağını burnuna yaklaştırıp bir sol bir sağ gözünü kapat: parmak çok kayar. Uzaktaki dağ hiç kaymaz. Bu kaymaya **disparity (d)** denir.

```text
Z = (f · B) / d
```
- `f` = odak uzaklığı (piksel), `B` = iki kamera arası mesafe (**baseline**, ZED 2/2i'de 12 cm), `d` = piksel kayması

**Neden uzakta hata büyür?**
```text
ΔZ ≈ (Z² / (f · B)) · Δd
```
Hata **mesafenin karesiyle** büyür. 2 m'de birkaç cm, 15 m'de yarım metre olabilir. Sonuç: VSLAM yakın/orta mesafedeki noktalara daha çok güvenmeli.

### 3.3. Orbbec Gemini 336 nasıl farklı?

Gemini 336 de bir **stereo** derinlik kamerasıdır, ama **kızılötesi (IR) projektörle** kendi desenini sahneye yansıtır → düz duvar gibi dokusuz yüzeylerde bile derinlik verir. Dezavantaj: **güneş ışığı da IR içerir**, desen dışarıda zayıflar. Kısa menzil (park, yakın engel) için güçlü; açık havada uzun menzil lokalizasyon için ZED daha uygundur.

### 3.4. Kalibrasyon

- **İç parametreler:** ZED ve Orbbec fabrikadan kalibreli gelir. Dokunma.
- **Kamera ↔ IMU dış parametreleri:** ZED'in kendi IMU'su fabrikada kalibreli. Harici WT901'i kamerayla birlikte kullanacaksan (VIO) kalibrasyon gerekir (araç: **Kalibr**). İlk hafta için önerim: **VIO'da ZED'in dahili IMU'sunu kullan**, WT901'i sadece EKF'e ver.
- **Kamera ↔ `base_link`:** §2.5'teki statik TF. Bunu sen ölçeceksin.

---

## 4. Visual Odometry → Visual SLAM

### 4.1. Visual Odometry (VO) — "Gözle adım saymak"

Her yeni karede şu adımlar döner:

```text
1. Özellik bul    → Görüntüde köşe gibi belirgin noktalar (ORB / FAST): direk ucu, tabela köşesi, kaldırım taşı
2. Tanımla        → Her noktanın etrafının "parmak izi" (descriptor)
3. Eşleştir       → Önceki karedeki noktalarla parmak izlerini eşle
4. Yanlışları at  → RANSAC: eşleşmelerin çoğunluğuyla uyuşmayanları (yürüyen yaya, yanlış eşleşme) ele
5. Hareketi bul   → Stereo ile noktaların 3B yerini biliyorum → "kamera nasıl hareket etti ki noktalar şimdi bu piksellerde?" (PnP)
6. Biriktir       → Yeni hareketi önceki konumun üstüne ekle
```

Adım 6'yı gördün mü? **Bu odometri.** Yani VO da tekerlek gibi **drift yapar** (01 §4.3). Sadece daha az kayar ve patinajdan etkilenmez.

### 4.2. Keyframe ve Bundle Adjustment

- **Keyframe:** Her kareyi saklamak pahalı. Sadece "yeterince yer değiştirdiğim" karelere keyframe denir, onlar saklanır.
- **Bundle Adjustment (BA):** Son birkaç keyframe'deki **kamera konumlarını ve 3B noktaları birlikte** ince ayar eder, öyle ki tüm noktalar tüm görüntülere en az hatayla otursun. "Yerel BA" drift'i yavaşlatır ama durdurmaz.

### 4.3. VSLAM = VO + Harita + Loop Closure

VO'nun eksiği: geçtiği yeri **hatırlamaz**. SLAM şunları ekler:

1. **Harita:** Keyframe'ler ve 3B noktalar saklanır.
2. **Loop Closure (döngü kapatma):** Araç tur atıp başladığı yere döner. VO "başlangıçtan 3 m sapmışım" bilmez ama SLAM görüntüyü tanır: *"Bu tabelayı daha önce gördüm!"* → aradaki 3 m hatayı fark eder.
3. **Pose Graph Optimization:** Bu 3 m hatayı tek noktaya yığmak yerine **tüm tura yayarak** yörüngeyi düzeltir (01 §5.4-D: boncuklar ve yaylar).
4. **Relocalization (yeniden konumlanma):** Takip kaybolursa veya araç kapatılıp açılırsa, kayıtlı haritaya bakıp "ben buradayım" der.

```text
VO:    ───────────────────────────►  (açık uç, kayar)
SLAM:  ┌──────────────────────┐
       │                      │  ◄── loop closure: "burayı tanıyorum!"
       └──────────────────────┘      tüm tur düzeltilir
```

### 4.4. Yarışma için en değerli SLAM özelliği: **Önceden harita + lokalizasyon modu**

Test gününde pistte bir tur at → harita kaydet. Yarışma turunda SLAM **yeni harita yapmaz**, kayıtlı haritada kendini bulur. Bu, GPS'ten bağımsız ikinci bir mutlak konum kaynağıdır (özellikle tünel girişi/çıkışında değerli).

> Dikkat: Şartname "engellerin ve bariyerlerin konumu yarışma anında değişebilir" diyor. Haritadaki bina, direk, tabela gibi sabit şeyler işe yarar; dubalar yanıltır. Bu yüzden lokalizasyonu **tek başına haritaya** emanet etme, GPS + odometriyle füzyonda tut.

### 4.5. Kamera ne zaman kör olur? (VSLAM'in düşmanları)

| Durum | Ne olur | Çare |
|---|---|---|
| **Karanlık tünel** | Özellik bulunamaz, takip kaybolur | IMU + tekerlek (dead reckoning), tünel öncesi iyi bir konumla gir |
| Dokusuz yüzey (düz asfalt, boş duvar) | Az özellik | Kamerayı hafif yukarı bak, ufuk/çevre görsün |
| **Hareketli nesneler** (yaya, diğer araç) | Yanlış hareket tahmini | RANSAC çoğunu atar; kalabalıkta zorlanır |
| Ani ışık değişimi (tünel çıkışı, güneş) | Pozlama oturana kadar kör | Otomatik pozlama, IMU köprüsü |
| Hızlı dönüş / titreşim | Bulanıklık | IMU füzyonu (VIO), düşük hız zaten avantaj |
| Yağmur damlası lenste | Sabit "nokta" yanıltır | Lens koruması / temizlik |

**Çıkarım:** Kamera ne kadar iyi olursa olsun, IMU + tekerlek olmadan VSLAM'i tek başına bırakma. "Graceful degradation" (01 §5.6-5).

---

## 5. Bizim Araçtaki 3 VSLAM Seçeneği

### 5.1. Seçenek 1 — ZED Positional Tracking (BAŞLANGIÇ)

ZED SDK içinde hazır gelen görsel-ataletsel (VIO) takip. Wrapper açılınca çalışır.

```bash
ros2 launch zed_wrapper zed_camera.launch.py camera_model:=<model>
```
Önemli topic'ler (namespace sürüme göre `/zed/zed_node/...`):
- `.../odom` → görsel-ataletsel odometri (`nav_msgs/Odometry`)
- `.../pose` → harita çerçevesinde konum
- `.../imu/data` → kameranın dahili IMU'su
- `.../rgb/image_rect_color`, `.../depth/depth_registered`, `.../point_cloud/cloud_registered`

Bilmen gereken 3 ayar (`common.yaml` / `zed2i.yaml`, `pos_tracking:` altında):
- `publish_tf` / `publish_map_tf` → TF'i ZED mi yayınlasın? (§2.4 kuralı!)
- `area_memory` + `area_file_path` → ortamı hatırla (loop closure + relocalization), haritayı dosyaya kaydet
- `two_d_mode` → düz zeminde z/roll/pitch'i sabitle

**Bonus — GNSS Fusion:** ZED SDK 4.x, `NavSatFix` topic'ini (bizim ZED-F9P!) alıp kamera + IMU + GPS'i kendi içinde birleştirebilir ve **haritayı dünya koordinatlarına bağlar**. Wrapper'da `gnss_fusion` altındaki ayarlarla açılır (parametre isimleri sürüme göre değişir, kurulu sürümün yaml'ına bak). Cumartesiye kadar en hızlı "GPS'li global konum" yolu budur.

| Artı | Eksi |
|---|---|
| Sıfır emek, ilk gün çalışır | Kara kutu, iç ayarı sınırlı |
| Dahili IMU fabrikadan kalibreli | Tekerlek odometrisini kendi içinde kullanmaz |
| GNSS fusion hazır | Sadece ZED kamerayla çalışır |

### 5.2. Seçenek 2 — Isaac ROS Visual SLAM (cuVSLAM)

NVIDIA'nın GPU'da çalışan stereo(+IMU) VSLAM'i. Jetson için yapıldı, çok hızlı ve isabetli.
- Giriş: sol/sağ düzeltilmiş stereo görüntü + `CameraInfo` (+ isteğe bağlı IMU)
- Çıkış: `/visual_slam/tracking/odometry`, TF, loop closure, harita kaydet/yükle
- Kurulum: **Isaac ROS Docker** ortamı + JetPack sürümüne birebir uyumlu Isaac ROS sürümü. Uğraştırır.

### 5.3. Seçenek 3 — RTAB-Map

Açık kaynak, ROS'ta en yaygın SLAM. Stereo (ZED) veya RGB-D (Orbbec) ile çalışır.
- **Mapping modu:** harita çıkarır, `~/.ros/rtabmap.db` dosyasına kaydeder.
- **Localization modu:** aynı `.db` dosyasını yükler, yeni harita yapmadan sadece kendini bulur (`Mem/IncrementalMemory: false`).
- Dışarıdan odometri alabilir (örn. ZED'in `/odom`'u veya bizim yerel EKF) → loop closure ile `map → odom` yayınlar.
- Ağır, yüzlerce parametre; Orin Nano'da çözünürlüğü düşük tut.

### 5.4. Önerilen sıra

```text
Gün 1:  ZED tracking → çalışıyor mu? RViz'de yörünge düzgün mü? rosbag kaydı al.
Gün 2:  ZED GNSS fusion  VEYA  yerel EKF (ZED VO + tekerlek + IMU) + global EKF (GPS)
Sonra:  RTAB-Map localization modu ile harita tabanlı yeniden konumlanma, cuVSLAM ile karşılaştırma
```
Önce **çalışan** bir şey, sonra **daha iyi** bir şey.

---

## 6. GPS'i Haritaya Bağlamak

### 6.1. WGS84 → ENU (enlem/boylamı metreye çevirmek)

GPS `(enlem, boylam)` verir; EKF ve planlayıcı **metre** ister. Bir başlangıç noktası (**datum**) seçilir, her şey ona göre metreye çevrilir.

Küçük alanda (pist < 1 km) düz dünya yaklaşımı yeterli:

```text
R = 6 378 137 m
x_doğu  = (boylam − boylam0) · (π/180) · R · cos(enlem0)
y_kuzey = (enlem  − enlem0)  · (π/180) · R
```

**Ezber sayılar (Kocaeli/Bursa enleminde, ~40°):**
- Enlemde 0.00001° ≈ **1.11 m**
- Boylamda 0.00001° ≈ **0.85 m**
- **±1 m tolerans ≈ virgülden sonra 5. hane.** GEOJSON'daki koordinatlarda 6. haneye kadar her rakam önemli.

ROS'ta bunu `navsat_transform_node` (veya ZED GNSS fusion) yapar. Python'da denemek için: `pymap3d.geodetic2enu(...)`.

### 6.2. RTK fix durumunu okumak

ZED-F9P sürücüsü (`ublox_dgnss` veya `ublox` paketi) `NavSatFix.status.status` alanını doldurur. Ama "Fix / Float" ayrımı her sürücüde aynı yerde değildir; çoğu sürücü ayrıca kendi mesajında `carr_soln` (0 = yok, 1 = Float, 2 = **Fix**) yayınlar. Görev noktası/yolcu hassasiyeti için **sadece RTK-Fix**'e güven (01 §2.1).

Kovaryans tutarlı olmalı: RTK-Fix → σ ≈ 2 cm → varyans ≈ 0.0004 m². Float → σ ≈ 0.3 m. Single → σ ≈ 2 m. Sürücü bunu doğru doldurmuyorsa EKF'e girmeden önce fix tipine göre düzelten küçük bir düğüm yazılır.

### 6.3. Heading (yön) problemi — gizli tuzak

`navsat_transform_node` GPS'i haritaya oturtmak için aracın **dünyaya göre yönünü** (kuzeye göre yaw) bilmek zorundadır. Kaynaklar:

| Kaynak | Durum |
|---|---|
| IMU manyetometresi | KTR: "manyetometre gürültülü, kullanmıyoruz" → **mutlak yön yok** |
| Tek anten GPS | Sadece **hareket ederken** "nereye gidiyorum"dan (course over ground) yön çıkar |
| Çift anten GPS | Durağanken bile yön verir — bizde yok |
| ZED GNSS fusion | Araç birkaç metre gidince GPS hareketinden yönü kendisi hesaplar |

**Pratik çözüm:** Start'ta araç birkaç metre düz gider → GPS izinden yön hesaplanır (ZED fusion bunu otomatik yapar; `robot_localization` ile yapıyorsan başlangıç yönünü bu şekilde hesaplayıp vermen gerekir). Alternatif: GEOJSON'daki `start` noktası aracın yönünü de tanımlıyor (bkz. 6.4) — araç start'ta o yöne bakıyorsa başlangıç yaw'ı oradan alınabilir.

### 6.4. GEOJSON tuzakları

1. **Sıra `[boylam, enlem]`.** Çoğu kütüphane `(enlem, boylam)` ister. Ters girersen araç başka bir kıtaya gider.
2. **Nokta = aracın en ön ucu, merkezi değil.** "Görev noktasına geldim mi?" kontrolü `base_link` ile değil, `front_tip` çerçevesiyle yapılmalı. Araç 203.5 cm; arka aks → ön uç mesafesi büyük ihtimalle 1.5 m civarı — **bu ofseti TF'e koymazsan her noktayı ~1.5 m kaçırırsın, tolerans ±1 m.**
3. **Her tur farklı GEOJSON.** Dosya yarışma günü verilir → kod dosyadan okumalı, koordinat elle yazılmamalı.

---

## 7. Bizim Aracın Lokalizasyon Mimarisi (Hepsi Bir Arada)

### 7.1. Yol A — Hızlı (cumartesi hedefi)

```text
ZED kamera ──(VIO + dahili IMU)──┐
ZED-F9P ──(NavSatFix)────────────┼──► ZED SDK GNSS Fusion ──► map → odom → base_link
                                 │                             + /pose, /odom
(Tekerlek, WT901: şimdilik sadece kayıt ve karşılaştırma için)
```

### 7.2. Yol B — Tam kontrol (KTR'deki mimari + VSLAM)

```text
                           ┌──────────────────────── EKF-YEREL (world_frame: odom) ───────────┐
VESC / enkoder ─ vx ──────►│                                                                  │
WT901 IMU ─ ωz (yaw hızı)─►│   çıkış: /odometry/local   +  TF: odom → base_link               │
ZED VO ─ vx, ωz ──────────►│                                                                  │
                           └──────────────────────────────────────────────────────────────────┘
                           ┌──────────────────────── EKF-GLOBAL (world_frame: map) ───────────┐
aynı girdiler ────────────►│                                                                  │
navsat_transform ─ x, y ──►│   çıkış: /odometry/global  +  TF: map → odom                     │
(ZED-F9P + yön)            └──────────────────────────────────────────────────────────────────┘
(İsteğe bağlı: RTAB-Map localization → x, y, yaw ölçümü olarak EKF-GLOBAL'e)
```
Bu kurulumda ZED wrapper'da `publish_tf: false` olmalı (§2.4).

### 7.3. `robot_localization` sensör matrisi (15'li dizi)

Her sensör için hangi değişkeni alacağını `true/false` ile seçersin. Sıra **her zaman** şudur:

```text
[ x,  y,  z,
  roll, pitch, yaw,
  vx, vy, vz,
  vroll, vpitch, vyaw,
  ax, ay, az ]
```

Bizim araç için başlangıç önerisi (YAML):

```yaml
ekf_local:
  ros__parameters:
    frequency: 50.0
    two_d_mode: true            # düz pist: z, roll, pitch'i yok say
    publish_tf: true
    map_frame: map
    odom_frame: odom
    base_link_frame: base_link
    world_frame: odom           # YEREL EKF

    odom0: /wheel/odom          # VESC/enkoderden üretilen odometri
    odom0_config: [false, false, false,
                   false, false, false,
                   true,  true,  false,    # vx ve vy (vy = 0: Ackermann yana kaymaz → "yana gitmiyorum" bilgisi)
                   false, false, false,
                   false, false, false]

    odom1: /zed/zed_node/odom   # görsel odometri
    odom1_config: [false, false, false,
                   false, false, false,
                   true,  false, false,
                   false, false, true,     # vx ve yaw hızı
                   false, false, false]

    imu0: /imu/data             # WT901
    imu0_config: [false, false, false,
                   false, false, false,    # mutlak yaw YOK (manyetometre güvenilmez)
                   false, false, false,
                   false, false, true,     # sadece yaw hızı (jiroskop)
                   false, false, false]
    imu0_remove_gravitational_acceleration: true
```

Neden konum (x, y) değil de **hız** alıyoruz? Çünkü odometrinin biriktirdiği konum zaten kaymış; hızı ise temiz (01 §4.4). Global EKF de aynısı + `odom2: /odometry/gps` için `x, y = true` ve `world_frame: map`.

> **Yaygın hata:** İki kaynaktan aynı şeyi **mutlak** olarak almak (örn. hem ZED'den hem IMU'dan mutlak yaw). Birbirleriyle çelişirler ve EKF ikisi arasında gidip gelir. Mutlak değeri tek kaynaktan al, diğerlerinden hızı al (veya `differential: true` kullan).

### 7.4. Tekerlek odometrisini kim üretecek?

KTR'de VESC RPM (`/vesc/sensors/core`) ve STM32'nin okuduğu Omron enkoderler var, ama `nav_msgs/Odometry` yayınlayan bir düğüm yok. Ackermann için basit model:

```text
v      = (tekerlek devri · 2π · r) / dişli oranı            # ileri hız (m/s)
ω      = v · tan(direksiyon_açısı) / L                      # L = aks mesafesi (wheelbase)
```
Bu küçük düğümü yazmak (veya kimin yazacağını netleştirmek) lokalizasyonun parçası. Takıma sor: **enkoder verisi ROS'a hangi topic'le geliyor? Direksiyon açısı ölçülüyor mu?**

---

## 8. Ölçmek — "Çalışıyor" Demenin Kanıtı

### 8.1. İki ana metrik

- **ATE (Absolute Trajectory Error):** Tahmini yörünge ile gerçek yörünge arasındaki toplam fark. "Turun genelinde ne kadar doğruyum?"
- **RPE (Relative Pose Error):** Kısa parçalarda (örn. her 1 m'de) ne kadar sapıyorum? "Drift hızım ne?"

### 8.2. Gerçek yörünge (ground truth) nereden?

Dış ortamda en iyi referans: **RTK-Fix GPS**. VSLAM/odometri sonuçlarını RTK yörüngesiyle kıyaslarsın. (Dikkat: GPS'i füzyona da veriyorsan, füzyon çıktısını GPS'le kıyaslamak kendini kendinle kıyaslamaktır → VO'yu veya GPS'siz yerel EKF'i kıyasla.)

### 8.3. `evo` aracı

```bash
pip install evo
evo_traj bag2 tur1 /odometry/local /zed/zed_node/odom --plot      # yörüngeleri üst üste çiz
evo_ape bag2 tur1 /gps/odom /zed/zed_node/odom --align --plot     # ATE
evo_rpe bag2 tur1 /gps/odom /zed/zed_node/odom --delta 1 --delta_unit m --plot
```
Bu grafikler doğrudan rapordaki **"7.2 Konumlandırma"** bölümüne girer.

### 8.4. Basit saha testleri (evo'suz)

1. **Kapalı tur testi:** Başladığın noktaya geri dön → tahmin edilen son konum başlangıçtan ne kadar uzak? (drift ölçüsü)
2. **Düz çizgi testi:** 20 m düz git → yan sapma ne kadar?
3. **Patinaj testi:** Aracı kaldırıp tekerlekleri döndür → tekerlek odometrisi "gidiyorum" der, ZED VO "duruyorum" der. EKF ne diyor?
4. **GPS kesme testi:** Tur ortasında GPS topic'ini kapat (veya kayıtta çıkar) → 15 sn'de konum ne kadar kayıyor? (KTR'deki 15 sn dead reckoning sınırının kanıtı)

---

## 9. Sahada Kontrol Listesi ve Kendini Test Et

### 9.1. Sırayla kontrol

- [ ] Jetson'da JetPack / Ubuntu / ROS 2 sürümü öğrenildi
- [ ] ZED wrapper açılıyor, `ros2 topic hz` ile görüntü ~30 Hz, IMU ~200+ Hz
- [ ] ZED-F9P `NavSatFix` yayınlıyor, RTK düzeltmesi geliyor, fix tipi görülebiliyor
- [ ] WT901 `/imu/data` 100 Hz, araç sola dönünce `angular_velocity.z` **pozitif**
- [ ] Tekerlek odometrisi var, araç ileri gidince `vx` **pozitif**
- [ ] Statik TF'ler ölçüldü ve girildi, `view_frames` ile ağaç tek parça: `map → odom → base_link → sensörler`
- [ ] Her dönüşümün tek yayıncısı var
- [ ] Bir tur rosbag kaydı alındı (tüm sensörler + TF)
- [ ] Kayıt üzerinde ZED odom ve EKF çıktısı RViz'de düzgün
- [ ] `evo` ile en az bir ATE/RPE grafiği

### 9.2. Kendini test et (cevaplar aşağıda)

1. Kontrolcü neden `map` değil de `odom` çerçevesini kullanır?
2. `odom → base_link`'i hem ZED hem EKF yayınlarsa ne olur?
3. ZED kameranın baseline'ı 12 cm. Bir noktanın derinlik hatası 2 m'de 2 cm ise, 10 m'de yaklaşık kaç cm'dir?
4. VO ile VSLAM arasındaki temel fark nedir?
5. Karanlık tünelde hangi sensörler konumu taşır?
6. GEOJSON noktası `[29.509014, 40.790343]` — enlem hangisi?
7. Aracın yönü yaw = 0 ise araç hangi yöne bakıyor (ENU)?
8. Tekerlek odometrisinden EKF'e neden konum değil hız veriyoruz?
9. `navsat_transform_node` neden IMU'dan yön ister, bizde bu neden sorun?
10. Görev noktası kontrolünde `base_link` kullanırsak ne kaybederiz?

<details>
<summary>Cevaplar</summary>

1. `map` GPS/SLAM düzeltmesiyle sıçrayabilir; sıçrama direksiyonu ani kırdırır. `odom` pürüzsüzdür.
2. TF iki kaynak arasında titrer, araç RViz'de zıplar, füzyon ve planlama bozulur.
3. Hata Z² ile büyür: (10/2)² = 25 kat → ~50 cm.
4. VO sadece kareden kareye hareketi biriktirir (drift eder); VSLAM haritayı hatırlar, loop closure ile drift'i düzeltir ve yeniden konumlanabilir.
5. IMU (jiroskop) + tekerlek odometrisi (dead reckoning). GPS ve kamera kör.
6. İkincisi: 40.790343 enlem, 29.509014 boylam.
7. Doğuya.
8. Birikmiş konum zaten drift etmiş; anlık hız temiz ve kaymaya bağımsız bilgi taşır.
9. GPS sadece konum verir, haritayı döndürmek için kuzeye göre yön lazım. Bizde manyetometre güvenilmez → yön GPS hareketinden (birkaç metre sürerek) veya ZED GNSS fusion'dan elde edilmeli.
10. Arka aks ile ön uç arası (~1.5 m) ofset; ±1 m toleransı kaçırırız.

</details>

---

## 10. Takıma Sorulacaklar (cevabı gelince bu dosyayı güncelle)

1. Jetson'da hangi JetPack + ROS sürümü kurulu? (KTR "Noetic / JetPack 5.1.2" diyor ama "ROS2" de geçiyor.)
2. ZED kameranın modeli ne? (`lsusb | grep -i stereolabs`)
3. ZED-F9P'ye RTK düzeltmesi nereden geliyor? (Kendi baz istasyonu mu, NTRIP/CORS mu? Pistte internet olacak mı?)
4. Enkoder ve direksiyon açısı verisi ROS'a hangi topic'le geliyor?
5. Sensörlerin araç üzerindeki kesin montaj ölçüleri (veya CAD modeli) var mı?
6. Aks mesafesi (wheelbase), tekerlek yarıçapı, arka aks → ön uç mesafesi?
