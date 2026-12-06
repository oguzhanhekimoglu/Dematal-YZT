# Visual SLAM planı

Başlangıç: 05.12.2026. Kutu: **lokalizasyon** (bkz. `harita/README.md`). Kavramlar: `harita/lokalizasyon-rtabmap.md`.
Bu dosya yalnız plan ve takip içindir. Her aşamanın sonunda sonuç ve öğrenilen kısa olarak buraya yazılır.

## Amaç (tek sayı)

CARLA'da global EKF bugün **ortalama 0,30 m, en kötü 0,64 m** (GPS kalibrasyonlu, RTK'sız; `mergen_ws/README.md` "CARLA'da lokalizasyon").
Bu hatanın neredeyse tamamı GPS kaymasından geliyor. VSLAM, kutuya **GPS'ten bağımsız bir dördüncü kaynak** ekler:

```
 ZED stereo ──▶ [ VSLAM ] ──┬─▶ "şu kadar hareket ettim"      → yerel EKF  (teker kaymasını yakalar)
                            └─▶ "haritada şuradayım (mutlak)"  → global EKF (GPS'in yanına, kaymasız)
```

**Hedef:** global EKF ortalaması 0,30 m'nin altına inmeli, en kötüsü 1 m toleransın rahatça içinde kalmalı.

## Kararlar (05.12.2026, kullanıcı)

| Konu | Karar | Neden |
|---|---|---|
| Simülatör | **CARLA** (Bee1, `ucuncutur`) | dokulu dünya (ilk karede ORB 2000); lokalizasyon zinciri ve kusursuz konum hazır. Gazebo'nun düz dünyasında nokta yok, `camera_info` Tx hatası var |
| Yöntem | önce **RTAB-Map** | açık kod, içini görebiliriz, Humble'a kurulu (0.23.13). cuVSLAM ve ZED Tracking Aşama 7'de |
| Kayıtlar | `~/Desktop/Dematal-YZT-arsiv/vslam/` | rosbag ve `rtabmap.db` büyük, git'e girmez |
| Görselleştirme | şerit takibindeki gibi **canlı pencereler** (aşağıda) | sistemi gözle görerek öğrenmek |
| Araç ekranı | direksiyon yanındaki ekranda **VSLAM ve takip edilen yol** izlenecek | aşağıda; sim'deki görünüm bu ekranın provası |

## Hazır olanlar (kodu okuyarak doğrulandı, 05.12)

| Ne | Nerede |
|---|---|
| ZED2 sol/sağ görüntü, 640×360, 15 Hz, taban 0,12 m | `/zed2/zed_node/{left,right}/image_rect_gray` (+ `image_rect_color`, `camera_info`), `bee1_sensorler.py` |
| ZED derinlik ve IMU | `/zed2/zed_node/depth/depth_registered`, `/zed2/zed_node/imu/data` |
| Kamera TF | `/tf_static`: `base_link → zed2_*` (gerçek aracın kaydından, 2,87° aşağı bakış) |
| Kusursuz konum (karşılaştırma) | `/demetal/odom` (köprü) |
| Takip edilen rota | `/plan` (`nav_msgs/Path`, `mergen_planlama/planlayici.py`); hedefler `/goals` (`geojson_goals.py`) |
| Bizim lokalizasyon | `carla_lokalizasyon.launch.py` (`sensors:=bee1 publish_tf:=false`) |
| RTAB-Map paketleri | `ros-humble-rtabmap-*` 0.23.13 kurulu |

Bilinen sim sınırları: kamera 15 Hz, sim adımı 20 Hz. CARLA kamerasında ana nokta tam ortada ve bozulma yok (gerçek ZED'den daha kolay).

## Görmek istediklerimiz: sim ekran düzeni

Şerit takibinde nasıl CARLA penceresi + "Lane Follow" penceresi + RViz izlendiyse, VSLAM de aynı şekilde izlenecek:

```
┌──────────────────────┬──────────────────────────────┐
│ CARLA (araç, 3. şahıs)│ "VSLAM" penceresi (kamera)    │
│                      │  ZED sol görüntü              │
│                      │  + takip edilen noktalar      │
│                      │  (yeşil: eşleşti, kırmızı: yok)│
│                      │  üst yazı: Hz, nokta sayısı,  │
│                      │  durum: LOKALİZE / KAYIP      │
├──────────────────────┴──────────────────────────────┤
│ RViz (kuşbakışı harita)                               │
│  gri: takip edilecek rota      yeşil: kusursuz konum  │
│  mavi: VSLAM yolu              turuncu: global EKF    │
│  harita noktaları (3B), döngü kapatma anları          │
└───────────────────────────────────────────────────────┘
```

- Hazır araçlar önce denenir (kod yazmadan): RTAB-Map'in kendi `rtabmap_viz` penceresi noktaları ve döngü kapatmayı zaten gösteriyor. RViz'de `Path`/`Odometry` gösterimleri var.
- Eksik kalanı (tek pencerede sade "VSLAM" görünümü, renkli yollar) ilgili aşamada, **anlatılarak** küçük bir düğümle eklenir.
- ~~Panel ileride "VSLAM" moduyla genişletilebilir~~ → kokpitin "Konum ve VSLAM" sayfası (06.12).

## Araç ekranı (direksiyon yanı), gereksinim notu

Takım araca bir ekran takacak; sürüş sırasında **VSLAM durumu ve takip edilen yol** buradan izlenecek. Sim'deki görünüm bu ekranın provası olsun. Ekranda olması gerekenler:

| Öğe | Neden |
|---|---|
| Kuşbakışı harita: rota + aracın konumu + son birkaç metrelik iz | "yolda mıyız" sorusu tek bakışta |
| VSLAM durumu: **LOKALİZE / KAYIP** (büyük, renkli) | sürücü/emniyet kişisi VSLAM'in düştüğünü hemen görsün |
| Hangi kaynağa güveniliyor: VSLAM / GPS / sadece teker+IMU | hata olunca nedenini anlamak |
| Sıradaki hedef ve mesafesi | GEOJSON hedefleri |
| Küçük kamera görüntüsü + nokta sayısı (isteğe bağlı) | doku azaldığında neden kaybolduğunu görmek |

Açık sorular (takıma): ekran Jetson'a doğrudan mı bağlı (HDMI/DP), ayrı bir bilgisayar/tablet mi? Boyutu ne? Dokunmatik mi? Jetson'da ekran çizimi GPU/CPU'dan pay alır. RViz ağır olabilir; Foxglove (tarayıcı) ya da hafif bir tek pencere seçenekleri ölçülmeli.

## Aşamalar

Her aşamada tek bir soru cevaplanır; cevaplanmadan sonrakine geçilmez. Komutları kullanıcı çalıştırır, sonucu önce tahmin eder.

| # | Aşama | Cevaplanan soru | Durum |
|---|---|---|---|
| 0 | Kavram | VSLAM ne alır, ne verir, nerede bozulur? (`lokalizasyon-rtabmap.md` okunur, 2 soru) | ◐ özet anlatıldı, 2 soru cevapsız |
| 1 | Veri kontrolü | Sol/sağ aynı damgalı mı, `camera_info` doğru mu (sağda Tx = −fx·0,12 ≈ −31,4), TF var mı, karede kaç nokta var? | ✅ 06.12: Tx −31,39, damgalar birebir, TF 0,120 m, ~180 eşleşen nokta |
| 2 | Kayıt | `ucuncutur`'u bir kez sürüp rosbag al (görüntü + IMU + teker + GNSS + kusursuz konum + TF). Bundan sonra her deneme aynı veriyle yapılır | · |
| 3 | Yalnız görsel odometri | Kamera tek başına 149 m'de ne kadar kayıyor? Karşılaştırma: teker 16,8 m, yerel EKF 1,16 m. **İlk sim görünümü burada** (VSLAM penceresi + RViz yolları) | ◐ 06.12 ilk deneme (82 m): son hata 0,13 m (%0,16). Tam tur kaydı ile tekrar |
| 4 | Haritalama | Parkurun haritası çıkıyor mu, döngü kapanıyor mu? (`rtabmap.db` → arşiv) | · |
| 5 | Lokalizasyon modu | İkinci turda araç kendini haritada kaç cm hatayla, zamanın yüzde kaçında buluyor? Sonra zorlaştır: farklı hava/saat | · |
| 6 | EKF'e bağlama | Hedef tuttu mu (< 0,30 m)? `map → odom`'u tek düğüm yayınlar (RTAB-Map `publish_tf: false`) | · |
| 7 | Karşılaştırma (sonra) | cuVSLAM (`nvidia-container-toolkit` gerekir) / ZED Tracking (gerçek kamera + SDK) | park |
| 8 | Araç ekranı | Sim görünümünün sadeleştirilmiş hali Jetson'da | park |

**Ölçülecek sayılar:** hata (m), kayma (%), lokalize olunan zamanın yüzdesi, işlemci yükü ve Hz (RTAB-Map CPU'da, Orin Nano'nun işlemcisi zayıf).

**Bilerek yapılmayanlar (şimdilik):** Gazebo, Orbbec/RGB-D, cuVSLAM, gerçek araç.

## Bekleyen tahmin (Aşama 3)

149 m'lik turda kamera tek başına (GPS'siz, tekersiz) sonunda ne kadar kayar?
(a) tekerden kötü, > 17 m · (b) teker ile yerel EKF arası, 1–17 m · (c) yerel EKF'ten iyi, < 1 m. Cevap: (kullanıcı cevaplamadı). Ölçüm 06.12: **(c)**, 82 m'de 0,13 m (CARLA kusursuz görüntü, iyimser)

## Günlük

- **05.12.2026:** Plan yazıldı. Kararlar: CARLA, kayıtlar arşivde, şerit takibi gibi canlı pencereler, araç ekranı gereksinimi.
- **06.12.2026: İlk VSLAM koşusu.** NVIDIA sürücü uyumsuzluğu (yeniden başlatıldı). Aşama 1 veri kontrolü geçti. RTAB-Map stereo (rtabmap_viz ekranı) + o günkü köprü `control:=waypoint sensors:=bee1 publish_tf:=false`, ucuncutur (şimdi ortak mimaride `control:=dur` + `mergen_kontrol/ortak_kontrol.launch.py` + `mergen_davranis`).
  Görsel odometri 82 m'de **ort 0,18 / max 0,37 / son 0,13 m**, yön −0,41°, kayıp 0 kare, ~16 ms/kare. Döngü kapatma yok (rota kendini tekrar etmiyor; 2 aday doğru reddedildi).
  **Hata ayıklama dersi:** karşılaştırma önce %90, sonra %28 hata gösterdi. VO hatalı değildi; iki yol aynı çerçeveye ve aynı başlangıç anına hizalanmamıştı. Araç: `tools/vslam/vo_karsilastir.py`.
  Komut (RTAB-Map): `ros2 launch rtabmap_launch rtabmap.launch.py stereo:=true left_image_topic:=/zed2/zed_node/left/image_rect_gray right_image_topic:=/zed2/zed_node/right/image_rect_gray left_camera_info_topic:=/zed2/zed_node/left/camera_info right_camera_info_topic:=/zed2/zed_node/right/camera_info frame_id:=base_link approx_sync:=false use_sim_time:=true qos:=1 odom_topic:=/vo rtabmap_viz:=true rviz:=false database_path:=$HOME/Desktop/Dematal-YZT-arsiv/vslam/<ad>.db args:="-d"`.
  Köprüyü yeniden başlatırken eski araç dünyada kalıyor (spawn hatası) → CARLA sunucusunu yeniden başlat.
  Sıradaki: kendi VSLAM ekranı (kamera + noktalar + LOKALİZE/KAYIP + kuşbakışı yollar), tam tur kaydı (Aşama 2), haritalama/lokalizasyon (rota kendini tekrar etmeli ya da ikinci tur).
- **06.12.2026 (2): Kokpit** (`kokpit.sh`, `kokpit/`): VSLAM ekranı (ZED + noktalar + İZLİYOR/KAYIP + Hz + döngü kapatma) ve kuşbakışı (rota · gerçek · VSLAM · EKF, canlı hata) hazır; "Sim ekran düzeni" bölümündeki tasarımın uygulanmışı. VSLAM modülü "Yeni harita" / "Konum bul: <harita>" seçenekli (Aşama 4–5 kokpitten yapılabilir). Kayıt modülü Aşama 2 içindir (~7 MB/s). Araç ekranı (Aşama 8) için temel bu.
- **06.12.2026 (3): Gazebo VSLAM desteği:** Gazebo ZED multicamera `camera_info` (`P[3]`) ve sağ `frame_id` hatasını düzelten `stereo_info_fix.py` (`/zed2/stereo/*` → `/zed2/fix/*`, RELIABLE QoS) ile `gazebo_vslam.launch.py` (`stereo_odometry` `publish_tf:=false` + `rtabmap_slam`) eklendi; kokpitin Gazebo moduna VSLAM ekranı ve GT ile hizalı kuşbakışı VSLAM izi bağlandı (`senaryo2.world` gerekir; `flat.world`'de doku yok uyarısı).
