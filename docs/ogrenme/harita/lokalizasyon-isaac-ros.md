# Isaac ROS ve cuVSLAM: NVIDIA'nın GPU'lu ROS 2 paketleri

| Soru | Cevap |
|---|---|
| Kutu | Isaac ROS bir **altyapı** (hızlandırma katmanı). İçindeki **cuVSLAM** → **lokalizasyon** (benim kutum); nvblox → algı/planlama; nesne tespiti → algı |
| Girdi → Çıktı | kamera görüntüleri, derinlik, IMU → konum, harita, tespitler (normal ROS 2 konuları) |
| Alternatifine göre | **Hız** kazanılır (iş GPU'da). Bedeli **NVIDIA'ya bağlılık**: yalnız NVIDIA donanımında çalışır, bazı çekirdekleri kapalı kaynak, sürümü ROS dağıtımına sıkı bağlı |

Tek cümleyle: NVIDIA'nın ROS 2 işlerini ekran kartında (GPU) koşturmak için yazdığı **hazır paket koleksiyonu**. Tek bir algoritma değil, bir alet çantası. Bizim için en önemli aleti **cuVSLAM** (görsel SLAM).

## Neden var?

Normal ROS 2 düğümleri işlemcide (CPU) çalışır. Jetson Orin Nano'nun işlemcisi zayıf, GPU'su ise güçlü sayılır (1024 CUDA çekirdeği).
Kamera işleri ağırdır: stereo 2 görüntü × 30 Hz, nokta bulma, eşleştirme, optimizasyon. İşlemcide yapınca:
- işlemci dolar ve EKF, planlama, kontrol gibi düğümlere yer kalmaz,
- gecikme artar, yani araç eski bilgiyle karar verir.

Isaac ROS bu işleri GPU'ya taşır.

## NITROS: verinin GPU'da kalması

Normal ROS 2'de görüntü bir düğümden ötekine **kopyalanarak** gider. Görüntü GPU'daysa her adımda GPU → CPU → GPU taşınır ve bu pahalıdır.
NITROS'ta iki Isaac ROS düğümü aynı süreçteyse (composable node) veri **GPU belleğinde kalır** ve sadece adres geçer (sıfır kopya). Karşı taraf normal bir ROS düğümüyse otomatik olarak normal mesaja çevrilir.

```
Normal:   kamera → [CPU kopya] → rectify → [CPU kopya] → VSLAM
NITROS:   kamera → [GPU'da kalır] → rectify → [GPU'da kalır] → cuVSLAM
```

## Bizimle ilgili paketler

| Paket | Ne yapar | Bizim için |
|---|---|---|
| **isaac_ros_visual_slam (cuVSLAM)** | stereo (+ IMU) → görsel-ataletsel odometri + SLAM (döngü kapatma, harita kaydet/yükle, lokalizasyon) | RTAB-Map'in rakibi |
| isaac_ros_image_pipeline | GPU'da rectify / yeniden boyutlandırma | cuVSLAM'in ön işlemesi |
| isaac_ros_nvblox | derinlik → 3B harita + Nav2 costmap | engel / planlama kutusu |
| isaac_ros_dnn_inference, object_detection | TensorRT ile ağ (YOLO, RT-DETR) | takımın YOLO'sunu Jetson'da hızlandırmak |
| isaac_ros_ess | ağla stereo derinlik | Orbbec güneşte zayıflarsa |
| isaac_ros_apriltag | etiket tespiti | bilinen noktada konum kalibrasyonu fikri |

## cuVSLAM nasıl çalışır?

RTAB-Map notundaki ([lokalizasyon-rtabmap.md](lokalizasyon-rtabmap.md)) adımların hemen hemen aynısı, ama GPU'da:

1. **Girdi:** sol + sağ görüntü (aynı damga, rectify edilmiş), `camera_info`, isteğe bağlı IMU.
2. **Özellik noktaları** bulunur.
3. **Stereo eşleştirme:** soldaki nokta sağda bulunur; kaymadan **derinlik** çıkar (ZED 2i taban çizgisi 12 cm).
4. **Takip:** önceki kareyle eşleştirilir; kameranın hareketi = **görsel odometri**.
5. **IMU:** hızlı dönüşte veya dokusuz yerde görüntü kaybolursa köprü olur.
6. **SLAM:** anahtar kareler; aynı yere dönünce **döngü kapatma**, biriken kayma düzeltilir.
7. **Çıktı:** `odometry`, TF (`map → odom → base_link`, kapatılabilir), harita noktaları.

**Lokalizasyon modu:** önce parkur haritalanır, yarışta harita yüklenip "haritada neredeyim" sorulur. RTAB-Map planıyla aynı fikir.

## Üç seçenek yan yana

| | ZED Positional Tracking | cuVSLAM | RTAB-Map |
|---|---|---|---|
| Nerede çalışır | GPU (ZED SDK) | GPU | **CPU** |
| Kamera | yalnız ZED | herhangi bir stereo | stereo, RGB-D, LiDAR… |
| Kod | kapalı | çekirdek kapalı, sarmalayıcı açık | **tamamen açık** |
| Harita / lokalizasyon modu | var (area memory) | var | var, en olgunu |
| Orin Nano'da yük | düşük | düşük | **yüksek** |
| Anlaşılabilirlik | kara kutu | kara kutu | içi görülebilir, çok ayar |
| Dağıtım bağımlılığı | ZED SDK sürümü | **sıkı** (aşağıda) | gevşek, her dağıtımda apt'te |

## Dağıtım kararıyla bağlantı

| Isaac ROS | ROS 2 | Jetson Orin |
|---|---|---|
| 3.2 | Humble | JetPack 6.x |
| 4.6 (08.2026) | Jazzy | JetPack 7.2 |

Yeni özellikler 4.x'e geliyor; Humble'da kalırsak 3.2'de kalırız. Ayrıntı: `docs/takim/ros2_dagitim_raporu.md`, `tools/dagitim/dis_kriterler.md`.

## Dikkat

- **Yalnız NVIDIA:** Jetson ve RTX 4070'li PC çalışır, başka kart çalışmaz.
- **Kurulum genelde Docker'la** yapılır (NVIDIA geliştirme konteyneri) ve `nvidia-container-toolkit` gerekir. Bu PC'de şu an kurulu değil.
- **Orin Nano'da GPU paylaşılır:** cuVSLAM + YOLO + şerit ağı aynı anda çalışınca ölçülmeli.
- **Kara kutu:** bozulursa içine bakamazsın. Önce RTAB-Map ile mantığı öğren, sonra cuVSLAM'i hız için dene.

## Durum

- Henüz denenmedi. CLAUDE.md karar 1: ZED takibi → GPS füzyonu → **RTAB-Map / cuVSLAM karşılaştırması**.
- Kontrol sorusu (cevapsız): Orin Nano'da RTAB-Map yerine cuVSLAM kullanmanın en büyük kazancı ne, en büyük riski ne?
