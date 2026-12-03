# RTAB-Map: görsel harita ile konum bulma

| Soru | Cevap |
|---|---|
| Kutu | **Lokalizasyon** (benim derin kutum) |
| Girdi → Çıktı | kamera (stereo ZED veya RGB-D Orbbec) + odometri + önceden çıkarılmış harita → aracın haritadaki **mutlak** konumu (ve harita) |
| Alternatifine göre | GPS'ten bağımsız, santimetre–desimetre seviyesinde düzeltme. Buna karşılık önceden harita gerekir; ışık ve görünüş değişimine hassastır; Jetson'da işlem gücü ister. |

Açılımı: **R**eal-**T**ime **A**ppearance-**B**ased **Map**ping (gerçek zamanlı, görünüşe dayalı haritalama). Bir **SLAM** sistemi: aynı anda harita çıkarır (Mapping) ve o haritada kendini konumlar (Localization).

## Neden bize lazım?

RTK yok. GPS ~0,8 m kayıyor ve kalibrasyondan sonra bile koşuya göre 0,2–0,45 m kayma kalıyor (CARLA ölçümü). Yarışma toleransı ±1 m.
Teker + IMU kısa vadede iyi ama hata birikiyor (149 m'de 1,16 m). **GPS'ten bağımsız, kaymayan ikinci bir mutlak kaynak** gerekiyor. Kamerayla "burayı daha önce gördüm, haritada şu noktadayım" demek bunu sağlıyor.

## Sezgi: yeri tanımak

Bir şehirde gözlerin kapalı yürüdüğünü düşün: adımlarını sayıyorsun (odometri), hata birikiyor. Gözünü açıp "aa, bu köşedeki fırın, buradan daha önce geçtim" dediğin an konumunu düzeltirsin. Fırını tanımak **loop closure** (döngü kapatma), haritadaki yerini bilmek **lokalizasyon**.

## Parçalar

```
 kamera ─▶ [1. görsel odometri] ─▶ "şu kadar hareket ettim"
                │
                ▼
         [2. düğüm ekle: anahtar kare + konum + özellik noktaları]
                │
                ▼
         [3. döngü kapatma: "bu yeri daha önce gördüm mü?"]
                │ evet
                ▼
         [4. geometrik doğrulama (gerçekten aynı yer mi?)]
                │
                ▼
         [5. graf optimizasyonu: biriken hatayı bütün yola dağıt]
                │
                ▼
         çıktı: map → odom düzeltmesi, harita
```

**1. Görsel odometri (VO):** Ardışık karelerde özellik noktaları (köşeler, desenler: ORB, GFTT) bulunup eşleştirilir. Stereo veya derinlik sayesinde her noktanın 3B konumu bilinir. Noktaların nasıl kaydığından kameranın hareketi hesaplanır. İstenirse VO yerine dışarıdan odometri de verilebilir (ör. bizim yerel EKF).

**2. Graf:** Harita bir **graf** olarak tutulur.
- **Düğüm:** bir anahtar kare. Konumu, görüntü özellikleri ve derinliği içerir.
- **Kenar:** iki düğüm arasındaki ölçülmüş hareket. Odometri kenarı ardışık iki düğüm arasında, döngü kenarı "aynı yer" eşleşmesinden.

**3. Döngü kapatma (appearance-based):** Her görüntü bir "görsel kelime" listesine çevrilir (**bag of words**: bu desen, şu köşe tipi…). Yeni görüntünün kelimeleri eski düğümlerle karşılaştırılır. Bayes filtresi "bu yer daha önce görüldü" olasılığını hesaplar; eşik aşılınca aday bulunur.

**4. Doğrulama:** İki görüntünün özellik noktaları 3B'de eşleştirilir (PnP + RANSAC). Yeterli tutarlı nokta yoksa aday reddedilir. Yanlış bir döngü kapatma haritayı bozar; bu adım o yüzden önemli.

**5. Graf optimizasyonu:** Döngü kapanınca "başlangıçtan beri 2 m kaymışım" anlaşılır. Optimizasyon (g2o / GTSAM) bu hatayı tek noktaya değil, bütün yola paylaştırır. Harita düzelir.

**Bellek yönetimi:** "Real-Time" kısmı buradan geliyor. Eski ve az ziyaret edilen düğümler çalışma belleğinden uzun süreli belleğe taşınır; böylece harita büyüse de her kare sabit sürede işlenir.

## İki mod: bizim plan

| Mod | Ne zaman | Ne yapar |
|---|---|---|
| **Haritalama** | yarışmadan önce, parkuru bir/birkaç tur dolaşarak | harita (veritabanı, `~/.ros/rtabmap.db`) çıkarır |
| **Lokalizasyon** (`Mem/IncrementalMemory: false`) | yarış günü | haritayı değiştirmez; sadece "haritada neredeyim" cevabını verir |

Haritayı GPS ile **bir kez**, dikkatle `map`'e (GEOJSON koordinatlarına) hizalarsak, yarış günü RTAB-Map konumu doğrudan GEOJSON hedefleriyle karşılaştırılabilir.

## Bizim EKF'e nasıl bağlanır?

İki yol var (CLAUDE.md karar 4: EKF'e hız verilir, konum verilmez; ama mutlak kaynaklar istisna):

1. **VO hızı → yerel EKF** (twist): teker kaymasını yakalar. Teker + IMU + VO.
2. **Lokalizasyon konumu → global EKF** (pose): GPS gibi ama kaymasız. GPS'in yanına ikinci mutlak kaynak.

**TF kuralı (REP-105: her dönüşümün tek yayıncısı):** RTAB-Map varsayılan olarak `map → odom`'u kendisi yayınlar. Bizde bunu global EKF yayınlıyor. Ya RTAB-Map'te `publish_tf: false` olacak, ya da global EKF bırakacak. İkisi birden yayınlarsa TF titrer.

## Zayıf yönler (dikkat)

| Sorun | Neden | Bizde |
|---|---|---|
| Doku yok | özellik noktası çıkmaz | Gazebo'nun düz dünyasında ORB = 0 çıktı; `senaryo2`'de ~920; CARLA'da ilk karede ORB 2000 |
| Işık / mevsim değişimi | aynı yer farklı görünür | haritalama ile yarış arasında saat farkı |
| Güneş | Orbbec kızılötesi derinliği zayıflar | stereo ZED daha dayanıklı |
| Hareketli nesneler | yanlış özellik | diğer araçlar, yayalar |
| Tekrarlayan desen | yanlış döngü kapatma | aynı görünen bariyerler; doğrulama adımı önemli |
| İşlem gücü | Jetson Orin Nano 8 GB | çözünürlük / FPS düşürülebilir; alternatif cuVSLAM (GPU) |

## Durum ve sıradaki adımlar

- Henüz başlanmadı. Hazır olanlar:
  - CARLA'da Bee1 ZED stereo kamera görüntüsü
  - Gazebo'da senkron stereo (`stereo_sync`)
  - QoS dersi: büyük görüntüde abone **reliable** olmalı
- Açık hata: Gazebo `camera_info`'da Tx ve frame yanlış; RTAB-Map'ten önce düzeltilmeli.
- Plan:
  1. CARLA'da `camera_info`'yu doğrula
  2. Sadece stereo VO'yu çalıştır, kusursuz konumla karşılaştır
  3. Parkuru haritala
  4. Lokalizasyon modunda dene
  5. Global EKF'e bağla; ortalama hatanın 0,30 m'nin altına inip inmediğini ölç
- Alternatiflerle karşılaştırma (CLAUDE.md karar 1): ZED Positional Tracking, cuVSLAM.
