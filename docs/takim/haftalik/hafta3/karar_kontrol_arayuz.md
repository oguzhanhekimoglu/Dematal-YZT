# Karar & Kontrol — girdi / çıktı sözleşmesi (Hafta 3, TASLAK)

Sorumlu: **Oğuz Hekimoğlu**. Kaynak görev: `Hafta 3 - Toplantı Notları ve Çalışma Planı.pdf` (5 Aralık 2026).

> Bu belge **taslak**. Oğuz okuyup onaylayınca takıma gönderilecek. Amaç: herkes çıktısını hangi topic'e, hangi formatta, hangi
> sıklıkta vereceğini bilsin.

Bu hafta istenen üç şey ve durumu:

| İstenen | Durum |
|---|---|
| Karar yapısı (hangi durumda ne yapılır) | Var: davranış ağacı `mergen_ws/src/mergen_davranis` (`agaclar/yarisma.xml`, 26 test) |
| Direksiyon + hız kontrolü ilk prototipi | Var: `mergen_ws/src/mergen_kontrol` (Pure Pursuit + hız PID). CARLA ve Gazebo'da çalışıyor. **Gerçek araç adaptörü yok** |
| Diğer modüllerden gereken girdilerin listesi | Bu belge (aşağıda) |

---

## 1. Bizim çıktılarımız (ötekiler bunu dinler)

| Topic | Mesaj | Sıklık | İçerik |
|---|---|---|---|
| `/arac/komut` | `ackermann_msgs/AckermannDriveStamped` | 20 Hz | `drive.steering_angle` (rad, **+ sola**, REP-103), `drive.speed` (m/s, ≥ 0). Elektronik ekibin VESC/STM32 adaptörü bunu dinler |
| `/karar/durum` | `std_msgs/String` (JSON) | 10 Hz | Aktif sürüş durumu: `{"komut": {"mod", "hedef_hiz", "neden"}, "etkin_eylem", "mevcut_gorev", "lok_asama", "isik", "levha", "engel_mesafe_m", ...}` (ör. `rota_sur`, `kirmizi_isik`, `yolcu_indirme_bindirme`, `park`) |
| `/kontrol/durum` | `std_msgs/String` (JSON) | 20 Hz | Kontrolün iç durumu: hangi kaynak (rota / şerit / rota + şerit), kalan yol, yanal hata |

Güvenlik kuralı: `/arac/komut` 0,5 s gelmezse adaptör **frenlemeli** (CARLA ve Gazebo adaptörleri böyle yapıyor).

## 2. Bizim girdilerimiz (ötekilerden beklediğimiz)

Sütunlar: kim verir, topic, mesaj, en az sıklık. Zaman damgası (`header.stamp`) **zorunlu**: 1 s'den eski veri yok sayılır ve güvenli
varsayılana düşülür (ışık "yok", engel "yok" ...).

**Karar (Oğuz, 07.12.2026):** ışık algısı susarsa araç **devam eder** (ışık "yok" sayılır). Bilinen risk: kamera kavşağın önünde
susarsa araç kırmızıda geçebilir. Neden kabul edildi: algı her takıldığında yolda durmak da puan kaybettirir ve arkadan gelen için
tehlikelidir. Gerçek algı gelince yeniden bakılacak (seçenek: kavşağa yaklaşırken algı susarsa yavaşla/dur).

### Lokalizasyon & Global Path — Azra, Enes (Senaryo 1, 2, 5)
| Topic | Mesaj | Sıklık | Not |
|---|---|---|---|
| `/odometry/global` | `nav_msgs/Odometry` | ≥ 20 Hz | Çerçeve `map → base_link`; `base_link` = **arka aks ortası, yer seviyesi**. Konum + yön + hız. Kovaryans dolu olmalı (güvenilirlik kontrolü bununla) |
| `/plan` | `nav_msgs/Path` | rota değişince (`transient_local`) | `map` çerçevesinde, noktalar arası ≤ 1 m. Dönüş kaçınca yeni rota aynı topic'e |
| `/goals` | `geometry_msgs/PoseArray` | bir kez (`transient_local`) | GEOJSON görev noktaları `map`'te, sırayla; noktalar **aracın ön ucu** için |
| TF `map → odom → base_link` | | ≥ 20 Hz | Her dönüşümün tek yayıncısı |

### VSLAM — Kerem (Senaryo 3, 5)
GPS'siz senaryoda konum kaynağı VSLAM olur. Aynı sözleşme: `nav_msgs/Odometry`, `base_link` arka aks, ≥ 20 Hz. Kontrol düğümünün
`konum_topic` parametresiyle seçilir (kod değişmez). Başlangıçta GPS'le hizalanmış olmalı (`map` çerçevesi).

### Şerit — Bera (Senaryo 1, 3, 4, 5)
| Topic | Mesaj | Sıklık | Not |
|---|---|---|---|
| `/serit/durum` | `std_msgs/String` (JSON) | ≥ 15 Hz | `{"aci_rad": +sol, "guven": 0..1, "sapma_m": +sol, "kaynak": "..."}`. Şu an CARLA'daki osm algılayıcısı bunu yayınlıyor |
| `/serit/merkez` (öneri) | `nav_msgs/Path` | ≥ 15 Hz | Şerit merkez hattı, `base_link` çerçevesinde, 0–10 m ileri |

`guven` < 0,4 ise şerit kullanılmaz (rota devam eder; yalnız-şerit modunda araç durur).

### Levha + Işık — Bera (Senaryo 1, 3, 4, 5)
Standart arayüz `vision_msgs/Detection3DArray` (`base_link` çerçevesi, `header.stamp` zorunlu; `score < 0.5` ve `> 1 s` eski veri yok sayılır; yolumuzdaki `|y| < şerit yarısı + pay` en yakın tespit seçilir):

| Topic | Mesaj | Sıklık | İçerik |
|---|---|---|---|
| `/algi/isiklar` | `vision_msgs/Detection3DArray` | ≥ 10 Hz | `results[0].hypothesis.class_id`: `kirmizi` \| `sari` \| `yesil`, `score`, `pose`: ışığın / durma çizgisinin konumu (`base_link`). (CARLA GT: `/algi/gt/isiklar`) |
| `/algi/levhalar` | `vision_msgs/Detection3DArray` | ≥ 10 Hz | `class_id`: `dur` \| `yaya_gecidi` \| `hiz_sinir_20` \| `hiz_sinir_30` \| `park_yasak` \| `park` \| `durak` \| `girilmez` \| `sola_donulmez` \| `saga_donulmez`, `score`, `pose`: levha konumu (`base_link`). (CARLA GT: `/algi/gt/levhalar`) |

> Geriye dönük uyum: Eski `std_msgs/String` `/algi/isik`, `/algi/levha` ve `std_msgs/Float32` `/algi/levha_mesafe` topic'leri yedek olarak hâlâ dinlenir (`vision_msgs` öncelikli).

### Engel tespiti (stereo) — Bera (Senaryo 1, 2, 4, 5)
| Topic | Mesaj | Sıklık | Not |
|---|---|---|---|
| `/algi/engeller` | `vision_msgs/Detection3DArray` | ≥ 10 Hz | `base_link` çerçevesinde `class_id`: `statik` \| `arac` \| `yaya` \| `bilinmeyen`, `bbox.size`, `pose`, `score` (CARLA GT: `/algi/gt/engeller`). `yaya`/`arac` için fren mesafesi + 3 m kuralı uygulanır |
| `/algi/engel_mesafe` *(eski)* | `std_msgs/Float32` | ≥ 10 Hz | Yedek basit konu (`inf` = yok) |
| `/algi/yaya` *(eski)* | `std_msgs/Bool` | ≥ 10 Hz | Yedek basit konu |

### Araç (Elektronik ekip — Faruk CAN, Levent direksiyon feedback)
| Topic | Mesaj | Not |
|---|---|---|
| `/arac/durum` (öneri) | `ackermann_msgs/AckermannDriveStamped` | **Ölçülen** direksiyon açısı (rad, + sol) ve hız (m/s). Direksiyon feedback'i buradan gelir |
| teker odometrisi | `nav_msgs/Odometry` | Enkoderden; lokalizasyon kullanır |

Elektronik ekibe sorulacak: direksiyon tam sağ/sol kaç derece, açı → motor komutu nasıl; frende STM32'ye ne gider; CAN mesaj
biçimi (Faruk'un görevi ile birlikte).

## 3. Beş senaryo ve karar/kontrol

| Senaryo | Konum kaynağı | Sürüş kaynağı | Bizde durum |
|---|---|---|---|
| 1 Klasik (şerit + engel + waypoint + levha + ışık) | `/odometry/global` | Rota + Şerit (`hibrit`) | Çalışıyor (CARLA tam tur). Gerçek algı bekleniyor |
| 2 Dinamik path (şeritsiz, engelden kaçma) | `/odometry/global` | Rota | Rota çalışıyor; **engelden kaçma / yerel planlama (DWA vb.) yok** — sıradaki iş |
| 3 IMU + kamera, başta GPS sonra GPS'siz | VSLAM | Rota + Şerit | Kontrol hazır (`konum_topic`). VSLAM çıktısı bekleniyor |
| 4 Sürülebilir alan | — / yerel | Şerit / alan | Sürülebilir alan girdisi yok; tanımlanmalı (ör. `nav_msgs/OccupancyGrid`, `base_link`) |
| 5 VSLAM + GPS + görüntü işleme | VSLAM + GPS | Rota + Şerit | 1 ve 3'ün birleşimi |

## 4. Sprint için (PDF notu: kısa doküman + ekran kaydı "sonuçlar" klasörüne)
- Bu belge + davranış ağacı şeması (`mergen_davranis/README.md`).
- Ekran kaydı: kokpitten CARLA'da Rota + Şerit tam tur (iki durak, kırmızı ışık, park).
- "Neden bu teknoloji": BehaviorTree.CPP v4 (ROS 2 ve Nav2'nin standardı, Groot2 ile canlı izlenir, kurallar XML'de okunur), Pure Pursuit
  (az parametre, KTR'de seçilen, düşük hızda kararlı), PID (hız için yeterli, VESC ile uyumlu).
