# osm: klasik şerit takibi

| Soru | Cevap |
|---|---|
| Kutu | **Algı** (sonunda kendi Pure Pursuit'i de var, yani kontrolün bir kısmını da yapıyor) |
| Girdi → Çıktı | ön kamera resmi → şerit ortası eğrisi `y = a·x² + b·x + c` (metre) → direksiyon açısı |
| Alternatifine göre | Model ve eğitim gerektirmez, Jetson'da hızlı. Buna karşılık elle ayarlanmış eşikleri var ve yolun **düz** olduğunu varsayıyor. |

Kod: `carla/ros2_ws/src/demetal_lane/demetal_lane/osm_serit.py` (`SeritTakipci3D`). Sim uyarlaması `osm_uyarlama.py` (`lane_follow_node.py` → `/serit/durum` yayınlar, `mergen_kontrol` kullanır).
"osm" adının açılımı kodda yazmıyor; arkadaşa sorulacak. Takımın Drive'daki şerit kodundan geliyor.

## Adım adım

```
kamera resmi
  1. ilgi bölgesi (resmin %56–%96 yüksekliği)
  2. beyaz çizgi maskesi
  3. pikselden yere → metre cinsinden noktalar
  4. dilim dilim izleme + RANSAC eğri uydurma
  5. sol/sağ kararı, kontroller, hafıza, yumuşatma
  6. şerit ortası eğrisi
  7–9. Pure Pursuit → direksiyon
```

**1. İlgi bölgesi:** Üstte gökyüzü ve ufuk, en altta kaput var; ikisi de sadece gürültü katar.

**2. Beyaz çizgi maskesi:** Bir piksel ancak dört şartı birden sağlarsa çizgi sayılıyor:
- **CLAHE:** parlaklığı bölge bölge dengeler (gölge / güneş farkı azalır)
- **Top-hat:** çevresinden parlak olan *ince* şeyleri bulur
- **Yanal kontrast:** pikselin iki yanı daha koyu mu?
- **Renk:** parlak ama doygunluğu düşük (gri-beyaz)

Ayrıca yeşil (çim), kahverengi (toprak) ve kırmızı (bariyer) bölgelerin yakını eleniyor.

**3. Pikselden yere (osm'nin özü):** Kameradan pikselin yönünde bir ışın gönder, ışının yere (Z = 0) çarptığı noktayı bul.
Bunun için gerekenler: kamera iç parametreleri (`fx, cx, cy`), yükseklik (0,86 m) ve aşağı eğiklik (pitch ≈ −3°).
Resimde aşağıdaki pikseller yakındaki yere denk gelir. Yalnız 1,4–8,5 m ileri ve ±4,4 m yandaki noktalar tutulur.
**Varsayım: yol düz.** Tümsekte pitch değişirse bütün mesafeler kayar.

**4. Dilim dilim izleme + RANSAC:**
- 1,4 m'den 8,5 m'ye 0,45 m'lik dilimlerle ilerlenir. Her dilimde önceki dilimden tahmin edilen yerin etrafındaki dar bir koridora bakılır. İki küme varsa (şerit çizgisi + orta çizgi) tahmine en yakını seçilir.
- **RANSAC:** rastgele 2–3 nokta al, eğri çiz, eğriye 18 cm'den yakın kaç nokta var say. 40 kez dene, en çok noktayı toplayan eğriyi seç. Birkaç yanlış nokta (leke, yansıma) eğriyi bozamaz.
- Eğrinin katsayılarının anlamı: `c` = çizgi şu an ne kadar yanımızda, `b` = ne kadar açılıyız, `a` = viraj.

**5. Karar ve hafıza:**

| Durum | Ne olur |
|---|---|
| IKI_SERIT | İki çizgi, aralarındaki mesafe makul bir şerit genişliği (≈1,85–3,95 m). Ortak eğim ve kıvrım verilir. |
| TEK_SERIT | Tek çizgi bulundu; diğeri şerit genişliği kadar kaydırılarak tahmin edilir. |
| TAHMIN | Çizgi yok; son şerit **25 kare** boyunca kullanılır ("3D HAFIZA", güven azalarak). |
| KAYIP | Hafıza bitti, direksiyon 0. **Kavşakta bariyere gitme sebebi bu.** |

Korumalar: merkez bir karede en fazla 0,45 m sıçrayabilir; eğriler eskisiyle harmanlanır (virajda %52, düzde %30 yeni).

**6. Şerit ortası:** `0,52·sol + 0,48·sağ`. Biraz sola kaydırılmış; sağdaki bariyerden pay bırakmak için.

**7–9. Pure Pursuit:** Ayrı notta: [kontrol-pure-pursuit.md](kontrol-pure-pursuit.md) ("osm'deki hali" bölümü).

## YOLO yolu ile farkı

YOLO yalnızca 2. adımın yerini alıyor (maske). Ardından piksel cinsinden "sol çizgi / sağ çizgi / orta" hesaplanıyor ve direksiyon `sapma_piksel × Kp` ile (P kontrol) bulunuyor; metreye geçiş ve Pure Pursuit yok.
CARLA'da YOLO çizgileri iyi gördü ama araç 68 m'de yoldan çıktı; osm 245 m gitti. Fark büyük ihtimalle algıdan değil, sonraki adımlardan. Bunu test eden bir deney: YOLO maskesini osm'nin 3–9. adımlarına vermek.
