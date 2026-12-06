# Pure Pursuit: yanal kontrol (direksiyon)

| Soru | Cevap |
|---|---|
| Kutu | **Kontrol** (yanal: sağa/sola) |
| Girdi → Çıktı | aracın önündeki bir hedef nokta (araca göre x ileri, y sol) → direksiyon açısı δ |
| Alternatifine göre | Çok basit, kararlı, ayarı az (tek önemli parametre: bakış mesafesi). Virajda içeriden keser. Stanley daha sıkı izler; MPC en iyisini hesaplar ama ağırdır. |

## Fikir

"İleride, yolun üstünde bir nokta seç. Aracı o noktaya götürecek **çemberi** bul. Direksiyonu o çemberi çizecek kadar çevir. Bir sonraki karede yeniden yap."

Araç sürekli önündeki noktayı "kovalar"; adı bu yüzden Pure Pursuit (saf takip).

## Geometri

Başlangıç noktası **arka aks** (bizde `base_link`), araç +X'e bakıyor, hedef (x, y).
Çember arka akstan geçer, orada aracın yönüne teğettir (araç yana kayamaz) ve hedeften geçer. Bu üç şart tek bir çember verir:

```
                    ● hedef (x, y)
                  ╱
                ╱    Ld = √(x² + y²)   bakış mesafesi
              ╱  α
   ═══[araç]●───────────→ X (aracın baktığı yön)

   eğrilik  κ = 1/R = 2·y / Ld²   ( = 2·sin α / Ld )
```

**Bisiklet modeli:** Ön teker δ kadar dönünce araç R yarıçaplı çember çizer: `tan δ = L / R`. L dingil mesafesi.

```
δ = atan( L · 2·y / Ld² )
```

**Örnek:** hedef 5 m ileride, 0,5 m solda, L = 1,5 m → κ = 2·0,5 / 25,25 = 0,0396 (R ≈ 25 m) → δ = atan(0,059) ≈ **3,4°**.

## Bakış mesafesi Ld

| Ld | Sonuç |
|---|---|
| kısa | küçük sapmaya büyük açı; zikzak; noktayı geçince şeritten çıkabilir |
| uzun | yumuşak, ama virajın içinden keser; noktaya varana kadar şeritten çıkabilir |

Genelde hıza bağlanır: `Ld = Ld_min + k·v`. Takımın KTR'si: k = 0,45, L = 1,15 m. Ortak kontrol (`mergen_kontrol/yol_takip.py`): `Ld = 3 + 0,8·v`.

## Projede iki kullanım: aynı formül, farklı hedef kaynağı

| | Şerit modu (osm) | Rota modu (`mergen_kontrol`) |
|---|---|---|
| Hedef nokta nereden? | kameradan (şerit eğrisi, araca göre → `/serit/durum`) | haritadan (`/plan`, `mergen_planlama`) |
| Aracın kendi konumu gerekli mi? | hayır | **evet**: lokalizasyon |
| Ne zaman bozulur? | çizgi yoksa (kavşak) | konum hatalıysa (GPS kayması) |

Rota modunda hedef noktanın araca göre (x, y)'si **lokalizasyonun verdiği konum ve yönle** hesaplanır. Konum 0,5 m kaymışsa araç da 0,5 m kayık sürer; yön 2° yanlışsa hedef yanlış tarafta görünür. Lokalizasyonun kalitesi doğrudan buraya girer.

## osm'deki hali (standarttan farkları)

```python
x_bakis = clip(5,2 − |κ_yol|·18, 3,2 ... 5,2)     # virajda daha yakına bak (hıza değil, virajın keskinliğine bağlı)
y_bakis = şerit_ortası(x_bakis)
pp_kappa = 2·y_bakis / (x_bakis² + y_bakis²)
aci = atan(2,10 · pp_kappa) · 1,85               # L = 2,10 m ve ×1,85 kazanç
aci = 0,42·aci + 0,58·onceki;  adım ≤ 4,5°/kare  # yumuşatma
```

- L = 2,10 ve ×1,85 birlikte, geometrinin söylediğinin yaklaşık 2,6 katı direksiyon veriyor (CARLA aracının gerçek L'si 1,50 m). Örnekte 3,4° yerine 8,8°.
- Tahmin (ölçülmedi): yumuşatma ve köprünün direksiyon hız sınırı tepkiyi geciktiriyor; fazla kazanç bunu telafi ediyor.
- X kameradan ölçülüyor, arka akstan değil. Formül arka aksı varsayıyor.
- Bizim araca taşınırken L ve kazanç yeniden ayarlanmalı.
