# PID: hata → düzeltme

| Soru | Cevap |
|---|---|
| Kutu | **Kontrol** (bizde boylamsal: gaz / fren) |
| Girdi → Çıktı | hedef değer − ölçülen değer (hata) → komut (gaz veya fren) |
| Alternatifine göre | Sistemin matematiksel modelini bilmeden çalışır; dünyada en çok kullanılan kontrolcü. Buna karşılık üç kazancın ayarlanması gerekir ve geleceği planlamaz (MPC planlar). |

## Günlük hayattan örnek

Duşta suyun sıcaklığını ayarlıyorsun. Hedef 38 °C.
- Su çok soğuk → musluğu **çok** çevirirsin, biraz soğuk → **az** çevirirsin. Bu **P**.
- Bir süredir hep biraz soğuk kalıyor → yavaş yavaş biraz daha çevirirsin. Bu **I**.
- Sıcaklık hızla yükseliyor → hedefe varmadan çevirmeyi bırakırsın, yoksa haşlanırsın. Bu **D**.

## Formül

```
hata  e(t) = hedef − ölçülen

u(t) = Kp·e(t)  +  Ki·∫e dt  +  Kd·de/dt
         P            I            D
       şimdi       geçmiş       gelecek
```

| Terim | Neye bakar | Ne işe yarar | Fazlası |
|---|---|---|---|
| **P** (oransal) | şu anki hata | hatayla orantılı it | salınım, aşma (overshoot) |
| **I** (integral) | birikmiş hata | kalıcı hatayı sıfırlar | yavaş salınım, "windup" |
| **D** (türev) | hatanın değişim hızı | hedefe yaklaşırken frenler (sönümleme) | gürültüyü büyütür, titreme |

## Neden sadece P yetmez? (I'nın görevi)

Araç yokuş çıkıyor, hedef hız 3 m/s. Yokuşu tutmak için sürekli biraz gaz gerekiyor, ör. 0,3.
Sadece P varsa `u = Kp·e`. 0,3 gaz verebilmesi için hatanın sıfır **olmaması** gerekir: Kp = 1 ise e = 0,3 m/s. Araç sonsuza kadar 2,7 m/s'de kalır. Buna **kalıcı hata** denir.
I terimi hatayı topladıkça büyür ve o 0,3'ü kendisi verir; hata sıfıra iner.

## Pratik tuzaklar

- **Integral windup:** Araç fren yaparken veya duvara dayanmışken hata uzun süre büyük kalır, integral çok şişer. Engel kalkınca araç fırlar. Çözüm: integrali sınırla (clamp) veya araç dururken sıfırla.
- **Türevde gürültü:** Hız ölçümü gürültülüyse `de/dt` zıplar. Çözüm: D'yi süz (alçak geçiren filtre) veya hiç kullanma (PI).
- **Doyma:** Gaz 0–1 arası. Kontrolcü 3 istese de 1 verilir; buna göre integral de durdurulmalı.

## Kod (ayrık zamanlı, döngü her `dt` saniyede bir)

```python
hata = v_hedef - v_olculen
integral = clip(integral + hata * dt, -I_MAX, I_MAX)      # windup koruması
turev = (hata - onceki_hata) / dt
onceki_hata = hata
u = Kp * hata + Ki * integral + Kd * turev
if u >= 0: gaz, fren = min(u, GAZ_MAX), 0
else:      gaz, fren = 0, min(-u, 1)
```

## Projede

- **Ortak hız PID (`mergen_kontrol/hiz_pid.py`):** Hem CARLA köprüsü (`ortak` modu, `carla_bridge.py`) hem Gazebo adaptörü (`gazebo_adaptor.py`) ortak `HizPID` sınıfını kullanır (**PI** hız kontrolü: `Kp = 0,25`, `Ki = 0,05`, integral ±5 ile sınırlı; `u ≥ 0 → gaz` en fazla 0,6, `u < 0 → fren`). Virajda hedef hızı `yol_takip.py` düşürür.
- **Takımın aracı** (KTR 7.2.6-D): aynı mantık, Kp = 1,25. Pozitif u → VESC (motor torku), negatif u → STM32 (fren aktüatörü). Levhadaki hız sınırı PID'nin üst limitini belirliyor.
- **Durağa yanaşma** (KTR 7.3.3): son 1 m'de Pure Pursuit bırakılıyor; hata = derinlik kamerasıyla ölçülen mesafe − hedef mesafe (10 cm).
- YOLO şerit yolundaki `açı = sapma × Kp` aslında sadece P'den oluşan bir PID: direksiyonu PID ile de yönetmek mümkün.

## Lokalizasyonla bağı

PID'nin "ölçülen hız"ı teker enkoderinden / VESC'ten gelir. Aynı sensör bizim teker odometrisinin de girdisi. Teker yarıçapı %2 yanlışsa hem konum %2 kayar hem de araç hedef hızdan %2 farklı gider.

## Ayar (tuning) sırası

1. Ki = Kd = 0. Kp'yi araç hedefe hızlı ama salınımsız varana kadar artır.
2. Aşma (overshoot) varsa biraz Kd ekle.
3. Kalıcı hata varsa küçük bir Ki ekle.

Bilinen yöntem: Ziegler–Nichols (salınım başlayana kadar Kp'yi artırıp oradan hesaplamak). Gerçek araçta önce simde dene.
