# ROS 2 Dağıtım Seçimi — Test Raporu

**Demetal - YZT · Robotaksi yazılım · 04.12.2026**
Hazırlayan: lokalizasyon sorumlusu (testler bu bilgisayarda, Docker ile)

---

## 1. Kısa sonuç

> **Öneri: ROS 2 Jazzy (Ubuntu 24.04)**, iki koşulla:
> 1. Araçtaki Jetson Orin Nano'ya **JetPack 7.2** kurulabiliyor olmalı (kaynaklara göre NVMe SSD gerekebilir).
> 2. Yarışma tarihi Humble'ın destek sonundan (**05.2027**) sonra olmalı. Bu durumda Humble yarışma gününde desteği bitmiş olur.
>
> Koşullardan biri sağlanmazsa **Humble** güvenli seçenektir: her şeyimiz şu an Humble'da çalışıyor.

Testlerden çıkan üç ana bulgu:

- **Bizim kodumuz dağıtıma bağlı değil.** Engelden kaçınma kodu ve lokalizasyon zinciri Humble, Jazzy ve Kilted'de **tek satır değişmeden** aynı sonucu verdi. Lokalizasyonda fark 1 cm'nin altında.
- **Geçişin bütün maliyeti simülatörde.** Jazzy'de eski Gazebo (Classic) yok; simülasyonu yeni Gazebo'ya taşımak gerekiyor. TurtleBot için bu yaklaşık bir günlük iş oldu.
- **Desteği biten dağıtım fiilen çürüyor.** Iron'da (destek 11.2024'te bitti) TurtleBot3 hiç kurulamadı, çünkü gerekli paket depoda yok.

---

## 2. Soru ve adaylar

**Soru:** Takım hangi ROS 2 dağıtımını kullanmalı (bilgisayarlar + araçtaki Jetson)?

| Dağıtım | Ubuntu | Tür | Destek sonu | Durum |
|---|---|---|---|---|
| Humble | 22.04 | LTS | **05.2027** | şu an kullandığımız |
| Iron | 22.04 | ara sürüm | 11.2024 | bitti |
| Jazzy | 24.04 | LTS | **05.2029** | takımın önerisi |
| Kilted | 24.04 | ara sürüm | 11.2026 | bitti |
| Rolling | 26.04 (04.12.2026 itibarıyla) | geliştirme dalı | yok | kapsam dışı: 22.04/24.04'te değil, kararlı değil |
| Lyrical | 26.04 | LTS | 05.2031 | ayrıca bakıldı: Jetson'da 26.04 yok |

Desteği bitmiş dağıtımlar da test edildi ki "neden elendi" sorusu ölçümle cevaplansın.

---

## 3. Yöntem: beş seviye

| Seviye | Soru | Nasıl |
|---|---|---|
| 1 | İhtiyacımız olan paketler var mı? | Her dağıtımın resmi Docker imajında 19 paket için `apt-cache policy` |
| 2 | Basit bir robot simülasyonu kalkıyor mu? | TurtleBot3 + bizim engelden kaçınma kodumuz (`mergen-01`) |
| 3 | **Bizim lokalizasyonumuz** aynı çalışıyor mu? | Humble simülasyonunda bir sürüşün sensör kaydı (rosbag). Aynı kayıt her dağıtımda EKF zincirine oynatıldı |
| 4 | Robot davranışı aynı mı? | 9 senaryo (slalom, koridor, çıkmaz, yaya…), aynı süre, aynı hedef |
| 5 | Gerçek araç ve ekosistem | Jetson / JetPack, ZED sürücüsü, Isaac ROS (web kaynakları) |

**Neden Docker?** Bilgisayar Ubuntu 22.04. 24.04 dağıtımlarını bilgisayarı bozmadan denemenin yolu bu. Humble da Docker'da koşturuldu ki dört dağıtım **aynı koşullarda** test edilsin.

**Neden kayıt oynatma (seviye 3)?** Girdi birebir aynı olunca çıkan fark yalnız dağıtımdan gelir. Ayrıca bizim simülatör (Gazebo Classic) Jazzy'de yok; kayıt bu engeli de aşıyor.

---

## 4. Sonuçlar

### 4.1 Seviye 1: paketler (19 paket)

| Dağıtım | Eksik paketler |
|---|---|
| Humble | **yok** |
| Iron | `turtlebot3` (ayrıca `turtlebot3-description`, seviye 2'de ortaya çıktı) |
| Jazzy | `gazebo-ros-pkgs` (eski Gazebo Classic) |
| Kilted | `gazebo-ros-pkgs`, `behaviortree-cpp-v3` |
| Rolling | 8 paket (Nav2, TurtleBot3, SLAM paketleri, u-blox…) |

- Lokalizasyonun çekirdeği (`robot_localization`, `rtabmap-ros`, `imu-tools`, `nmea-navsat-driver`) hepsinde var.
- **KTR'deki davranış ağacı kütüphanesi `behaviortree_cpp_v3`** Humble ve Jazzy'de var, Kilted'den sonra yok. Uzun vadede v4'e geçmek gerekecek.
- Iron'da paketlerin derleme tarihi 11.2024'te donmuş. Örneğin `rtabmap-ros` Iron'da 0.21, diğerlerinde 0.23.

Tam tablo: `tools/dagitim/sonuc_seviye1_dort.md`

### 4.2 Seviye 2 + 4: TurtleBot3, 9 senaryo

Her koşu 125 s, hedef x = 17 m. Sayılar: engele en yakın yaklaşma. ✅ = hedefe vardı, temas yok.

| Senaryo | Humble (Classic 11) | Iron | Kilted (Gazebo Ionic) | Jazzy (Gazebo Harmonic) |
|---|---|---|---|---|
| w1 boş | ✅ | ❌ kurulamadı | ✅ | ✅ |
| w2 slalom | ✅ 0,25 m | ❌ | ✅ 0,25 m | ✅ 0,25 m |
| w3 koridor | ✅ 0,38 m | ❌ | ✅ 0,39 m | ✅ 0,39 m |
| w4 şerit kapalı | ✅ 0,47 m | ❌ | ✅ 0,47 m | ✅ 0,48 m |
| w5 çıkmaz | ✅ 0,26 m | ❌ | ✅ 0,25 m | ✅ 0,25 m |
| w6 sık engel | ✅ 0,26 m | ❌ | ✅ 0,25 m | ✅ 0,25 m |
| w7 kapan cebi* | varmadı, **sürttü** 0,13 m | ❌ | varmadı, 0,26 m | varmadı, 0,25 m |
| w8 yaya geçişi | ✅ 0,99 m | ❌ | ✅ 1,01 m | ✅ 1,01 m |
| w9 parkur | ✅ 0,26 m | ❌ | ✅ 0,25 m | ✅ 0,24 m |

\* w7 bilerek çözümsüz kurulmuş bir "yerel minimum" senaryosu. Hiçbir dağıtımda hedefe varılamıyor ve sonucu koşudan koşuya değişiyor: 17.11'deki Humble koşusunda temas yoktu, bugün sürttü. Dağıtım farkı olarak yorumlanmamalı.

- Robot kodu (1555 satır Python + 3 ROS düğümü) **değişmedi**. 50 birim testi hepsinde geçiyor.
- Jazzy / Kilted için yapılan değişiklikler yalnız simülatörde:
  - `ros_gz_bridge` ile konu köprüsü
  - dünya dosyasına fizik ve sensör eklentileri
  - yaya için yeni hareket yöntemi
  - `GZ_SIM_RESOURCE_PATH`

  Ayrıntı: `tools/dagitim/mergen-jazzy/README.md`.
- Jazzy'deki TurtleBot3 hız komutunu `TwistStamped` olarak bekliyor (Humble'da `Twist`). Nav2 ile çalışırken dikkat edilmeli.

### 4.3 Seviye 3: bizim lokalizasyonumuz (aynı kayıt, her dağıtımda 3 koşu)

Kayıt: 171 m'lik sürüş, gerçekçi sensör hataları, **RTK'sız GPS (~0,8 m kayma)**. Zincir: teker odometrisi + IMU sapma düzeltmesi + yerel EKF + global EKF + `navsat_transform` + GPS'ten yön bulma.

| Dağıtım | `robot_localization` | Global EKF ort. hata | Global EKF max | Yerel EKF ort. hata |
|---|---|---|---|---|
| Humble | 3.5.5 | 0,288 m | 0,64 m | 1,35 m |
| Iron | 3.7.1 | 0,287 – 0,288 m | 0,62 – 0,64 m | 1,28 – 1,35 m |
| Jazzy | 3.8.4 | 0,291 – 0,299 m | 0,63 – 0,66 m | 1,17 – 1,35 m |
| Kilted | 3.9.5 | 0,291 – 0,300 m | 0,63 – 0,68 m | 1,34 – 1,35 m |

- **Global EKF** (yarışmada konumu veren filtre) dört dağıtımda **1 cm içinde aynı**. Humble'ın yoluna göre fark %95 oranında 1–7 cm.
- Yön bulma dört dağıtımda da aynı yönü verdi (−179,7° … −179,9°).
- Yerel EKF bazı koşularda 0,1–0,4 m oynuyor. Bu dağıtıma bağlı değil (Iron ve Jazzy'de oldu, Kilted'de olmadı). Muhtemel sebep: başlangıçta jiroskop sapmasının ölçüldüğü anın zamanlaması. Ayrıca incelenecek.
- **Ölçüm notu:** Önce aynı dağıtımda (Humble) 3 koşu yapıldı. Koşudan koşuya fark milimetre düzeyinde, tek istisna datum anındaki sıçramanın 20 ms kayması. Dağıtım farkı bu "gürültü tabanına" göre yorumlandı.

Tablolar: `tools/dagitim/seviye3/sonuc/ozet.md`

### 4.4 Seviye 5: gerçek araç ve ekosistem (web kaynakları; doğrulanmalı)

| Kriter | Humble | Jazzy |
|---|---|---|
| Destek sonu | **05.2027** | 05.2029 |
| Jetson Orin'de doğal JetPack | JetPack 6.x (22.04) | JetPack 7.2 (24.04, 06.2026) |
| ZED kamera sürücüsü | resmi destek | resmi destek |
| **Isaac ROS (cuVSLAM)** Orin'de | 3.2 (eski dal) | **4.6** (08.2026, güncel dal) |
| Simülatör | Gazebo Classic 11 (desteği 01.2025'te bitti) | Gazebo Harmonic |
| `behaviortree_cpp_v3` (KTR) | var | var |

Kaynaklar ve notlar: `tools/dagitim/dis_kriterler.md`

---

## 5. Değerlendirme

| Kriter | Ağırlık | Humble | Jazzy | Not |
|---|---|---|---|---|
| Bizim kod çalışıyor mu | yüksek | ✅ | ✅ | ölçüldü, fark yok |
| Paketler | yüksek | ✅ 19/19 | ✅ 18/19 | Jazzy'de yalnız Gazebo Classic yok |
| Yarışma günü desteği | yüksek | ⚠️ 05.2027'de bitiyor | ✅ 2029 | yarışma tarihine bağlı |
| Görsel SLAM yolu (Isaac ROS) | orta | ⚠️ 3.2'de donuk | ✅ güncel | VSLAM planımız için önemli |
| Jetson'a geçiş maliyeti | yüksek | ✅ JetPack 6 ise yok | ⚠️ JetPack 7.2 kurulumu, NVMe? | **kaptana sorulacak** |
| Simülasyon taşıma | orta | ✅ yok | ⚠️ `cart_sim` Harmonic'e taşınmalı | TurtleBot'ta ~1 gün sürdü |
| Takımın mevcut bilgisi | orta | ✅ | ◐ | ROS API'si neredeyse aynı |

### Humble lehine en güçlü argümanlar (dürüstçe)

1. **Şu an çalışan her şey Humble'da:** `mergen_ws`, CARLA köprüsü, Gazebo Classic simülasyonu. Yarışmaya yakın bir dönemde dağıtım değiştirmek risktir.
2. Jetson'da JetPack 6 kuruluysa Humble **sıfır kurulum** demek. JetPack 7.2 ise Orin Nano için yeni, kaynaklar çelişkili, NVMe gerekebilir.
3. Destek sonu, kurulu sistemin çalışmayı bırakması demek değil: paketler apt'te kalır. Risk yeni hata düzeltmelerinin gelmemesi.

### Jazzy lehine en güçlü argümanlar

1. Kodumuz **değişmeden** çalışıyor (ölçüldü). Geçiş maliyeti simülatör ve Jetson kurulumu ile sınırlı.
2. Yarışma 05.2027'den sonraysa Humble desteği bitmiş bir dağıtım olur. Iron'da bunun ne demek olduğunu gördük: paketler donuyor, eksik paket eklenmiyor.
3. Görsel SLAM için NVIDIA'nın güncel dalı (Isaac ROS 4.x) Orin'de yalnız Jazzy'de.
4. Gazebo Classic'in desteği zaten bitti. Simülasyonu bir gün taşımak zorundayız; erken taşımak daha ucuz.

---

## 6. Öneri ve sonraki adımlar

**Öneri: Jazzy.** Karardan önce iki soru cevaplanmalı:

1. **Jetson:** `cat /etc/nv_tegra_release` çıktısı ne? Araçta NVMe SSD var mı? JetPack 7.2 Orin Nano'ya kurulabiliyor mu? (Bir gün ayırıp denemek gerekir.)
2. **Yarışma tarihi:** 05.2027'den önce mi sonra mı?

| Durum | Karar |
|---|---|
| JetPack 7.2 kurulabiliyor **ve** yarışma 05.2027 sonrası | **Jazzy**: önce Jetson, sonra `cart_sim` Harmonic'e |
| JetPack 7.2 kurulamıyor | **Humble**: Jetson'da JetPack 6; Isaac ROS 3.2 ile yetin |
| Yarışma 05.2027 öncesi | **Humble** yeterli; yarışmadan sonra Jazzy'ye geç |

Hangisi seçilirse seçilsin, **takımın tamamı aynı dağıtımda** olmalı (bilgisayarlar + Jetson).

Jazzy seçilirse iş listesi:
- Jetson'a JetPack 7.2 + ROS 2 Jazzy, sürücüleri doğrula: ZED, VESC, radar, GPS, IMU
- `cart_sim`'i Gazebo Harmonic'e taşı (TurtleBot portu rehber: `tools/dagitim/mergen-jazzy/README.md`)
- `cmd_vel` için `Twist` / `TwistStamped` kararı
- `behaviortree_cpp_v3` → v4 planı

---

## 7. Tekrar üretmek

```bash
# Seviye 1: paketler
sg docker -c "CIKTI_ADI=sonuc.md bash tools/dagitim/paket_kontrol.sh humble iron jazzy kilted rolling"
# Seviye 2+4: TurtleBot3, 9 senaryo
cd tools/dagitim/mergen-klasik && DAGITIM=humble ./toplu_test.sh     # Gazebo Classic
cd tools/dagitim/mergen-jazzy  && DAGITIM=jazzy  ./toplu_test.sh     # yeni Gazebo (kilted de olur)
./calistir.sh w2_cone_slalom gui                                      # pencereli izlemek için
# Seviye 3: lokalizasyon
tools/clean_sim.sh; tools/dagitim/seviye3/kaydet.sh                   # Humble'da kayıt (bilgisayarda)
tools/dagitim/seviye3/oynat.sh jazzy 1                                # her dağıtımda oynat
python3 tools/dagitim/seviye3/karsilastir.py
```

Sınırlar:
- Testler simülasyonda ve bir dizüstü bilgisayarda yapıldı. Jetson üzerinde performans ölçülmedi.
- TurtleBot senaryolarında her dağıtımda tek koşu var; lokalizasyonda 3 koşu.
- Seviye 5 web kaynaklarına dayanıyor, bir kısmı üçüncü taraf.
