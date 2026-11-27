# Lokalizasyon Çalışma Notları — 01

Bu dosya, TEKNOFEST Robotaksi (Özgün Araç + ROS 2) lokalizasyon çalışma sürecindeki tüm temel konu anlatımlarını sırayla içerir.

---

## 1. Araştırılacak 5 Temel Konu

Saat 12:00'ye kadar sırayla araştırıp *"aa bu böyleymiş"* diyeceğin **5 konu**:

1. **Konu 1 — Odometri & Drift**
   - **Arat:** `autonomous vehicle localization explained` · `wheel odometry drift`
   - **Arayacağın cevap:** Araba sadece tekerlek dönüşünü sayarak yerini bulmaya çalışırsa neden zamanla sapıyor?

2. **Konu 2 — RTK-GPS & IMU**
   - **Arat:** `how RTK GPS works` · `how IMU sensor works`
   - **Arayacağın cevap:** Normal GPS neden metrelerce saparken RTK nasıl santimetreye iniyor? Tünelde GPS gidince IMU ne işe yarıyor?

3. **Konu 3 — Kalman Filtresi (Sensör Füzyonu)**
   - **Arat:** `Understanding Kalman Filters MATLAB` *(YouTube'da ilk 2 video çok görsel ve sade)*
   - **Arayacağın cevap:** Tek başına kusurlu olan sensörleri (GPS + IMU + tekerlek) birleştirince nasıl daha doğru konum çıkıyor?

4. **Konu 4 — ROS 2 TF2 (`map → odom → base_link`)**
   - **Arat:** `ROS 2 TF2 explained` · `ROS map odom base_link`
   - **Arayacağın cevap:** Sensörlerin araca göre konumları nasıl tutuluyor, `map` ve `odom` neden iki ayrı şey?

5. **Konu 5 — Visual SLAM (VSLAM)**
   - **Arat:** `Visual SLAM explained`
   - **Arayacağın cevap:** Araçta LiDAR yok; sadece kamerayla (ZED / Orbbec) etrafı haritalayıp yerini bulmak nasıl çalışıyor?

---

## 2. RTK-GPS, IMU ve Kalman Filtresi (Temel Sezgi)

### 2.1. RTK-GPS Nedir? (Normal GPS'ten Farkı Ne?)

**Normal GPS neden sapar?**
Uzaydaki uydular sürekli radyo sinyali yollar. Arabadaki GPS alıcısı *"bu sinyal bana kaç saniyede ulaştı?"* hesabıyla yerini bulur.
Sorun şu: Sinyal atmosferden geçerken biraz gecikir ve bükülür. Bu yüzden normal GPS (telefonundaki gibi) **1.5 – 3 metre** yanılır.
Yarışmada yolcu durağı toleransı **±1 metre** — normal GPS ile araba durağı tutturamaz, hatta kendini yan şeritte sanır.

**RTK bunu nasıl ±2 cm'e indiriyor?**
Pistin yakınında yeri milimetresine kadar **kesin bilinen sabit bir baz istasyonu** olur (ya da internetten bu düzeltmeyi veren istasyonlara bağlanılır).
1. O sabit istasyon da aynı uyduları dinler.
2. Uydular ona mesela *"sen gerçek yerinden 1.8 m kuzeydesin"* diye hatalı bir ölçüm verir.
3. Baz istasyonu anında der ki: *"Aha, şu an atmosfer herkesi 1.8 m kuzeye kaydırıyor!"* ve bu **düzeltme bilgisini** senin arabana yollar.
4. Araban kendi ölçümünden o 1.8 m hatayı çıkarır → sonuç **±2 cm**!

**Bilmen gereken 3 GPS durumu:**
- **Single (Normal):** Düzeltme yok → ~1.5–3 m hata.
- **RTK-Float:** Düzeltme geliyor ama kilit tam oturmamış → ~20–50 cm hata.
- **RTK-Fix:** Tam kilitli → **~2 cm hata** (istediğimiz bu).

**Tek zayıf yanı:** Tünelde, kapalı alanda, yüksek duvar dibinde uyduyu göremeyince **kesilir**.

---

### 2.2. IMU Nedir? (Tünelde GPS Gidince Ne İşe Yarar?)

**Benzetme:** Gözlerini kapatıp arabada oturduğunu düşün. Dışarıyı görmüyorsun ama:
- Gaza basınca koltuğa yapışıyorsun → **ivmeyi** hissediyorsun.
- Sola dönünce sağa yatıyorsun → **dönüşü** hissediyorsun.

İşte **IMU**, arabanın iç kulağıdır. İçinde 3 küçük sensör vardır:
1. **İvmeölçer:** İleri-geri, sağa-sola hızlanmayı ölçer.
2. **Jiroskop:** Arabanın saniyede kaç derece döndüğünü (burnunun yönünü) ölçer.
3. **Manyetometre:** Dijital pusula (kuzeyi gösterir) — *ama elektrikli araçta motor/kablolar manyetik gürültü yaptığı için genelde pek güvenilmez.*

**Tünelde ne yapar?**
Tünele girince GPS gider. IMU dış dünyaya bakmadığı için çalışmaya devam eder (saniyede ~100 kez *"şu kadar döndük"* der). Tekerlek enkoderi de *"şu kadar metre ilerledik"* der. İkisi birlikte arabayı GPS olmadan kısa süre taşır. Buna **Dead Reckoning (körlemesine iz sürme)** denir.

**Tek zayıf yanı (Drift / Sürüklenme):**
Gözün kapalı 5 saniye yürürsen hedefe yakın durursun ama 2 dakika yürürsen bambaşka yere gidersin. IMU'da da küçücük hatalar üst üste birikip zamanla büyür; o yüzden tek başına uzun süre yetmez.

---

### 2.3. Kalman Filtresi (EKF) & Sensör Füzyonu Nedir?

Elinde **3 sensör** var ve üçü de tek başına kusurlu:
- **RTK-GPS:** Çok doğru ama yavaş (10 Hz), tünelde kesilir, geri gelince anlık sıçrayabilir.
- **Tekerlek (Enkoder/VESC):** Hızlı (50 Hz), tünelde de çalışır ama lastik kayarsa yanılır.
- **IMU:** Çok hızlı (100 Hz), dönüşü harika ölçer ama zamanla kayar.

**Kalman Filtresi**, bu üçünü birleştiren **"güven puanlı akıllı ortalama"** makinesidir. Saniyede onlarca kez şu 2 adımı tekrarlar:

1. **Tahmin (Predict):** *"Az önce buradaydım. Tekerlek 1 m gittik dedi, IMU da 5° sola döndük dedi → o zaman şu an ŞURADAYIM."*
2. **Düzeltme (Update):** O sırada GPS'ten veri gelir: *"Hayır, sen 10 cm daha sağdasın."*

Filtre ikisine bakıp **"Hangisine ne kadar güveneyim?"** diye sorar:
- **GPS RTK-Fix'teyse** (güveni yüksek) → GPS'e çok güvenir, biriken küçük kaymayı anında düzeltir.
- **Tüneldeysek** (GPS yok / güveni sıfır) → GPS'i yok sayar, sadece IMU + tekerlekle pürüzsüz devam eder.

> Bu "sensöre ne kadar güveniyorum?" sayısına teknik olarak **Kovaryans (belirsizlik)** denir. Belirsizlik küçükse filtre o sensöre daha çok inanır.

**Neden "EKF" (Extended Kalman Filter) deniyor?**
Normal Kalman sadece dümdüz giden hareketlerde çalışır. Araba direksiyon kırıp viraj döndüğü için hareket doğrusal değildir; **EKF** bunun virajlı/dönüşlü araçlara uyarlanmış halidir.

**ROS 2'de bunu sıfırdan mı yazıyoruz?**
Hayır. ROS 2'de hazır standart paket olan **`robot_localization`** (içindeki EKF düğümü) kullanılır; bizim işimiz sensörleri ona doğru bağlamak ve güven ayarlarını yapmak.

#### Gruba / Kaptana Özet Mesaj Taslağı

> *"Lokalizasyon tarafında temel sensörleri ve füzyon mantığını araştırdım:*
> - ***RTK-GPS:** Normal GPS atmosfer gecikmesinden dolayı 1.5–3 m sapıyor, RTK baz istasyonu düzeltmesiyle RTK-Fix modunda ±2 cm'e iniyor ama tünel/kapalı alanda kesiliyor.*
> - ***IMU:** İvmeölçer ve jiroskopla dış referans olmadan yüksek frekansta yönelim/hareket veriyor; tünelde (Dead Reckoning) kritik ama zamanla drift yaptığı için tek başına yetmiyor.*
> - ***Kalman Filtresi (EKF) & Sensör Füzyonu:** GPS, IMU ve tekerlek odometrisini belirsizliklerine (kovaryans) göre Tahmin–Düzeltme döngüsüyle birleştirip tek temiz konum üretiyor. ROS 2'de bunu `robot_localization` paketiyle kuracağız.*
>
> *Sonraki adım olarak ROS 2'de TF2 (`map → odom → base_link`) ve Visual SLAM tarafına bakacağım. Bir de araçtaki mevcut sensörler (RTK-GPS, IMU, enkoder, kamera) ve Jetson'daki ROS 2 sürümü net mi, bilgi verebilir misiniz?"*

---

## 3. Kalman Filtresi, UKF ve ROS 2 `robot_localization`

### 3.1. Kalman Filtresi Nasıl Çalışır? (Sayısal Mini Örnek)

Diyelim ki Robotaksi düz yolda gidiyor ve 1 saniye önce **10.0 m** noktasındaydın.

1. **Tahmin Et (Predict):**
   Tekerlek enkoderi diyor ki *"2.0 m ilerledik"*.
   - Yeni tahminin: **12.0 m**.
   - Ama lastik biraz kaymış olabilir, o yüzden belirsizlik eklersin: *"12.0 m'deyim ama ±0.5 m yanılmış olabilirim."*
2. **Ölçüm Gelir:**
   Aynı anda GPS diyor ki *"Ben seni **12.6 m**'de görüyorum (±0.2 m yanılma payım var)"*.
3. **Kalman Kazancı (`K`) — "Kime Ne Kadar Güveneyim?":**
   Kalman Kazancı, **0 ile 1 arasında bir güven kaydırıcısı** gibidir:
   - `K = 0` → GPS'i boş ver, tamamen kendi tahminine inan.
   - `K = 1` → Kendi tahminini çöpe at, tamamen GPS'e inan.
   - Bizim örnekte GPS (±0.2 m), tahminden (±0.5 m) çok daha keskin olduğu için filtre mesela `K = 0.8` seçer.
4. **Harmanla / Güncelle (Update):**
   - Tahmin (12.0) ile GPS (12.6) arasındaki fark = **0.6 m**.
   - Yeni konum = `12.0 + (0.8 × 0.6)` = **12.48 m**.
   - **En güzel kısım:** İki bilgiyi birleştirdiğin için yeni belirsizliğin (±0.18 m) artık **ikisinin de tek başınaki halinden daha keskin** olur!

Sonra **12.48 m** bir sonraki adımın başlangıcı olur ve bu döngü saniyede 50 kez döner:
> **Tahmin et → Ölçümle kıyasla → Güvene göre harmanla → Belirsizliği küçült.**

**Aklında kalması gereken 2 ayar düğmesi:**
- **`Q` (Süreç Gürültüsü):** *"Kendi tahminime/tekerleğime ne kadar şüpheyle bakayım?"*
- **`R` (Ölçüm Gürültüsü):** *"Sensörden gelen veriye ne kadar şüpheyle bakayım?"* (Tünelde GPS'in `R`'si büyür → filtre GPS'e güvenmeyi bırakır.)

---

### 3.2. KF · EKF · UKF Farkı Nedir?

Üçü de aynı **Tahmin → Güncelleme** işini yapar. Tek farkları **virajlarla (doğrusal olmayan hareketle)** nasıl başa çıktıklarıdır.

- **KF (Standart Kalman):**
  Sadece **düz çizgi (lineer)** hareketlerde çalışır. Araba direksiyon kırıp dönünce işin içine açılar ($\sin, \cos$) girer; düz KF burada bozulur.

- **EKF (Extended Kalman Filter) — *"Teğet Çizen"***
  Virajlı yolu **bulunduğun noktadan tek bir düz teğet çizgiyle** (türev / Jacobian ile) düzleştirir: *"Şu 20 milisaniyede araba neredeyse düz gidiyor sayılır."*
  - **Artı:** Çok hızlıdır, işlemciyi yormaz, otonom araçlarda en yaygın yöntemdir.
  - **Eksi:** Hareket aşırı keskin ve ani değişiyorsa teğet çizgi gerçek eğriden sapabilir.

- **UKF (Unscented Kalman Filter) — *"İzci Noktalar Gönderen"***
  Eğriyi zorla düzleştirmek (türev almak) yerine çok akıllı bir numara yapar:
  - Aracın tahmini konumunun etrafından birkaç tane özel **izci nokta** seçer (bunlara **Sigma Noktaları** denir: merkez + ileri, geri, sağ, sol).
  - Bu noktaların **hepsini gerçek virajlı hareket modelinden** geçirir.
  - Karşı tarafta o noktaların düştüğü yeni yerlere bakıp ortalamasını ve yeni belirsizliğini hesaplar!
  - **Artı:** Keskin dönüşlerde ve doğrusal olmayan hareketlerde EKF'ten **daha isabetlidir**, türev hesabı gerektirmez.
  - **Eksi:** Birden fazla noktayı hesapladığı için EKF'ten biraz daha fazla CPU harcar.

> **Robotaksi için özet:** Araç 5–15 km/s gibi düşük hızda gittiği için **EKF fazlasıyla yeterli ve hızlıdır**. Ama istersen UKF'e geçmek ROS 2'de neredeyse tek ayar değişikliğidir.

---

### 3.3. ROS 2'deki `robot_localization` Paketi Nedir?

Sıfırdan Kalman Filtresi kodu yazmak yerine ROS 2 dünyasında herkesin kullandığı hazır, endüstri standardı sensör füzyonu paketidir.

İçinde bilmen gereken **sadece 2 ana parça** var:

#### 1) `ekf_node` (veya `ukf_node`) — *Birleştirici Beyin*
Sensörlerden gelen topic'leri dinler, hepsini birleştirir, dışarıya temiz `/odometry/filtered` ve **TF** yayınlar.
- Kod yazmazsın; bir **YAML ayar dosyasında** her sensör için `true / false` matrisi doldurursun:
  - Tekerlekten → sadece **ileri hızı** (`true`) al.
  - IMU'dan → sadece **dönüş hızı ve yönelimi** (`true`) al.
  - GPS'ten → sadece **X, Y konumunu** (`true`) al.

#### 2) `navsat_transform_node` — *GPS Çevirmeni*
`ekf_node` enlem/boylam (`40.790343, 29.509014`) anlamaz; **metre** (`x, y`) anlar.
`navsat_transform_node` bir çevirmen gibi çalışır:
- GPS'ten enlem/boylamı alır + IMU'dan aracın kuzeye göre yönünü alır → bunları yerel haritada **metreye (`x, y`)** çevirip `ekf_node`'a verir.

#### Altın Mimari: Neden **2 Tane** EKF Çalıştırılır? *(Dual-EKF)*

```text
1. EKF (Yerel — odom)  ◄── Tekerlek + IMU (+ Visual Odometry)
     • Çıktı: odom → base_link
     • ASLA sıçramaz, yağ gibi akar. Direksiyon/kontrolcü buna güvenir.

2. EKF (Global — map)  ◄── Tekerlek + IMU + RTK-GPS (navsat_transform'dan)
     • Çıktı: map → odom
     • GPS geldikçe sürüklenmeyi düzeltir (sıçrayabilir). Rota planlayıcı buna güvenir.
```

**Neden tek EKF değil de iki tane?**
Tünelden çıktığında GPS geri gelip *"aslında 30 cm sağdasın"* der. Tek EKF kullansan aracın konumu aniden 30 cm zıplar, direksiyon kontrolcüsü panikleyip direksiyonu kırar. İki EKF sayesinde **direksiyon sakin kalır**, global harita ise düzeltmeyi arkada temizce yapar.

---

## 4. Odometri ve Drift (Sürüklenme)

### 4.1. Odometri Nedir?
**Odometri = "Adım sayarak neredeyim?" hesabıdır.** *(Arabalardaki kilometre sayacının İngilizcesi olan "odometer" buradan gelir.)*

Başladığın yeri `(0, 0)` kabul edersin. Sonra her an bir önceki yerinin üstüne yeni hareketini eklersin:
> *"Az önce buradaydım + 50 cm ileri gittim + 2° sola döndüm = yeni yerim burası."*

**Kritik nokta:** Odometri sana *"Bilişim Vadisi'nin şu köşesindeyim"* (**mutlak konum**) demez; *"başladığım yerden 15 m ileri, 4 m soldayım"* (**göreceli konum**) der.

---

### 4.2. Robotaksi'de Karşına Çıkacak 3 Çeşit Odometri

Odometri sadece tekerlekten yapılmaz — hareketi ölçen her sensörden odometri çıkarılabilir:

1. **Tekerlek Odometrisi (Wheel Odometry)**
   - **Nasıl çalışır?** Tekerlekteki enkoder (veya VESC motor devri) tekerin kaç tur döndüğünü sayar. 1 tur = tekerleğin çevresi ($\pi \times \text{çap}$). İleri mesafeyi ve direksiyon açısını birleştirip yolu hesaplar.
   - **Güçlü yanı:** Çok hızlı (50–100 Hz), yağmurda, siste, karanlık tünelde şaşmadan çalışır.
   - **Zayıf yanı:** Islak zeminde **patinaj** çekersen teker döner ama araba gitmez → enkoder *"1 m gittik"* diye yalan söyler. Lastik havası biraz inerse çap küçülür, yine hata yapar.

2. **Görsel Odometri (Visual Odometry — VO)**
   - **Nasıl çalışır?** Kamera (ZED veya Orbbec) saniyede 30+ fotoğraf çeker. Bir önceki karede gördüğü kaldırım taşını/direği yeni karede geride görürse *"demek ki ben şu kadar ilerledim ve döndüm"* der.
   - **Güçlü yanı:** Tekerlek patinaj çekse bile kamera arabanın gitmediğini görür → **kaymadan etkilenmez**.
   - **Zayıf yanı:** Zifiri karanlık tünelde, düz beyaz duvarda veya yoğun siste takip edecek görsel detay bulamaz.

3. **Görsel-Ataletsel Odometri (VIO — Visual-Inertial Odometry)**
   - Kamera + IMU'nun birlikte çalışmasıdır (örneğin ZED'in dahili takibi veya NVIDIA cuVSLAM). Kamera anlık bulanıklaşsa bile IMU o anı kurtarır.

---

### 4.3. Odometrinin En Büyük Düşmanı: **Drift (Sürüklenme)**

Gözünü kapatıp 100 adım düz yürümeye çalıştığını düşün. Her adımda farkında olmadan sadece **1°** sağa kaysan:
- 2 adım sonra neredeyse hiç sapma yok.
- 50 adım sonra kendini bambaşka bir şeritte bulursun!

Çünkü odometride her yeni adım, **bir önceki (hafif hatalı) konumun üstüne eklenir**. Küçük hatalar silinmez, **birikerek büyür**. İşte buna **Drift (Sürüklenme)** denir.

---

### 4.4. ROS 2 ve EKF ile Bağlantısı

- ROS 2'de odometri mesajı (`nav_msgs/Odometry`) iki bilgiyi birlikte taşır:
  1. **Pose:** Başlangıçtan beri toplam konum ve yön (`x, y, yaw`)
  2. **Twist:** O anki ileri hız ve dönüş hızı (`vx, vyaw`)
- **`robot_localization` (EKF) inceliği:** Tekerlek odometrisini EKF'e bağlarken genelde birikmiş konumunu (`x, y`) değil, **anlık hızını (`vx`)** kullanırız. Çünkü konum zamanla kaymıştır ama anlık hız verisi çok temizdir.

> **Tek cümlede özet:** Odometri kısa vadede **çok hızlı ve pürüzsüzdür** ama zamanla **sürüklenir (drift)**; o yüzden tek başına bırakılmaz, EKF içinde GPS veya SLAM ile sürekli düzeltilir.

---

## 5. Sensör Füzyonu (Sensor Fusion) — Kapsamlı ve Akılda Kalıcı Rehber

### 5.1. Sensör Füzyonu Nedir?
Sensör füzyonu, birden fazla sensörden gelen eksik ve gürültülü verileri birleştirip, tek bir sensörün asla tek başına veremeyeceği kadar doğru ve güvenilir tek bir gerçek üretmektir.

*En iyi benzetme: İnsan beyni.*
Yolda yürürken beynin sürekli sensör füzyonu yapar:
- Gözlerin (Kamera) etrafı ve mesafeyi görür.
- İç kulağın (IMU) dengeni ve ne kadar döndüğünü hisseder.
- Bacak kasların (Tekerlek odometrisi) kaç adım attığını bilir.
- Telefon haritası (GPS) şehirde tam nerede olduğunu gösterir.

Elektrikler kesilip oda zifiri karanlık olduğunda gözlerin (kamera) devre dışı kalır ama anında yere yığılmazsın; iç kulağın ve adım hissinle kapıya kadar yürürsün. Otonom araçtaki sensör füzyonu tam olarak bunu arabaya kazandırmaktır.

---

### 5.2. Neden Tek Sensör Yetmez? (Her Sensörün Süper Gücü ve Zayıf Noktası)

Lokalizasyonun temel kuralı şudur: Her sensör farklı bir şekilde yalan söyler. Ama birinin kör noktasını öbürünün güçlü yanı kapatır.

- **RTK-GPS:**
  - *Süper gücü:* Dünya üzerindeki gerçek yerini ±2 cm ile bilir, saatlerce geçse de sürüklenmez (drift yok).
  - *Zayıf yanı:* Yavaştır (saniyede 10 veri), tünelde veya yüksek duvar dibinde tamamen kesilir, sinyal geri gelince anlık sıçrayabilir.

- **IMU (İvmeölçer + Jiroskop):**
  - *Süper gücü:* Çok hızlıdır (saniyede 100+ veri), dış dünyaya bakmaz, tünelde/karanlıkta/siste her zaman çalışır.
  - *Zayıf yanı:* Zamanla sürüklenir (drift). Küçük gürültüler saniyeler içinde üst üste birikip metrelerce hataya dönüşür.

- **Tekerlek Enkoderi / Motor RPM (Odometri):**
  - *Süper gücü:* Hızlıdır (50 Hz), ucuzdur, her hava koşulunda çalışır.
  - *Zayıf yanı:* Tekerlek ıslak zeminde kayarsa (patinaj/slip) veya lastik havası azalırsa "ilerledik" diye yalan söyler. Hatalar zamanla birikir.

- **Kamera / Visual Odometry (ZED / Orbbec):**
  - *Süper gücü:* Tekerlek kaymasından etkilenmez; ayrıca renk, şerit, tabela ve nesne türü (yaya mı, duba mı?) bilir.
  - *Zayıf yanı:* Zifiri karanlıkta, yoğun siste, aşırı güneş parlamasında veya düz beyaz duvarda takip kaybeder.

- **mmWave Radar (TI AWR1843):**
  - *Süper gücü:* Yağmur, sis, karanlık, güneş dinlemez; 100 m'ye kadar kesin mesafe ve Doppler etkisiyle anlık hız ölçer.
  - *Zayıf yanı:* Karşısındaki şeyin yaya mı, duba mı, trafik tabelası mı olduğunu bilmez; sadece "orada hızı şu olan bir cisim var" der.

Gördüğün gibi tek başına kusursuz bir sensör yok. Füzyon, bunları takım oyuncusu yapar.

---

### 5.3. Sensör Füzyonunun 3 Seviyesi

Mühendislikte sensörler 3 farklı aşamada birleştirilebilir:

1. **Erken / Ham Veri Füzyonu (Low-Level / Early Fusion):**
   Sensörlerin ham verileri daha işlenmeden birleştirilir.
   *Örnek:* Radarın ham 3B noktalarını doğrudan kameranın ham fotoğraf piksellerinin üstüne oturtmak.
   - *Artı:* Bilgi kaybı en azdır, en hassas sonuçları verir.
   - *Eksi:* Kalibrasyon ve zaman senkronizasyonu çok zordur; biri bozulursa tüm boru hattı etkilenir.

2. **Özellik Seviyesi Füzyon (Mid-Level / Feature Fusion):**
   Her sensör önce kendi küçük özetini (özelliğini) çıkarır, sonra bunlar birleştirilir.
   *Örnek:* Kamera "ekranın şu kutusunda duba var" der, radar "4.2 m ileride bir nokta kümesi var" der; füzyon düğümü ikisini eşleştirir.

3. **Geç / Karar Seviyesi Füzyon (High-Level / Late Fusion):**
   Her sensör kendi başına tam bir tahmin (konum veya nesne listesi) üretir, en sonda hepsi birleştirilir.
   *Örnek:* Tekerlek odometrisi, IMU ve GPS ayrı ayrı ROS topic'i basar; EKF en sonda bunları birleştirir.
   - *Artı:* Çok modülerdir, kurması kolaydır, bir sensör kopsa bile diğerleri çalışmaya devam eder. (Lokalizasyonda en yaygın yöntem budur.)

---

### 5.4. Lokalizasyonda Füzyon Yöntemleri (Basitten İleriye)

#### A) Tamamlayıcı Filtre (Complementary Filter) — En Basit Füzyon
Mantığı çok sade: "Kısa vadede jiroskopa güven, uzun vadede ivmeölçere güven."
*Örnek:* `Açı = %98 (Jiroskop) + %2 (İvmeölçer)`.
- *Artı:* Çok basit ve süper hızlı.
- *Eksi:* Ağırlıklar sabittir (%98 ve %2 değişmez). Sensörün biri o an bozulursa veya gürültülenirse filtre bunu fark edip ağırlığı değiştiremez.

#### B) Kalman Filtresi (KF) → EKF → UKF — Akıllı Ağırlıklı Füzyon
Sabit ağırlık yerine, her sensörün o anki **belirsizliğine (Kovaryans)** bakarak saniyede onlarca kez ağırlıkları yeniden hesaplar.

İki adımlı kalp atışı gibi çalışır:
1. **Tahmin (Predict):** Tekerlek + IMU verisiyle bir sonraki konumu tahmin eder. Bu adımda belirsizlik biraz büyür (çünkü teker kaymış olabilir).
2. **Düzeltme (Update):** GPS veya VSLAM ölçümü gelir. Filtre "kendi tahminim mi daha keskin, gelen ölçüm mü?" diye kıyaslar ve **Kalman Kazancı (K)** denen 0 ile 1 arası bir katsayıyla ikisini harmanlar. Sonuç, ikisinin de tek başınaki halinden daha keskin olur!

İki kritik ayar düğmesi:
- **Q (Süreç Gürültüsü):** Kendi hareket tahminime ne kadar şüpheyle bakayım?
- **R (Ölçüm Gürültüsü):** Sensörden gelen veriye ne kadar şüpheyle bakayım? (Tünelde GPS'in R'si büyür → filtre GPS'i otomatik yok sayar.)

Aralarındaki fark:
- **KF:** Sadece düz çizgide (lineer) çalışır, dönen arabada bozulur.
- **EKF (Extended KF):** Virajı bulunduğun noktadan düz teğet çizgiyle yaklaşıklar. Çok hızlıdır, araçlarda standarttır.
- **UKF (Unscented KF):** Teğet çizmek yerine etrafa birkaç "izci nokta" (Sigma Points) yollar, hepsini gerçek viraj formülünden geçirip ortalamasını alır. Çok keskin manevralarda daha isabetlidir ama biraz daha fazla işlemci ister.

#### C) Parçacık Filtresi (Particle Filter / AMCL) — "Hayalet Arabalar"
Tek bir konum tahmini tutmak yerine haritanın her yerine binlerce hayalet araba (parçacık) serper. Sensör verisi geldikçe gerçek dünyayla uyuşan hayaletler hayatta kalır, uyuşmayanlar ölür. Kısa sürede tüm hayaletler aracın gerçek yerinde toplanır. Avantajı: Aracın başta nerede olduğunu hiç bilmesen bile yerini bulabilir.

#### D) Faktör Grafı (Factor Graph / Pose Graph) — Modern SLAM'in Kalbi
EKF sadece "şu ana" odaklanır, geçmiş konumları unutur. Faktör Grafı ise tüm yolculuğu boncuklar (geçmiş konumlar) ve boncukları birbirine bağlayan yaylar (sensör ölçümleri) gibi saklar. Araba tur atıp aynı yerden tekrar geçtiğinde (Loop Closure) tüm geçmiş yörüngeyi bir yay gibi esnetip baştan sona düzeltir. Modern VSLAM sistemlerinin arkasındaki ana fikir budur.

---

### 5.5. Algılamada Sensör Füzyonu (Radar + Kamera)

Sensör füzyonu sadece "ben neredeyim?" (lokalizasyon) için değil, "önümde ne var?" (algılama) için de kullanılır. Araçta pahalı LiDAR olmadığı için bu kısım takımın en özgün yanıdır:

- Kamera (YOLO) der ki: "Şu piksellerde %95 ihtimalle YAYA var." (Ama tam kaç metre uzakta ve ne kadar hızlı yürüyüp önüme atlayacak, tek kamerayla zor.)
- mmWave Radar der ki: "Tam 6.3 m ileride, sola doğru 1.2 m/s hızla hareket eden bir cisim var." (Ama yaya mı, araba mı, direk mi bilmiyor.)

**Füzyon:** Radarın 3B nokta bulutu, kalibrasyon matrisiyle kameranın 2B görüntüsü üzerine düşürülür. YOLO kutusunun içine denk gelen radar noktaları eşleştirilir.
**Sonuç:** "6.3 m ileride, 1.2 m/s hızla yürüyen YAYA!"

**Bonus — Çapraz Doğrulama (Consensus):**
Kamera yerdeki koyu bir gölgeyi yanlışlıkla duba sanabilir. Ama radar o noktada hiçbir fiziksel yansıma görmez. Füzyon "radar teyit etmiyor" deyip aracın durduk yere ani fren yapmasını engeller.

---

### 5.6. Sahada Sensör Füzyonunu Bozan 5 Gerçek Tuzak

Teoride her şey güzeldir ama gerçek araca çıkınca en çok şu 5 şeyden patlanır:

1. **Zaman Senkronizasyonu (Timestamp):**
   GPS 10 Hz, Kamera 30 Hz, IMU 100 Hz çalışır. Araba hareket ederken 100 ms eski bir kamera görüntüsüyle şu anki radar verisini birleştirirsen araba o arada yer değiştirdiği için veriler üst üste oturmaz. ROS 2'de her mesajın zaman damgası (`Header.stamp`) eşleştirilir.

2. **Dış Kalibrasyon Hatası (Extrinsics / TF):**
   Kamera ile radar veya IMU arasındaki montaj açısı sadece 2 derece kayık olursa, 10 metre ileride bu 35 cm sapma yapar! Sensörlerin şasiye göre `(x, y, z)` mesafeleri ve açıları hassas ölçülüp TF2'ye doğru girilmelidir.

3. **Koordinat Sistemi Karmaşası:**
   ROS araç ekseninde ileri = X, sol = Y, yukarı = Z'dir. Kameralarda genelde ileri = Z'dir. GPS ise enlem/boylam verir, metre vermez. Bir eksenin işareti (`+` / `-`) ters girilirse araba sola dönerken EKF sağa döndüğünü sanıp patlar!

4. **Aykırı Değerler / Sıçramalar (Outliers):**
   GPS bir binadan yansıma yapıp anlık 4 metre zıplayabilir. Bunu filtresiz EKF'e sokarsan konum bozulur. O yüzden füzyon öncesi mantık kontrolü (Sanity Check / Gating) konur: *"Araba 5 km/s hızla giderken 0.1 saniyede 4 metre ışınlanamaz → bu GPS verisini reddet!"*

5. **Sensör Kesilmesi (Graceful Degradation):**
   Tünelde GPS gider, karanlıkta kamera zorlanır. İyi bir füzyon sistemi "GPS yok, çöktüm" demez; GPS'i devreden çıkarıp IMU + Tekerlek (Dead Reckoning) + varsa VSLAM ile sürüşe devam eder.

---

### 5.7. ROS 2'de Lokalizasyon Füzyonu Nasıl Kurulur? (Dual-EKF Mimarisi)

ROS 2'de bunun endüstri standardı `robot_localization` paketidir. Profesyonel araçlarda tek EKF yerine **iki EKF (Dual-EKF)** + **1 GPS çevirmeni** kullanılır:

- **EKF 1 (Yerel — `odom`):**
  - *Girdiler:* Tekerlek odometrisi + IMU (+ Visual Odometry).
  - *Çıktısı:* `odom → base_link`.
  - *Özelliği:* GPS girmez! Asla sıçramaz, yağ gibi pürüzsüz akar. Direksiyon kontrolcüsü (Pure Pursuit) bunu kullanır.

- **`navsat_transform_node` (Çevirmen):**
  GPS'ten gelen enlem/boylamı alır, IMU'dan kuzey yönünü alır → yerel haritada metreye (`X, Y` — ENU) çevirir.

- **EKF 2 (Global — `map`):**
  - *Girdiler:* Tekerlek + IMU (+ VO) + çeviriciden gelen RTK-GPS.
  - *Çıktısı:* `map → odom`.
  - *Özelliği:* Kaymayı (drift) sürekli düzeltir. Tünelden çıkınca GPS geri geldiğinde düzeltme burada yapılır; direksiyon kontrolcüsü pürüzsüz `odom`'a baktığı için sarsılmadan yola devam eder!

---

### 5.8. Akılda Kalacak 5 Altın Cümle

1. Sensör füzyonu = Kusurlu sensörlerin birbirinin kör noktasını kapatmasıdır.
2. Kısa vadede hızlı ama kayan sensörler (IMU, Tekerlek, VO), uzun vadede yavaş ama kaymayan sensörlerle (RTK-GPS, Harita/SLAM) dengelenir.
3. Kalman Filtresi, **"Tahmin et → Ölçümle kıyasla → Belirsizliğe (kovaryansa) göre harmanla"** döngüsüdür.
4. Füzyonun kalitesi sadece algoritmaya değil; **zaman senkronizasyonuna**, **doğru TF kalibrasyonuna** ve **doğru kovaryans ayarlarına** bağlıdır.
5. ROS 2'de altın standart: Pürüzsüz sürüş için yerel `odom` EKF'i + mutlak doğruluk için GPS'li global `map` EKF'i (**Dual-EKF**).
