# Otonom Bir Araç Nerede Olduğunu Nasıl Bilir?

*Lokalizasyona sıfırdan giriş: odometri, drift, GPS, IMU ve sensör füzyonu fikri. 1. yazı.*

---

![Gece otoyolda araç ışıklarının izleri](gorseller/01-1-otoyol.jpg)
*Her ışık izi bir aracın yolu. Sürücüsüz bir araç bu yolun her anında nerede olduğunu bilmek zorunda. Fotoğraf: Lucas Gallone / Unsplash*

Bir araç düşünün: içinde sürücü yok, direksiyonu bir bilgisayar çeviriyor. O bilgisayarın her an cevaplaması gereken ilk soru şu: **"Ben neredeyim?"** Cevabı birkaç metre yanlış bilirse yolcu durağını ıskalar, kendini yan şeritte sanır, yanlış yere döner.

Bu sorunun cevabını bulmaya **lokalizasyon** deniyor. Ve tahmin ettiğinizden çok daha zor.

![Aynı 171 metrelik rotada dört farklı konum tahmini](gorseller/01-2-yorungeler.png)
*Simülasyonda aynı rotada giden aracın dört konum tahmini. Kesikli gri çizgi aracın gerçek yolu. Kırmızı: sadece tekerleklere bakan tahmin. Yeşil: tekerlek + IMU. Mavi: tekerlek + IMU + RTK-GPS.*

Yukarıdaki grafikteki kırmızı çizgiye bakın. Araç düz gidiyor, iki kez dönüyor, sonra yine düz gidiyor. Kırmızı çizgi ise ilk düzlükte bile yavaşça aşağı kayıyor, virajlardan sonra gerçek yoldan metrelerce uzaklaşıyor ve rotanın sonunda aracı **8 metreden fazla** yanlış yerde gösteriyor.

İşin ilginç yanı şu: kırmızı çizgiyi üreten tekerlek sensörü hiçbir anda büyük bir hata yapmadı. Her ölçümü neredeyse doğruydu. Bu yazı, "neredeyse doğru" ölçümlerin nasıl metrelerce hataya dönüştüğünü ve otonom araçların bununla nasıl başa çıktığını anlatıyor.

**Bu yazıda öğrenecekleriniz:**

- Odometri nedir ve neden zamanla sapar (drift)?
- GPS neden metrelerce yanılır, RTK bunu nasıl 2 cm'ye indirir?
- IMU ne işe yarar?
- Bu sensörleri birleştirmek (sensör füzyonu) hatayı ne kadar küçültür? Gerçek simülasyon sonuçlarıyla.

## Lokalizasyon nedir?

Otonom bir araç sürekli bir döngü içinde çalışır: çevresini **algılar**, **nerede olduğunu** bulur, gideceği yolu **planlar**, karar verir ve direksiyonu, gazı, freni **kontrol** eder.
Lokalizasyon bu döngüdeki tek bir soruyu cevaplar: **"Şu an tam olarak neredeyim ve hangi yöne bakıyorum?"**

Düz bir zeminde cevap üç sayıdır: `x`, `y` ve yön açısı (`yaw`). Ama iyi bir lokalizasyon sistemi bir dördüncü şey daha söyler: **bu tahmine ne kadar güvendiğini.** "Buradayım, ±3 cm" ile "buradayım, ±2 m" çok farklı cümlelerdir.

Bu neden bu kadar önemli? Yarışmada yolcu alma noktası ±1 metre toleransla tanımlanıyor. Aracın konumunu 1,5 metre yanlış bilirseniz durağı ıskalarsınız. Şerit 3 metre genişliğindeyse, kendinizi yan şeritte sanıp direksiyonu yanlış yöne kırarsınız. Algılama ne kadar iyi olursa olsun, araç nerede olduğunu bilmiyorsa geri kalan her şey çöker.

## Birinci fikir: Adımları saymak (odometri)

En basit yöntem, gözlerinizi kapatıp yürümeye benzer. Başladığınız yeri `(0, 0)` kabul edersiniz ve her adımda kendinize şunu söylersiniz: *"Az önce buradaydım, 50 cm ileri gittim, 2 derece sola döndüm, o zaman şimdi buradayım."*

Buna **odometri** denir. Araçta bu iş genelde tekerleklerdeki **enkoderlerle** yapılır: enkoder tekerleğin kaç tur döndüğünü sayar, bir tur tekerleğin çevresi kadar yol demektir, direksiyon açısı da ne kadar döndüğünüzü söyler.

![Karanlıkta parlayan hız göstergesi](gorseller/01-3-gosterge.jpg)
*Arabadaki kilometre sayacının İngilizcesi "odometer". Odometri de aynı işi yapar: tekerlek turlarını sayarak ne kadar yol gidildiğini bulur. Fotoğraf: Gaurav Yadav / Unsplash*

Odometrinin güçlü yanları:

- **Hızlıdır.** Saniyede 50–100 kez yeni bir konum üretir.
- **Pürüzsüzdür.** Ani sıçramalar yapmaz.
- **Her koşulda çalışır.** Tünelde, karanlıkta, yağmurda, dış dünyaya bakmadan.

Ama kritik bir zayıflığı var: odometri size **"başladığım yerden 15 m ileri, 4 m soldayım"** der, **"haritada şu köşedeyim"** demez. Ve her yeni adımı bir önceki tahminin üstüne ekler.

## Asıl düşman: Drift (sürüklenme)

Gözünüz kapalı düz yürümeye çalıştığınızı düşünün. Her adımda farkında olmadan **1 derece** sağa sapıyorsunuz. İlk birkaç adımda hiçbir şey fark etmezsiniz. Ama 100 metre sonra?

Basit bir hesap: yönünüz sadece 1 derece yanlışsa, 100 metre düz gittiğinizde

```text
yanal hata ≈ 100 m × sin(1°) ≈ 1,75 m
```

olur.

![1 derecelik yön hatasının mesafeyle büyümesi](gorseller/01-4-drift.png)
*Yön sadece 1° yanlışsa sapma her metrede büyür: 25 m'de 44 cm, 50 m'de 87 cm, 100 m'de 1,75 m. Gri bant, 3 metrelik bir şeritte yan şeride geçilen bölgeyi gösteriyor.*

**Tek bir derecelik** sabit bir hata, 100 metrede sizi şerit değiştirmiş gibi gösterir. Hata her adımda yeniden yapılıyorsa ve birikiyorsa durum daha da kötüdür.

Buna **drift** denir. Odometrinin her ölçümü küçük bir hata içerir:

- Lastik ıslak zeminde biraz **patinaj** yapar: tekerlek döner, araç o kadar gitmez.
- Lastik havası biraz azalır, tekerleğin **yarıçapı** küçülür: her turda biraz daha az yol gidilmiş olur.
- Virajda tekerlekler zemin üzerinde hafifçe **kayar**.

Bu hataların hiçbiri tek başına büyük değildir. Sorun, **silinmemeleri.** Her yeni adım hatalı bir konumun üstüne kurulduğu için hata birikir, ve özellikle **yön hatası** zamanla büyüyen bir konum hatasına dönüşür.

Açılıştaki kırmızı çizgi tam olarak budur. Benim simülasyonumda araç sadece tekerleklere güvendiğinde, virajlarda yaptığı küçük yön hataları sonraki her metreye taşındı.

## İkinci fikir: Uzaydan sormak (GPS ve RTK)

Odometrinin derdi "mutlak" konumu bilmemesiyse, çözüm dışarıdan mutlak bir referans almaktır. Akla ilk gelen **GPS**.

GPS alıcısı, uydulardan gelen sinyallerin kendisine ne kadar sürede ulaştığını ölçerek dünya üzerindeki yerini hesaplar. En büyük artısı: **drift yapmaz.** Bir saat sürseniz de hatası birikmez.

![Dünya yörüngesindeki uydular](gorseller/01-5-uydu.jpg)
*Konumumuzu bulmak için sinyallerini dinlediğimiz uydular yaklaşık 20.000 km yukarıda. Fotoğraf: Kevin Stadnyk / Unsplash*

Ama telefonunuzdaki sıradan GPS **1,5–3 metre** yanılır. Sinyal atmosferden geçerken gecikir ve bükülür. ±1 metrelik bir durağı tutturmak için bu yetmez.

Burada **RTK** (Real-Time Kinematic) devreye girer. Yeri milimetresine kadar bilinen sabit bir **baz istasyonu** aynı uyduları dinler. Kendi ölçtüğü konumla gerçek konumu arasındaki farkı görür ("atmosfer şu an herkesi 1,8 m kuzeye kaydırıyor") ve bu düzeltmeyi araca gönderir. Araç bu düzeltmeyi uygulayınca hata **2 santimetreye** kadar iner.
RTK'nın da zayıf yanları var:

- **Yavaştır.** Saniyede yaklaşık 10 ölçüm verir, odometrinin 5–10'da biri.
- **Gökyüzünü görmesi gerekir.** Tünelde, kapalı alanda, yüksek bina dibinde kesilir.
- **Sinyal geri geldiğinde konum aniden zıplayabilir.** Direksiyonu kontrol eden bir sistem için zıplayan konum tehlikelidir.

## Üçüncü fikir: İç kulak (IMU)

Gözleriniz kapalı bir arabada oturduğunuzu düşünün. Dışarıyı görmeseniz de gaza basıldığında koltuğa yapıştığınızı, sola dönüldüğünde sağa yattığınızı hissedersiniz.

**IMU** (Ataletsel Ölçüm Birimi) aracın iç kulağıdır. İçinde iki temel sensör vardır:

- **İvmeölçer:** ileri-geri ve sağa-sola hızlanmayı ölçer.
- **Jiroskop:** aracın saniyede kaç derece döndüğünü ölçer.
IMU çok hızlıdır (saniyede 100 ve üzeri ölçüm), dış dünyaya bakmaz, tünelde de çalışır. Özellikle **dönüşleri** çok iyi ölçer. Tekerleklerin en çok yanıldığı an viraj olduğu için bu çok değerlidir.

Zayıf yanı: jiroskop dururken bile sıfırdan biraz farklı bir değer okur (**sapma**, İngilizcesi *bias*). Bu küçük sapma zamanla toplanır, yani IMU da tek başına bırakılırsa drift yapar.

## Kimse tek başına yetmiyor

Üç sensörü yan yana koyalım:

![Üç sensörün güçlü ve zayıf yanları](gorseller/01-6-sensorler.png)

Her sensör **farklı bir şekilde yanılıyor.** Birinin zayıf olduğu yerde diğeri güçlü:

- Kısa vadede **hızlı ama kayan** sensörler (tekerlek, IMU) aracı pürüzsüzce taşır.
- Uzun vadede **yavaş ama kaymayan** sensör (GPS) biriken hatayı düzeltir.
- GPS kesildiğinde (tünel) tekerlek ve IMU bir süre idare eder.
- Tekerlek kaydığında IMU "hayır, o kadar dönmedik" der.

Bu sensörleri, her birine **o anki güvenilirliğine göre** ağırlık vererek birleştirmeye **sensör füzyonu** denir. Bunu yapan en yaygın araç **Kalman filtresidir**: önce hareket sensörleriyle "şu an burada olmalıyım" diye tahmin eder, sonra GPS ölçümü gelince tahminiyle ölçümü kıyaslar ve hangisi daha güvenilirse ona daha çok inanarak ikisini harmanlar. Kalman filtresi serinin bir sonraki yazısının konusu.

## Simülasyonda ne gördüm?

Bu fikirleri kendi simülasyonumda denedim. Takımımızın aracının ROS 2 ve Gazebo üzerindeki bir modelini, düzlükler ve iki tam tur içeren **171 metrelik** bir rotada beş kez sürdüm. Her seferinde üç farklı tahmini aracın gerçek yoluyla karşılaştırdım:

- **Sadece tekerlek:** ortalama hata (RMSE) **3,6 metre.** Beş koşunun en kötüsünde hata **10 metreye** çıktı. Koşudan koşuya çok değişken, çünkü sonuç virajlarda ne kadar kayıldığına bağlı.
- **Tekerlek + IMU:** ortalama hata **0,32 metre.** IMU virajlardaki yön hatasını yakaladığı için kayma neredeyse on kat azaldı. Ama hâlâ birikiyor: rotanın sonuna doğru büyüyor.
- **Tekerlek + IMU + RTK-GPS:** ortalama hata **3,6 santimetre.** GPS biriken hatayı sürekli sıfırladığı için rota boyunca hata büyümedi.

![Üç yöntemin ortalama hatası](gorseller/01-7-sonuclar.png)
*Renkli daireler ortalama hatayı araç ve 3 metrelik şeritle aynı ölçekte gösteriyor. Her sensör eklendiğinde hata yaklaşık 10 kat küçülüyor.*

Açılıştaki grafikte gördüğünüz kırmızı, yeşil ve mavi çizgiler bu üç durum. Mavi çizgi gerçek yolun (gri kesikli) neredeyse tam üstünde.

Dürüst bir not: bunlar **simülasyon** sonuçları. Simülasyondaki sensörler gerçek sensörlerden daha "temiz" olabilir. Gerçek araçta sayılar farklı çıkacak, onları da ölçüp ayrı bir yazıda paylaşacağım. Ama ana fikir değişmiyor: **tek bir sensöre güvenen araç kaybolur, sensörlerini birleştiren araç kaybolmaz.**

## Özet

- Lokalizasyon, aracın **nerede olduğunu, hangi yöne baktığını ve buna ne kadar güvendiğini** bilmesidir.
- **Odometri** adım sayarak konum bulur. Hızlı ve pürüzsüzdür ama hatası **birikir (drift).** 1 derecelik yön hatası 100 metrede yaklaşık 1,75 metre sapma demektir.
- **RTK-GPS** santimetre hassasiyetinde mutlak konum verir ve drift yapmaz, ama yavaştır ve kapalı alanda kesilir.
- **IMU** dönüşleri çok iyi ölçer ama onun da sapması zamanla toplanır.
- Hiçbiri tek başına yetmez. **Sensör füzyonu** her birinin kör noktasını diğeriyle kapatır.

## Sıradaki yazı

Bir sonraki yazıda bu sensörleri birleştiren **Kalman filtresini** formüllere boğulmadan, adım adım ve küçük bir sayısal örnekle anlatacağım: filtre bir ölçüme ne zaman güvenir, ne zaman güvenmez?

Seriyi takip etmek için beni takip edebilirsiniz. Sorularınızı ve düzeltmelerinizi yorumlarda bekliyorum. Ben de öğreniyorum.

## Kaynaklar

- Coursera, University of Toronto, *Self-Driving Cars Specialization*, Kurs 2: *State Estimation and Localization for Self-Driving Cars*
- Roger Labbe, *Kalman and Bayesian Filters in Python* (GitHub: rlabbe/Kalman-and-Bayesian-Filters-in-Python)
- ROS 2 `robot_localization` paketi dokümantasyonu
- MATLAB, *Understanding Kalman Filters* video serisi
