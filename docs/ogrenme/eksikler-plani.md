# Eksikleri kapatma planı (07.12.2026)

Bu repo uçtan uca projemiz; her katmandaki eksik burada, birlikte kapatılır. Kural: **bir oturumda tek kutu**, önce mevcut kodu
anla, sonra eksiği yaz, sonra simde dene. Her adımda "Sen" satırı Oğuz'un yapacağı kısım (tahmin, küçük hesap, kokpitten deneme).

Durum işaretleri: ○ başlanmadı · ◐ sürüyor · ● bitti

## Sıra ve neden bu sıra
1. **Planlama** önce: rota her şeyin omurgası; yeniden planlama ve engelden kaçma buna dayanıyor.
2. **Karar doğrulama**: kodu olan ama simde denenmemiş kurallar; ucuz, hataları erken yakalar; Hafta 3 sprint videosu da buradan çıkar.
3. **Engelden kaçma**: Senaryo 2'nin tamamı; en büyük eksik.
4. **Park**: şartnamede +80 puan; şimdi yalnız park girişinde duruyoruz.
5. **Gerçek algı**: sahte algıyı gerçeğiyle değiştirmek (CARLA'da).
6. **Lokalizasyon**: VSLAM'ı EKF'e bağlamak (Senaryo 3, GPS'siz).
7. **Gerçek araç**: elektronik ekipten bilgi gelince.

---

## A. Planlama
| # | Adım | Ne yapılacak | Sen | Bitti sayılır | Durum |
|---|---|---|---|---|---|
| A1 | Küresel planlayıcıyı anla | Graf, Dijkstra, `/plan`; `mergen_planlama` kod turu; CARLA'da `/plan`'ı ekranda görmek | Dijkstra el hesabı; kokpitte rotayı izle | Planlayıcının girdisini/çıktısını kendi cümlenle anlatırsın | ◐ |
| A2 | Yeniden planlama | Ağaç rotadan uzaklaşmayı (ör. yanal hata > 3 m, dönüş kaçtı) fark edince `/planlama/yeniden_planla`'yı çağırır; planlayıcı **şimdiki konumdan** kalan hedeflere yeni rota çizer | Eşiği sen seç (neden 3 m?) | CARLA'da araç elle yanlış sokağa sokulunca yeni rota çizip görevleri tamamlıyor | ● |
| A3 | Dönüş yasağı | `sola_donulmez` / `saga_donulmez` / `girilmez` levhası → planlayıcı o kenarı yasaklar, yeniden planlar | Grafta hangi kenarın silineceğini kâğıtta bul | Sahte levhayla CARLA'da araç yasak dönüşü yapmıyor | ◐ |
| A4 | Takılma algılama | Komut hız > 0 ama araç birkaç saniye hareketsiz (kaldırım, engel) → fark et, dur, kayda geç; gerekirse geri vites ile kurtarma | Kaç saniye beklemeli? | Simde takılan araç durumu raporluyor | ● |

## B. Karar doğrulama
| # | Adım | Ne yapılacak | Sen | Bitti sayılır | Durum |
|---|---|---|---|---|---|
| B1 | Levha kurallarını simde dene | DUR, hız sınırı 20/30, yaya geçidi, girilmez — sahte algıyla CARLA turu | **Kokpitten sen sürersin**, ekran kaydı (sprint videosu) | Her kural beklenen davranışı gösteriyor; hatalar listelendi ve düzeltildi | ○ |
| B3 | Işıkta doğru yerde durma | Şartname: kırmızıda ışığa **0–5 m** kala dur (+60; erken durursa +20; geçerse −30). Şimdi ışığı görünce **olduğu yerde** duruyor (mesafe yok). Işık mesafesi (`vision_msgs` konumu) + yumuşak frenle 0–5 m penceresinde dur; yeşilde **5 s içinde** kalk (+40) | Fren mesafesi v²/2a hesabı | Simde 0–5 m içinde duruyor, yeşilde < 5 s kalkıyor | ● |
| B4 | Görev toleransı şartnameye göre | Şartname: ön uç noktanın **1 m gerisinde veya ilerisinde** (yalnız ileri-geri; açık soru çözüldü). Şimdi her yönde 1 m (fazla katı). Yeni: ileri-geri ≤ 1 m **ve** yanal ≤ şerit yarısı (başka şeridi saymamak için) | Yanal sınırı sen seç | gorev_2 (yanal 1,45 m, ileri 0,78 m) geçti sayılıyor; 16 m yandaki nokta sayılmıyor | ● |
| B5 | Minimum hız | Şartname: kalkış/yavaşlama dışında **yürüme hızından hızlı** (~1,4 m/s). Yavaş yaklaşma hızlarını (1,0 m/s) gözden geçir | Hangi durumlar "yavaşlama" sayılır? | Seyir hızları ≥ 1,5 m/s | ● |
| B2 | `vision_msgs` girdileri | Algı girdileri `vision_msgs/Detection3DArray`; sahte algı da bu mesajla yayınlar; eski basit topic'ler çeviriciyle bir süre kalır | Mesajın alanlarını sen doldur (bir örnek) | Ağaç yeni mesajla aynı testleri geçiyor | ● |

## C. Engelden kaçma (yerel planlama)
| # | Adım | Ne yapılacak | Sen | Bitti sayılır | Durum |
|---|---|---|---|---|---|
| C1 | Ders: yöntem seçimi | DWA ile "şeridi kaydırma" (offset/lattice) karşılaştırması; yarışma engelleri sabit → önce basit kaydırma | Yöntemi sen seç, sprintte "neden" | Seçim ve gerekçe yazılı | ● |
| C2 | Simde engel + engel algısı | CARLA'ya sabit engel (senaryo düzenleyici); engel bilgisi önce CARLA'nın gerçek konumundan (sahte), `/algi/engeller` | Engeli senaryoda sen yerleştir | Engel `base_link`'te doğru konumda görünüyor | ● |
| C2b | Dinamik engel (yaya, araç) | Şartname: bekle **veya** hızını ayarla **veya** sakın (+50); çarpma = diskalifiye. Dinamik engel için kural: bekle, engel geçince devam | Statik ile dinamiği nasıl ayırırız? | Simde yaya geçerken bekleyip kalkıyor | ● |
| C3 | Kaçış yolu + karar | Yerel planlayıcı `/plan`'ı engelin yanından geçecek şekilde kaydırır; ağaçta "kaç" niyeti; yol kapalıysa dur | Kaçış mesafesini hesapla (araç genişliği + pay) | CARLA'da statik engelin yanından **sürtmeden** geçip şeride dönüyor (şartname: güvenli sakınma +50, sürterek −10, çarpma diskalifiye; çok erken başlanırsa sakınma sayılmayabilir) | ● |

## D. Park
| # | Adım | Ne yapılacak | Sen | Bitti sayılır | Durum |
|---|---|---|---|---|---|
| D1 | Şartname park kuralı | Park alanı nasıl verilir, hangi duruş sayılır (şartname) | Şartnameyi sen oku, özetle | Kural tek paragraf | ● |
| D2 | Boş park yeri seçimi | Şartname: park alanı ≥ 3 araçlık; bazı yerlerde araç/engel ya da park yasak levhası olabilir; uygun olmayan yere park −20. Kamerayla boş + levhalı yeri seç | Hangi bilgiler gerekir? | Simde dolu yeri atlayıp boş yeri seçiyor | ● |
| D3 | Park manevrası | Park girişinden **3 dakika içinde** park yerine yavaş yol + hizalanma; tekerlekler çizgiye değmeyecek (+80; eksik +20) | Hizalama toleransını hesapla (park yeri genişliği − araç genişliği) | CARLA'da 3 dk içinde çizgilere değmeden park | ● |

## H. Yarışma bütünlüğü (karar/planlama/kontrol çevresi)
| # | Adım | Ne yapılacak | Sen | Bitti sayılır | Durum |
|---|---|---|---|---|---|
| H1 | Şerit ihlali ölçümü | Şartname: iki teker şerit dışına çıkarsa her 10 s'de −50; ihlalsiz +50. Simde ölçen araç (tekerlerin şerit çizgisine göre konumu, CARLA GT) | İhlal sayma kuralını kendi cümlenle yaz | Tam turda ihlal sayısı raporlanıyor, 0 | ● |
| H2 | Yarışma kaydı | Şartname: itirazda hız, konum, sensör kaydı istenebilir. Otonom sürüşte otomatik rosbag (konum, hız, komut, karar, algı) | Hangi topic'ler kaydedilmeli? | Her koşuda kayıt dosyası oluşuyor | ● |
| H3 | Tünel (+200, isteğe bağlı) | Tünelde GPS yok → lokalizasyon teker+IMU(+VO) ile; planlayıcı tüneli içeren rotayı seçebilsin | Tünelde ne kadar kayarız? (F1 ile) | Simde tünelden geçip GPS dönünce düzeliyor | ○ |
| H4 | Tek komutla yarışma yığını | Lokalizasyon + planlama + karar + kontrol + kayıt tek launch (sim ve gerçek araç için) | | `ros2 launch ... yarisma.launch.py sim:=carla` tam tur | ● |

## E. Gerçek algı (CARLA'da)
> **07.12 karar (kullanıcı):** takım arkadaşlarını bekleme; algı, VSLAM, lokalizasyon dahil her şeyi biz birlikte yaparız. Yalnız
> donanım bilgisi (CAN biçimi, ölçüler) dışarıdan gelir; o da varsayımla, parametreli yazılır.
| # | Adım | Ne yapılacak | Sen | Bitti sayılır | Durum |
|---|---|---|---|---|---|
| E1 | Işık + levha tespiti | Kameradan tespit (YOLO vb.) → `vision_msgs`; mesafe (stereo/derinlik) | Sınıf listesini şartnameden çıkar | Tam turda ışık/levhalar gerçek algıyla çalışıyor | ○ |
| E2 | Stereo engel tespiti | Derinlikten engel konumu → `/algi/engeller` | | C3 sahte algı yerine gerçek algıyla geçiyor | ○ |
| E3 | Şerit algısı sağlamlaştırma | Mevcut osm/YOLO şerit düğümü → `/serit/durum`; yalnız Şerit modunda başlangıçta bariyere girme sorunu, kavşakta güven | | Yalnız Şerit modu 3 turda bariyersiz | ○ |
| E4 | Sürülebilir alan (Senaryo 4) | Kameradan sürülebilir alan → `nav_msgs/OccupancyGrid` (`base_link`); yerel planlayıcı bunu da engel sayar | Girdi biçimini birlikte seç | Şeritsiz alanda alan sınırında kalıyor | ○ |

## F. Lokalizasyon
| # | Adım | Ne yapılacak | Sen | Bitti sayılır | Durum |
|---|---|---|---|---|---|
| F0 | Lokalizasyon & global path (Azra–Enes kısmı) bizde | EKF + GPS + GEOJSON → `map` ve graf planlayıcı zaten bizde; RTK'sız sonuçları yorumla, GPS kesintisi testi (`gps_schedule`) | Kalibrasyonla hata tahmini | Kesinti testi ölçüldü | ◐ |
| F1 | VSLAM → EKF | RTAB-Map görsel odometri hızını EKF'e; başlangıçta GPS, sonra GPS'siz (Senaryo 3) | Kayma tahmini (m / 100 m) | GPS kesilince kayma ölçüldü | ○ |

## G. Gerçek araç
| # | Adım | Ne yapılacak | Bekleyen bilgi | Durum |
|---|---|---|---|---|
| G1 | Araç adaptörü | `/arac/komut` → VESC (hız) + STM32 (direksiyon, fren), 0,5 s bekçi. **Bilgi gelmeden varsayılan CAN biçimiyle, parametreli yaz** (sim'de sahte CAN ile test) | CAN mesaj biçimi, direksiyon geri bildirimi, tam direksiyon açısı (gelince parametre değişir) | ○ |
| G2 | Gerçek ölçümler | IMU sapması, teker yarıçapı, GPS gecikmesi ve τ | Araç | ○ |

## Şartnameden çıkan cevaplar (07.12)
- **±1 m yalnız ileri-geri**: "aracın ön uç noktasının, JSON'daki noktanın en fazla 1 metre gerisinde veya 1 metre ilerisinde" (görev ve yolcu noktaları). Ölçüm ön uç + yön.
- Kırmızı ışık: 0–5 m içinde dur. Yeşil: 5 s içinde kalk. Park: giriş noktasından sonra 3 dk. Minimum hız: yürüme hızından hızlı.
- Dereceye girmek için en az 2 turda **ihlalsiz** park bölgesine giriş şart.

## Günlük
- 07.12 gece: D18. H1 şerit ihlali ölçer (köprü `/demetal/serit_gt` 10 Hz → `serit_ihlal_olcer` → `/degerlendirme/serit_ihlal`, kokpitte gösterge), H2 otomatik rosbag (`~/Desktop/Dematal-YZT-arsiv/kayitlar/`, ~29 MB/tur), H4 `ros2 launch mergen_davranis yarisma.launch.py sim:=carla` + `tools/carla/tam_tur_testi.sh`. Tam tur (1. park yerinde bariyer): gorev_1 +70, gorev_2 +70, park 3. yer 4/4, takılma 0, **şerit ihlali 0**. Kayıttan bulunan iki ölçer hatası: (1) gebze yolları kısa parçalara bölünmüş, duran aracın 4 tekeri 4 road_id'ye düşüyordu → kimlik yerine aracın kendi şeridine geometrik yanal uzaklık; (2) waypoint yönü bazı parçalarda ters → "karşı şerit" kuralı kaldırıldı (bilinen sınır: karşı şeritte uzun sürüş tek ihlal). Park manevrası muaf. Kayıt oynatarak ölçeri CARLA açmadan yeniden denedik. **Açık:** gerçek bir şerit dışı çıkışla canlı pozitif deneme yapılmadı (birim testleri var); gorev_2 yanal 1,6–1,8 m, bizim 1,75 m yanal sınırı sınırda (şartname yalnız ileri-geri).
- 07.12 gece: D17 park. CARLA haritasında otopark yok; ölçüm (ground_projection, 25 cm adım): park_giris'ten ~16 m sonra yol bitiyor, iki şerit genişliğinde (~5,7 m) düz yol sonu; şeridin sağındaki asfalt 1 m bariyerin ötesinde. 3 yer yol sonunda yan yana (1,85 × 3,6 m; araç 1,22 × 2,08). 1. yerde bariyer, 2. park_yasak → araç 3. yeri seçti, **GT ile 4/4 teker içeride** (yan 0,18 m), park girişinden ~12 s. Bulunanlar: test engeli kaldırıma spawn olmuyordu (köprü yükseltip deniyor); yetim test düğümleri (eski planlayıcının kalıcı /plan'ı yeni koşuyu bozdu); virajda 2,8 m/s bordüre çarpma → yanal ivme 1,5 → 1,0; takılma eşiği 0,05 → 0,15 m/s (sürtünen araç 27 s geç yakalanıyordu). A4 canlıda tetiklendi (kurtarma denendi).
- 07.12 gece: D16 (C1–C3 rota kaydırma yerel planlayıcı, A4 takılma). CARLA: rotaya park etmiş araç → 18 m önce soldan sakındı, en küçük boşluk **0,78 m** (sürtme yok), şeride döndü, tam tur (iki durak +70, gerçek CARLA ışığında dur-kalk, park). Bulunan: yerel_planlayici.py çalıştırma izni yoktu (launch çöktü); yerel planlayıcı ideal algıyı dinlemiyordu → `algi_kaynagi` kontrole de eklendi. A4 birim testli, simde denenmedi. 42 ağaç + 64 pytest.
- 07.12 gece: D15 (B2–B5, C2b, CARLA ideal algı). CARLA: ideal algıyla gerçek ışıklar ağaca geliyor; gorev_2 yeni tolerans kuralıyla geçti (ileri 0,02 / yanal 1,64 → +70); sahte sabit kırmızı ışıkta ön uç ışığa **1,50 m**'de durdu (0–5 m ✅), yeşilde **0,77 s**'de kalktı (≤ 5 s ✅). 37 ağaç + 55 pytest.
- 07.12 gece: A2 + A3 kodlandı (D14; 29 ağaç + 50 pytest). CARLA: tam turda yanlış alarm yok (yeniden plan 0); sahte "sola dönülmez" levhası → ağaç yasak yayınladı → planlayıcı yeni rota (116 m) → yol_takip izledi → görevler tamam. Kaçırılan dönüş canlı denenemedi (klavyeyle düz sürüş araç kaldırıma dayandı → A4 takılma eksiği bulundu; ayrıca 16 m yandaki hedef "geçildi" sayıldı → D15'e eklendi).
- 07.12: Plan yazıldı; şartname puan tablosuyla B3–B5, C2b, D2–D3, H1–H4 eklendi. A1 başladı: graf + Dijkstra el hesabı (A→B→D 7 m, A→C→D 8 m) doğru.
