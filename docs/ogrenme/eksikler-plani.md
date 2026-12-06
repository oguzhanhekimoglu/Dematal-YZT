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
| A2 | Yeniden planlama | Ağaç rotadan uzaklaşmayı (ör. yanal hata > 3 m, dönüş kaçtı) fark edince `/planlama/yeniden_planla`'yı çağırır; planlayıcı **şimdiki konumdan** kalan hedeflere yeni rota çizer | Eşiği sen seç (neden 3 m?) | CARLA'da araç elle yanlış sokağa sokulunca yeni rota çizip görevleri tamamlıyor | ○ |
| A3 | Dönüş yasağı | `sola_donulmez` / `saga_donulmez` / `girilmez` levhası → planlayıcı o kenarı yasaklar, yeniden planlar | Grafta hangi kenarın silineceğini kâğıtta bul | Sahte levhayla CARLA'da araç yasak dönüşü yapmıyor | ○ |

## B. Karar doğrulama
| # | Adım | Ne yapılacak | Sen | Bitti sayılır | Durum |
|---|---|---|---|---|---|
| B1 | Levha kurallarını simde dene | DUR, hız sınırı 20/30, yaya geçidi, girilmez — sahte algıyla CARLA turu | **Kokpitten sen sürersin**, ekran kaydı (sprint videosu) | Her kural beklenen davranışı gösteriyor; hatalar listelendi ve düzeltildi | ○ |
| B2 | `vision_msgs` girdileri | Algı girdileri `vision_msgs/Detection3DArray`; sahte algı da bu mesajla yayınlar; eski basit topic'ler çeviriciyle bir süre kalır | Mesajın alanlarını sen doldur (bir örnek) | Ağaç yeni mesajla aynı testleri geçiyor | ○ |

## C. Engelden kaçma (yerel planlama)
| # | Adım | Ne yapılacak | Sen | Bitti sayılır | Durum |
|---|---|---|---|---|---|
| C1 | Ders: yöntem seçimi | DWA ile "şeridi kaydırma" (offset/lattice) karşılaştırması; yarışma engelleri sabit → önce basit kaydırma | Yöntemi sen seç, sprintte "neden" | Seçim ve gerekçe yazılı | ○ |
| C2 | Simde engel + engel algısı | CARLA'ya sabit engel (senaryo düzenleyici); engel bilgisi önce CARLA'nın gerçek konumundan (sahte), `/algi/engeller` | Engeli senaryoda sen yerleştir | Engel `base_link`'te doğru konumda görünüyor | ○ |
| C3 | Kaçış yolu + karar | Yerel planlayıcı `/plan`'ı engelin yanından geçecek şekilde kaydırır; ağaçta "kaç" niyeti; yol kapalıysa dur | Kaçış mesafesini hesapla (araç genişliği + pay) | CARLA'da engelin yanından geçip rotaya dönüyor | ○ |

## D. Park
| # | Adım | Ne yapılacak | Sen | Bitti sayılır | Durum |
|---|---|---|---|---|---|
| D1 | Şartname park kuralı | Park alanı nasıl verilir, hangi duruş sayılır (şartname) | Şartnameyi sen oku, özetle | Kural tek paragraf | ○ |
| D2 | Park manevrası | Park girişinden park yerine yavaş yol + hizalanma + dur | Son hizalama toleransını hesapla | CARLA'da park yerinde tolerans içinde duruyor | ○ |

## E. Gerçek algı (CARLA'da)
| # | Adım | Ne yapılacak | Sen | Bitti sayılır | Durum |
|---|---|---|---|---|---|
| E1 | Işık + levha tespiti | Kameradan tespit (YOLO vb.) → `vision_msgs`; mesafe (stereo/derinlik) | Sınıf listesini şartnameden çıkar | Tam turda ışık/levhalar gerçek algıyla çalışıyor | ○ |
| E2 | Stereo engel tespiti | Derinlikten engel konumu → `/algi/engeller` | | C3 sahte algı yerine gerçek algıyla geçiyor | ○ |

## F. Lokalizasyon
| # | Adım | Ne yapılacak | Sen | Bitti sayılır | Durum |
|---|---|---|---|---|---|
| F1 | VSLAM → EKF | RTAB-Map görsel odometri hızını EKF'e; başlangıçta GPS, sonra GPS'siz (Senaryo 3) | Kayma tahmini (m / 100 m) | GPS kesilince kayma ölçüldü | ○ |

## G. Gerçek araç
| # | Adım | Ne yapılacak | Bekleyen bilgi | Durum |
|---|---|---|---|---|
| G1 | Araç adaptörü | `/arac/komut` → VESC (hız) + STM32 (direksiyon, fren), 0,5 s bekçi | CAN mesaj biçimi (Faruk), direksiyon geri bildirimi (Levent), tam direksiyon açısı | ○ |
| G2 | Gerçek ölçümler | IMU sapması, teker yarıçapı, GPS gecikmesi ve τ | Araç | ○ |

## Günlük
- 07.12: Plan yazıldı. A1 başladı: graf + Dijkstra el hesabı (A→B→D 7 m, A→C→D 8 m) doğru.
