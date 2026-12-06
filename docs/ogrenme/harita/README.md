# Teknoloji Haritası

Otonom araçta çok fazla teknoloji var. Bu sayfanın amacı her birini **bir rafa koymak**: yeni bir şey görünce "bu hangi kutuya giriyor?" diye sorup yerine yerleştirmek. Böylece her şey her şeye karışmıyor.

Başlangıç: 03.12.2026. Yeni öğrenilen her teknoloji bu sayfaya bir satır olarak eklenir.

## Büyük resim: dört kutu

Araç saniyede onlarca kez dört soruya cevap verir. Her teknoloji bu sorulardan **birine** verilmiş bir cevaptır.

```
 kamera / radar ──▶ [ ALGI ] ──────────── "şerit şurada, engel şurada" ──┐
 GPS / IMU / teker ▶ [ LOKALİZASYON ] ─── "ben buradayım (x, y, yön)" ──┤
                                                                        ▼
                     [ PLANLAMA + KARAR ] ─ "şu davranış, şu nokta, şu hız"
                                                                        ▼
                     [ KONTROL ] ────────── direksiyon açısı, gaz / fren ──▶ VESC / STM32

 Altyapı (hepsinin altında): ROS 2, TF, simülatörler
```

- Kutular birbirine **tek bir çıktı** verir. Kutunun içinde hangi yöntem kullanıldığı dışarıyı ilgilendirmez.
- "Bir problemin tek çözümü yok" demek: **aynı kutuya giren birden çok alternatif** var demek. YOLO ile osm aynı kutuda, aynı işi farklı yollarla yapıyor.
- `docs/ogrenme/02-otonom-arac-nasil-yurur.md` aynı şeyi beş adımda anlatıyor (karar ayrı bir kutu). Burada karar, planlama kutusunun içinde.

## Yeni bir şey görünce sorulacak üç soru

1. **Hangi kutu?**
2. **Ne alıyor, ne veriyor?** (girdi → çıktı)
3. **Alternatifine göre neyi feda ediyor?**

Üçünü cevaplayabiliyorsan o teknolojiyi "biliyorsun"; içinin nasıl çalıştığını bilmek zorunlu değil. Cevaplayamıyorsan aşağıdaki **park listesine** yaz ve şimdilik geç.

## Derinlik: T şekli

| Seviye | Nerede | Ne kadar |
|---|---|---|
| Geniş, ince | bütün kutular | sadece üç sorunun cevabı |
| Orta | lokalizasyonun komşuları: algı, kontrol | kabaca nasıl çalıştığı |
| **Derin** | **lokalizasyon** (benim görevim) | bozulduğunda kendim düzeltebilecek kadar |

Bir oturumda tek kutu. Yan konu çıkarsa park listesine.

**Durum işaretleri:** ● derin · ◐ nasıl çalıştığını biliyorum · ○ sadece kutu + girdi/çıktı · · henüz bakılmadı.
İlk değerler 03.12.2026'da Claude'un tahmini; kendin düzelt.

---

## ALGI: "Etrafımda ne var?"

| Teknoloji | Girdi → Çıktı | Alternatifine göre | Projede | Durum |
|---|---|---|---|---|
| **osm** (klasik şerit takibi) | kamera resmi → şerit eğrisi (metre) | model ve eğitim gerektirmez; elle ayar ister, yolun düz olduğunu varsayar | `carla/ros2_ws/.../osm_serit.py`. Not: [algi-serit-osm.md](algi-serit-osm.md) | ◐ |
| **YOLO segmentasyon** (`best.pt`, Talos) | kamera → şerit pikselleri (maske) | gölgeye/ışığa daha dayanıklı olabilir; GPU ve etiketli veri ister | `lane_follow_node.py` (`detector:=yolo`) | ○ |
| **YOLO tespit** (takımın 25 sınıflı modeli) | kamera → levha / ışık / duba kutuları | tek geçişte hızlı | KTR 7.2.2 | ○ |
| **UFLD** | kamera → şerit noktaları (derin öğrenme) | KTR'deki gerçek araç şerit yöntemi | KTR 7.2.4 | · |
| **Radar** (TI AWR1843) | radyo yansıması → engel mesafesi ve hızı | ışıktan, havadan etkilenmez; çözünürlüğü düşük | KTR | ○ |
| **Derinlik kamerası** (Orbbec) | piksel başına mesafe | yakında hassas; güneşte zayıf (kızılötesi) | KTR | ○ |

## LOKALİZASYON: "Ben neredeyim?" (derin kutu)

| Teknoloji | Girdi → Çıktı | Alternatifine göre | Projede | Durum |
|---|---|---|---|---|
| **Teker odometrisi** | enkoder → hız (v, dönüş hızı) | ucuz ve sürekli; teker kayınca ve zamanla hata birikir | `wheel_odometry.py` | ◐ |
| **IMU** | dönüş hızı, ivme | yön değişimini çok iyi ölçer; sapması (bias) birikir | `imu_bias.py` | ◐ |
| **GPS (RTK'sız)** | uydu → enlem/boylam (~0,8 m) | mutlak konum verir; gürültülü ve yavaşça kayar | `sensor_model.py` (NORTK) | ◐ |
| **Kalman / EKF** | tahmin + ölçümler → en iyi tahmin | ölçümleri güvenilirliğine göre birleştirir; doğrusal yaklaşım kullanır (alternatif: UKF) | `robot_localization` | ◐ |
| **Dual-EKF + navsat** | yerel EKF (pürüzsüz) + global EKF (GPS'li) | sıçramasız `odom` ve mutlak `map` aynı anda | `dual_ekf.yaml` | ◐ |
| **GPS start kalibrasyonu** | bilinen nokta → GPS kayması | ucuz ve etkili; bilinen koordinat gerekir, zamanla eskir | `gps_ofset_kalibrasyon.py` | ◐ |
| **Görsel odometri (VO)** | ardışık kareler → hareket | teker kaymasından etkilenmez; doku (desen) gerekir | henüz yok | ○ |
| **RTAB-Map** | kamera + önceden çıkarılmış harita → mutlak konum | GPS'ten bağımsız düzeltme; ışık değişimine hassas, işlem gücü ister | not: [lokalizasyon-rtabmap.md](lokalizasyon-rtabmap.md) | ○ |
| **cuVSLAM** (Isaac ROS) | stereo (+ IMU) → odometri + harita + mutlak konum | GPU'da hızlı, Orin'in zayıf işlemcisini boşaltır; NVIDIA'ya bağlı, kara kutu, sürümü ROS dağıtımına kilitli | not: [lokalizasyon-isaac-ros.md](lokalizasyon-isaac-ros.md) | ○ |
| **ZED Positional Tracking** | ZED görüntü + IMU → konum | kurulumu en kolay, düşük yük; yalnız ZED, kapalı kod | CLAUDE.md "Alınan kararlar" | · |

## PLANLAMA + KARAR: "Ne yapayım, nereye gideyim?"

| Teknoloji | Girdi → Çıktı | Alternatifine göre | Projede | Durum |
|---|---|---|---|---|
| **Davranış ağacı** (Behavior Tree) | algı + konum → hangi davranış (sür, dur, yanaş…) | durum makinesine (FSM) göre düzenli, öncelikler açık | `mergen_davranis` (BT v4), KTR 7.3. Not: [planlama-davranis-agaci.md](planlama-davranis-agaci.md) | ○ |
| **Waypoint / GEOJSON rota** | harita noktaları → `/plan` ve `/goals` | basit; konumun doğru olmasına bağlı | `mergen_planlama/planlayici.py`, `geojson_goals.py` | ◐ |
| **Dijkstra / A\* / Hybrid A\* / D\* Lite** | yol grafı + hedef → yol (`/plan`) | Dijkstra graflı en kısa yol; Hybrid A\* dönüş yeteneğini katar; D\* Lite harita değişince hızlı yeniden planlar | `mergen_planlama` (`graf_planlayici.py` Dijkstra), KTR 7.2.6 | ○ |
| **DWA** | engeller + hız → kısa vadeli güvenli hız/yön | anlık engelden kaçar; uzun vadeyi görmez | KTR 7.2.6 | ○ |

## KONTROL: "Direksiyonu, gazı ne yapayım?"

| Teknoloji | Girdi → Çıktı | Alternatifine göre | Projede | Durum |
|---|---|---|---|---|
| **Pure Pursuit** (yanal) | ileride bir hedef nokta → direksiyon açısı | basit ve kararlı; virajın içinden keser | `mergen_kontrol` (`pure_pursuit.py` / `yol_takip.py`) + osm. Not: [kontrol-pure-pursuit.md](kontrol-pure-pursuit.md) | ◐ |
| **PID** (boylamsal) | hedef hız − ölçülen hız → gaz / fren | araç modeli gerektirmez; ayar ister | `mergen_kontrol/hiz_pid.py` (CARLA köprüsü + Gazebo ortak), KTR. Not: [kontrol-pid.md](kontrol-pid.md) | ○ |
| **P kontrol** (YOLO şerit yolu) | piksel sapması → açı | en basiti; hız ve geometri bilmez | `lane_follow_node.py` | ○ |
| **Stanley**, **MPC** | Pure Pursuit'in alternatifleri | Stanley: ön aksa göre; MPC: geleceği optimize eder, ağır | — | · |

## ALTYAPI

| Teknoloji | Ne | Durum |
|---|---|---|
| **ROS 2 Humble** (düğüm, konu, remap) | parçaların birbiriyle konuşması | ◐ |
| **TF2, REP-105** | `map → odom → base_link` koordinat zinciri | ◐ |
| **Gazebo 11**, **CARLA 0.9.15** | simülatörler (TALOS sim portu / Bilişim Vadisi parkuru) | ◐ |
| **Docker** | farklı ROS dağıtımlarını aynı PC'de denemek | · |
| **Isaac ROS** (NITROS) | NVIDIA'nın GPU'lu ROS 2 paketleri; veri düğümler arasında GPU'da kalır. Not: [lokalizasyon-isaac-ros.md](lokalizasyon-isaac-ros.md) | ○ |

---

## Park listesi (sonra bakılacak)

- [ ] UFLD nasıl çalışıyor, osm'ye göre farkı
- [x] ROS 2 dağıtım seçimi + TurtleBot testi → `docs/takim/ros2_dagitim_raporu.md` (04.12; takıma sunulacak)
- [ ] Stanley / MPC
- [x] cuVSLAM → [lokalizasyon-isaac-ros.md](lokalizasyon-isaac-ros.md) (05.12)
- [ ] "osm" adının açılımı (arkadaşa sorulacak; kodda yazmıyor)
- [ ] Kalman 1B adım 1 sorusu (K, x, σ) cevaplanacak

---

## Mentöre not

Merhaba! Ben takımda **lokalizasyon + Visual SLAM** sorumlusuyum. Amacım takımdaki yazılımın genelini de anlamak. Bu repo kişisel çalışma alanım: simülasyon, testler ve öğrenme notları. Kodun büyük kısmını Claude Code ile birlikte yazdım; her adımı anlayarak ilerlemeye çalışıyorum.

**Önerilen okuma sırası:**
1. Bu sayfa (genel harita)
2. `docs/ogrenme/02-otonom-arac-nasil-yurur.md` (bütün sistem)
3. `mergen_ws/README.md` (lokalizasyon: ne yapıldı, ölçülen sonuçlar)
4. `carla/README.md` (CARLA'da sürüş ve lokalizasyon)
5. `CLAUDE.md` → "Alınan kararlar" ve "Nerede kalındı" (proje günlüğü)

**Yardımını en çok istediğim yerler:**
- Öğrenme önceliğim (T şekli: derin lokalizasyon, diğer kutular sığ) doğru mu?
- Lokalizasyon mimarisi kararları (Dual-EKF, GPS'in rolü, RTK yokken ne yapmalı)
- Sıradaki büyük adım: RTAB-Map ile görsel lokalizasyon planı
