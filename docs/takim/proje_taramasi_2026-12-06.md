# Proje taraması — Bölüm 1–5 ve öncelikli liste (06.12.2026)

Salt okuma taraması (agy + Claude doğrulaması). Bölüm 1–2 ayrı sohbette kullanıcıya sunuldu; Bölüm 3–5 ve birleşik liste aşağıda.

## Raporun ardından aynı gün düzeltilenler
- **osm şerit dingili** (P1): `osm_serit.py` artık dingili `/demetal/arac_olculeri`'den alıyor (CARLA 1,50 m), ×1,85 kaldırıldı, bakış noktası arka aksa taşındı, max açı 25°. CARLA: şerit açısı ±30° doyması bitti, Rota + Şerit'te şerit gerçekten kullanılıyor; yalnız Şerit modu bariyere girmedi (kavşakta şerit güveni düşünce güvenli durdu).
- **Davranış ağacı** (P1): DUR levhası ile yolcu beklemesi ayrı zaman anahtarı; DUR levhasında önce tam duruş, bekleme sırasında levha kilitli (26 test).
- **Kokpit** (P2): ağaç hata ile kapanınca kontrol de durur ve mod Dur; `gz_mod` yalnız başarılı açılışta değişir; Konum sayfası kilitli okuma; köprüden kalkan `waypoint_durum` ölü kodu silindi.
- **`tools/carla/lok_kosu.sh`** (P1): ortak mimariye taşındı (köprü + lokalizasyon + planlama/kontrol + ağaç); CARLA'da tam tur doğrulandı.
- **Belgeler** (P2): ortak mimariye göre güncellendi (README'ler, harita notları, vslam-plan, Dijkstra, Foxy kalıntısı).

## Kullanıcı kararı bekleyenler (eski bulgular, dokunulmadı)
Aşağıdaki listede "Açık" olan P1/P2 satırları: RTK varsayılanı, `gps_ofset_kalibrasyon` (0,0), CARLA klavye odak freni, `lane_follow.launch.py` argüman tipleri, lokalizasyon araçlarının uç durumları, `tools/run_*.sh`, ölü kod.

---


---

# Bölüm 3: `kokpit/` ve Ortak Modül Paketleri (`mergen_davranis`, `mergen_planlama`, `mergen_kontrol`)

## Ne işe yarar
- **`kokpit/`**: CARLA 0.9.15 ve Gazebo 11 (`cart_sim`) için tek PyQt5 kontrol arayüzü (`./kokpit.sh`). Süreç yönetimi (`moduller.py`), ROS 2 veri toplama ve SE(2)/Kabsch iz hizalama (`ros_veri.py`), ön kamera / VSLAM / kuşbakışı (`ekranlar.py`), senaryo düzenleyici (`senaryo.py`, `harita.py`, `carla_baglanti.py`).
- **`mergen_planlama`**: CARLA API'siz küresel yol planlayıcı (`planlayici.py` → `/plan` `nav_msgs/Path`). `gebze_yol_grafi.json` üzerinde saf Python `heapq` Dijkstra (`graf_planlayici.py`), grafsız/Gazebo ortamında düz çizgi (`duz_planlayici.py`) ve 3× `/fromLL` ile ENU↔`map` kalibrasyonu (`geo_donusum.py`).
- **`mergen_kontrol`**: Simülatörden bağımsız Pure Pursuit (`pure_pursuit.py`) + sürüş kaynağı karıştırıcı (`kaynak_secici.py`: `rota`/`serit`/`hibrit`) → `/arac/komut` (`yol_takip.py`), ortak `HizPID` (`hiz_pid.py`) ve Gazebo adaptörü (`gazebo_adaptor.py` → `/cart`).
- **`mergen_davranis`**: BehaviorTree.CPP v4 karar düğümü (`davranis_agaci`, 10 Hz, `agaclar/yarisma.xml`). Öncelik sırası: `Guvenlik` > `TrafikIsigi` > `Baslangic` (12 s bekleme + yön arama) > `Levhalar` > `Gorev` (yolcu/geçiş/park). Sahte algı: `sahte_algi.py`.

## Hatalar
1. **`kokpit/kokpit.py:818-830` (CARLA klavyede odak kaybı frenlemiyor)** — Belirti: `sayfalar.py:36,765` pencere odaktan çıkınca aracın fren yapacağını söyler; ancak CARLA kolu (`821-830`) yalnızca `self.tuslar.clear()` yapıp `fren = 0.0` gönderir (Gazebo kolu `806`'da `brake=1.0` gönderir). Senaryo: Kullanıcı CARLA'da `W` ile hızlanırken başka pencereye Alt-Tab yaparsa araç fren yapmadan serbest süzülür (köprüdeki `0.5 s` zaman aşımı yalnız düğüm susunca devreye girer; kokpit `0.0` basmaya devam ettiği için hiç susmaz).
2. **`mergen_davranis/src/dugumler/kosullar.cpp:289-295` + `eylemler.cpp:138` (Paylaşılan bekleme sayacı DUR levhasını yoksaydırır)** — Belirti: Hem `DurLevhasiBekle` (3 s) hem `YolcuBekle` (17 s) aynı `SON_BEKLEME_BITIS_S` kara tahta anahtarını yazar. Senaryo: Araç yolcu durağında 17 s beklemeyi bitirip kalktıktan 2 s sonra `6 m` içinde bir `dur` levhası algılanırsa `LevhaVarMi(..., bekleme_sonrasi_yoksay_s="8.0")` bunu yeni bitmiş DUR beklemesi sanıp `FAILURE` döner ve araç DUR levhasını ihlal eder (`-50 p`).
3. **`mergen_davranis/agaclar/yarisma.xml:106-112` (DUR levhasında tam duruş beklenmiyor + tek kare kayıpta sayaç iptali)** — Belirti: `DurLevhasiKurali` `<Sequence>` altında `LevhaVarMi` her tick sınanır ve öncesinde `TamDurBekle` yoktur. Senaryo: Araç `3 m/s` hızla yaklaşırken `Bekle(3.0)` hareket hâlinde başlar; ayrıca algı 1 tick kesilirse veya `>6 m` saparsa `Sequence` başarısız olur, `Bekle::onHalted()` sayacı sıfırlar.
4. **`kokpit/kokpit.py:860-861` (Ağaç çökünce `kontrol` açık kalıyor)** — Belirti: Kullanıcı `davranis` modülünü elle kapatınca `kapat()` (`490-510`) `kontrol`'ü kapatıp modu `Dur`'a alır; fakat `davranis` hata ile kapanırsa (`tazele()` `860`) yalnız `rota_modu=False` yapılır, `kontrol` açık kalır ve kokpit UI `Rota` modunda görünür (`yol_takip` 2 s `/karar/komut` zaman aşımıyla frenlese de durum tutarsızdır).
5. **`kokpit/kokpit.py:446,455-466` (Başlatma başarısızlığında `gz_mod` kirleniyor)** — Belirti: `gz_test` veya `davranis` açılırken `self.gz_mod` (`'harici'` / `'waypoint'`) `m.ac()` çağrısından önce değiştirilir; `m.ac()` hata verirse `gz_mod` yanlış modda kalır.
6. **`kokpit/sayfalar.py:1877-1881` (Kilitsiz veri okuma)** — Belirti: `KonumSayfasi.tazele()` CARLA kolunda `v.vslam.hata` ve `v.ekf.hata` alanlarını `with v.lock:` almadan okur (Gazebo kolu `1847` kilitli); ROS iş parçacığı `sifirla()` ile eşzamanlı yarışabilir.
7. **`kokpit/kokpit.py:806` (Odak kaybında yön sıfırlanırken `cart_gonder` eksik işaret tutarsızlığı değil ama ani duruş)** — Gazebo'da `activeWindow() is None` iken `self.yon` yavaşça sıfıra çekilse de `brake=1.0` basıldığı için güvenlidir; `kokpit/moduller.py:212-218` `Popen` hata verirse `log` dosya tanıtıcısı `finally` olmadan açık kalır.
8. **`pyflakes` önemli bulgular:** `kokpit/ekranlar.py:161` (`kamera` atanmış ama kullanılmamış), `kokpit/kokpit.py:42` (`SURUS_MODLARI` kullanılmayan import), `kokpit/sayfalar.py:7` (`json` kullanılmayan import). Undefined name hatası **yok**.

## Ölü kod
- `kokpit/ekranlar.py:450-453` ve `kokpit/ros_veri.py:101,202,339-345`: `self.wp`, `/demetal/waypoint_durum` aboneliği ve `surus.get('mod') in ('waypoint', 'hibrit')` kontrolü (yeni adaptör köprüde artık yayınlanmıyor).
- `mergen_planlama/araclar/carla_graf_aktar.py:171-176,185`: `topoloji` JSON'a yazılıyor, `GrafPlanlayici` tarafından hiç okunmuyor.
- `carla/ros2_ws/src/demetal_lane/demetal_lane/rota.py` ve `waypoint_takip.py`: `carla_bridge.py` artık import etmiyor (yalnız `rota.py --dene` çevrimdışı test için duruyor).

## Belge-kod uyuşmazlığı
- `mergen_davranis/README.md:4,124,208-211`: Köprünün Pure Pursuit'ine `waypoint`/`hibrit` gönderildiği ve elle çalıştırmada yalnız köprü + lokalizasyon + `davranis_agaci` yettiği yazıyor; varsayılan `uygulayici:=ortak` için `mergen_kontrol ortak_kontrol.launch.py` ve `geojson_goals.py` zorunludur. `agaclar/yarisma.xml:219` yorumu hâlâ eski `carla_bridge` `target_speed=3.0` adını taşır.
- `mergen_ws/src/mergen_kontrol/README.md:101`: Gazebo CLI örneğinde `davranis_agaci` verilmemiş; tek başına çalışır ama `mergen_davranis`'teki durak/güvenlik kuralları olmadan sürer (not düşülmeli).

## Şüpheli
- **TAHMIN (`mergen_kontrol/scripts/yol_takip.py:327-342`):** `surus_kaynagi == 'serit'` dalı `odom_msg` denetiminden önce erken döner; şerit sürüşünde odom gerekmez ancak `kokpit` için yayınlanan `/kontrol/durum` içindeki `kalan_m`/`yanal_hata_m` bayat veya 0 kalır.
- **TAHMIN (`mergen_planlama/mergen_planlama/graf_planlayici.py:175-177`):** `oturt()` içinde `yaricap=4.0 m` ve `<30°` yön uyumlu aday yoksa tüm düğümlerden `argmin(d)` seçilir; çift yönlü dar sokakta araç `>30°` açılıysa ters şerit düğümüne oturabilir.
- **TAHMIN (`kokpit/moduller.py:578`):** Kokpitte Gazebo Lokalizasyon varsayılan olarak `degerlendirme:=true` ile açılır; her kokpit koşusu `mergen_ws/results/eval_<zaman>/` klasörü üretir (uzun koşuda disk büyür).

---

# Bölüm 4: `tools/`

## Ne işe yarar
- `tools/clean_sim.sh`: Açık kalan Gazebo / ROS 2 sim süreçlerini kapatır.
- `tools/run_gps_test.sh`, `run_err_test.sh`, `run_yaw_check.sh`, `evo_report.sh`, `evo_summary.py`: Gazebo lokalizasyon ve `evo` otomasyon betikleri.
- `tools/carla/`: CARLA çoklu lokalizasyon koşusu (`lok_toplu.sh`, `lok_kosu.sh`), mutlak konum kaydı (`mutlak_kayit.py`), tablo analizi (`kal_analiz.py`).
- `tools/vslam/vo_karsilastir.py`: Rosbag'den `/vo` vs `/demetal/odom` hizalı VO hata hesabı.
- `tools/dagitim/`: ROS 2 dağıtım seçimi (Seviye 1 `paket_kontrol.sh`, Seviye 2+4 `mergen-klasik/` ve `mergen-jazzy/`, Seviye 3 `seviye3/` rosbag oynatma).

## Hatalar
1. **`tools/carla/lok_kosu.sh:15-16` (P1 — Araç hiç kalkmaz, tüm toplu CARLA testi boşa gider)** — Belirti: `carla/calistir.sh control:=waypoint lane:=false rota:=ucuncutur ... baslangic_bekleme_s:=12.0` çağrılıyor. Neden: 06.12 ortak modül mimarisinde `carla_bridge.py` yalnız adaptördür (`waypoint`→`ortak` eşlenir, `rota` ve `baslangic_bekleme_s` parametreleri yoktur); `mergen_kontrol ortak_kontrol.launch.py` ve `mergen_davranis` başlatılmadığı için `/arac/komut` hiç gelmez ve araç 110 s boyunca durur, `gps_heading` 15 m düz gidemediği için datum kurulmaz.
2. **`tools/carla/lok_kosu.sh:7` + `tools/carla/lok_toplu.sh:6` (Sabit kullanıcı yolu)** — Belirti: `cd /home/th3g3ntl3man/Desktop/Dematal-YZT` sabit yazılmış; başka makine/kullanıcıda betik başarısız olur (`$(cd "$BURASI/../.." && pwd)` kullanılmalı).
3. **`tools/run_gps_test.sh:13` (RTK'lı varsayılan + argüman almıyor)** — Belirti: `gps_test.launch.py` varsayılanı `realistic:=false` ve `gps_schedule:=0:FIX`; betik `"$@"` iletmeyip yalnızca `yaw` ve `label` alıyor. Ayrıca `run_gps_test.sh:13`, `run_err_test.sh:12`, `run_yaw_check.sh:10` `timeout` komutunda `-s INT` kullanmadığından süreçler `SIGTERM` ile kapanır.
4. **`tools/vslam/vo_karsilastir.py:29-30,44` (Boş veri / sıfır yolda çökme)** — Belirti: Rosbag'de `/vo` veya `/demetal/odom` yoksa `IndexError`; araç durduysa (`yol == 0`) `100*e[-1]/yol` `ZeroDivisionError` verir.
5. **`tools/evo_summary.py:24` (Eksik argüman denetimi yok)** — `sys.argv[1]` verilmezse `IndexError`.
6. **`tools/carla/mutlak_kayit.py:6` (`pyflakes`)** — `from rclpy.qos import qos_profile_sensor_data` kullanılmayan import.

## Ölü kod / Belge-kod uyuşmazlığı
- `tools/evo_report.sh:14`: `$E/evo_config set ...` kullanıcının global `~/.evo/settings.json` ayarını kalıcı olarak değiştirir (ortam/bayrak yerine yan etki).

## Şüpheli
- **TAHMIN (`tools/dagitim/seviye3/oynat.sh:12` ve `mergen-*/calistir.sh:47-48`):** `--user 1000:1000` (oynat.sh) ve `-e HOME=/home/ubuntu` / `--device /dev/dri` (calistir.sh) UID≠1000 veya GPU DRI aygıtı olmayan sistemlerde izin/cihaz hatası verebilir.

---

# Bölüm 5: `docs/` ve Tüm README'ler

## Ne işe yarar
- Kök `README.md`, `mergen_ws/README.md`, `carla/README.md`, `kokpit/README.md`, `mergen_ws/results/README.md`, paket README'leri, `docs/ogrenme/` (01–04, `localization-01/02`, `vslam-plan.md`, `harita/*.md`) ve `docs/takim/ros2_dagitim_raporu.md`.
- **Kırık Markdown bağlantısı:** Otomatik link kontrolünde tüm göreceli `[...](...)` bağlantıları doğrulandı, **0 kırık bağlantı** bulundu.

## Belge-kod uyuşmazlığı (ve güncel olmayan komut/yollar)
1. **`mergen_ws/README.md:241` ve `mergen_ws/src/mergen_localization/launch/carla_lokalizasyon.launch.py:4,7,47,51`:**
   - Eski köprü komutu: `carla/calistir.sh control:=waypoint lane:=false rota:=ucuncutur ... gnss_sigma:=0 gnss_hz:=10 baslangic_bekleme_s:=8`. Gerçekte köprüde artık `waypoint`/`rota`/`baslangic_bekleme_s` yok (`ortak_kontrol.launch.py` + `davranis_agaci.launch.py` gerekir), `gnss_sigma:=0` tamsayı sayıldığı için `0.0` olmalıdır, start beklemesi `>=12` s olmalıdır.
2. **`README.md:11`:** `mergen_ws/` satırında yalnızca `cart_sim` ve `mergen_localization` yazıyor; yeni `mergen_davranis`, `mergen_planlama`, `mergen_kontrol` paketleri eksik.
3. **`carla/README.md:51,98-100`:**
   - Satır 51: `A* rota` diyor; hem eski `rota.py` hem yeni `graf_planlayici.py` **Dijkstra** kullanıyor.
   - Satır 98-100: Köprü artık `rota.py` ve `waypoint_takip.py` kullanmıyor; rota sonu uzatma/kısaltma artık `mergen_planlama` (`uzatma_m:=3.0`) ve `mergen_davranis` üzerinden çalışıyor.
4. **`docs/ogrenme/harita/` (`README.md:80`, `algi-serit-osm.md:9`, `kontrol-pure-pursuit.md:45`, `kontrol-pid.md:58`, `planlama-davranis-agaci.md:80-81`):**
   - "Bu repoda henüz davranış ağacı kodu yok" → `mergen_davranis` (BT v4) eklendi.
   - "CARLA köprüsü PI hız kontrolü / waypoint modu / `rota.py`" → Artık `mergen_planlama/planlayici.py` ve `mergen_kontrol` (`yol_takip.py`, `HizPID`).
5. **`docs/ogrenme/vslam-plan.md:36,108`:** Takip edilen rota topic'i artık `/plan` (`/demetal/rota` köprüden kalktı); `control:=waypoint` yerine `ortak_kontrol` + `davranis_agaci` kullanılıyor.
6. **`carla/ros2_ws/src/demetal_lane/demetal_lane/lane_follow_node.py:3`:** Docstring hâlâ `ROS2 Foxy` diyor (Foxy kalıntısı).

---

# Bölüm 1–2 Bulguları Doğrulama (06.12 Durumu)

| Eski bulgu | 06.12 durumu | Kanıt |
|---|---|---|
| Varsayılan GPS RTK (`gps_test`, `goals_test`, `sensor_model`, URDF 2 cm) | **Açık** | `gps_test.launch.py:91`, `goals_test.launch.py:45`, `sensor_model.py:90` `'0:FIX'`; `golf.urdf.xacro:526` `0.02` |
| `gps_ofset_kalibrasyon.py:32-39` `ref_lat/lon` yoksa `(0,0)` sessiz | **Açık** | `gps_ofset_kalibrasyon.py:32-39` hâlâ `0.0` varsayılanlı |
| `carla_lokalizasyon.launch.py` belgede `gnss_sigma:=0`, `baslangic_bekleme_s` `8` | **Açık** | `carla_lokalizasyon.launch.py:7,47,51`; `mergen_ws/README.md:241` |
| `feature_count.py:24` yanlış topic; `gps_heading.py:84-90` küresel; `err_analyze.py:106,140` KeyError; `goal_eval.py:66-69` Point dışı; `traj_align` kısa koşu çökmesi; Ctrl-C traceback | **Açık** | İlgili satırlarda değişmedi (`gps_heading.py:183`, `goal_eval.py:194` `KeyboardInterrupt` yakalamıyor) |
| Ölü kod: `ackermann_field/model.sdf`, `gps_fit.py`, `results_dir/yaw_of` tekrarı, boş `cart_sim/__init__.py`, URDF satır 10 | **Açık** | Dosyalar ve `golf.urdf.xacro:10` duruyor |
| `osm_serit.py` dingil `2.10` × `1.85` + `merkez_oran` ezilmesi | **Açık** (onay bekliyor) | `osm_serit.py:222,235,705` |
| `carla_bridge` `zaman_msg` `sim_saati:=false` sonsuz özyineleme | **Düzeltildi** | `carla_bridge.py:510-512` `get_clock().now().to_msg()` |
| `control:=harici` mod değişimi / `carla_bridge.py:393` rota yolu | **Düzeltildi** | Köprü yalnız adaptör; `mod_esleme.py` eski modları `ortak`'a eşler, `rota.py` kullanılmaz |
| Kokpit SIGTERM/SIGKILL araç dünyada kalır | **Düzeltildi** | `carla_bridge.py:863-866` 2. SIGINT'i yoksayar, `252-266` açılışta kalan `hero`'yu siler |
| `lane_follow.launch.py` argüman tipleri (`gnss_sigma:=0` çökmesi) | **Açık** | `lane_follow.launch.py:39-50` tipsiz `LaunchConfiguration` kullanıyor |
| Belge A* vs Dijkstra ve Foxy kalıntıları | **Açık** | `carla/README.md:51` (`A*`), `lane_follow_node.py:3` (`ROS2 Foxy`) |

---

## Öncelikli tek liste

| Öncelik | Bulgu | Dosya:Satır | Etki | Önerilen düzeltme | Büyüklük |
|---|---|---|---|---|---|
| P1 | `osm_serit.py` dingil `2.10` ve `×1.85` kazanç (+ `merkez_oran` ezilmesi) | `carla/ros2_ws/src/demetal_lane/demetal_lane/osm_serit.py:222,235,705` | Şerit açısı ±30°'ye doyuyor, hibritte şerit hep reddediliyor, tek başına ilk 4 m'de bariyere giriyor | Gerçek dingili (`1.50` veya ölçü) al, `×1.85`'i kaldır; `merkez_oran`'ı `maskeci`'den oku | S |
| P1 | `tools/carla/lok_kosu.sh` eski `control:=waypoint rota:=...` kullanıyor | `tools/carla/lok_kosu.sh:15-16` | Araç start'ta hiç hareket etmez, datum kurulmaz, toplu lokalizasyon testi bozulur | `control:=ortak` ile `ortak_kontrol.launch.py` + `davranis_agaci.launch.py` başlat | M |
| P1 | `YolcuBekle` sonrası `SON_BEKLEME_BITIS_S` yüzünden `dur` levhası 8 s yoksayılır | `mergen_ws/src/mergen_davranis/src/dugumler/kosullar.cpp:289-295`, `eylemler.cpp:138` | Yolcu durağı sonrası `dur` levhasını görmezden gelme (`-50 p`) | `DurLevhasi` ve `YolcuBekle` için ayrı zaman anahtarı (`SON_DUR_LEVHA_BITIS_S`) kullan | S |
| P1 | `DurLevhasiKurali` `TamDurBekle` olmadan sayar ve tek karede iptal olur | `mergen_ws/src/mergen_davranis/agaclar/yarisma.xml:106-112` | Araç tam durmadan 3 s sayacı başlar; algı 1 tick düşerse duruş iptal olur | `Dur` → `TamDurBekle` ekle, bekleme süresince levha kilidini kara tahtada tut | M |
| P1 | Kokpit CARLA klavye modunda pencere odağı gidince fren yapmıyor | `kokpit/kokpit.py:821-830` | Kullanıcı Alt-Tab yapınca araç durmak yerine serbest süzülür | `activeWindow() is None` iken `fren = 1.0` gönder (Gazebo kolu gibi) | S |
| P1 | Varsayılan GPS hâlâ RTK (`0:FIX`, URDF `0.02` m) | `mergen_ws/src/mergen_localization/launch/gps_test.launch.py:91`, `goals_test.launch.py:45`, `scripts/sensor_model.py:90`, `cart_sim/urdf/golf.urdf.xacro:526` | RTK'sız araçta gerçekçi olmayan ~3 cm sonuç üretip yanıltır | Test launch/model varsayılanlarını `0:NORTK` (veya açık uyarı) yap | S |
| P1 | `lane_follow.launch.py` tipsiz argümanlar (`gnss_sigma:=0` düğümü öldürür) | `carla/ros2_ws/src/demetal_lane/launch/lane_follow.launch.py:39-50` | `gnss_sigma:=0` yazılınca `carla_bridge` tip hatasıyla çöker | `ParameterValue(..., value_type=float/bool/int)` ekle | S |
| P1 | `gps_ofset_kalibrasyon.py` `ref_lat/lon` verilmezse `(0,0)`'a göre düzeltir | `mergen_ws/src/mergen_localization/scripts/gps_ofset_kalibrasyon.py:32-39` | Ekvator/meridyene (~5000 km) dev ofset basar | `ref_topic` yoksa ve `(ref_lat, ref_lon) == (0,0)` ise hata ile çık | S |
| P2 | Kokpitte ağaç çökünce `kontrol` açık ve mod `Rota` kalıyor; `gz_mod` erken değişiyor | `kokpit/kokpit.py:446,455-466,860-861` | Arayüz durumu ile çalışan süreçler ayrışır | `davranis` `hata` olursa `kontrol`'ü durdur; `gz_mod`'u `m.ac()` başarılıysa güncelle | S |
| P2 | `KonumSayfasi.tazele()` CARLA'da kilitsiz okuma | `kokpit/sayfalar.py:1877-1881` | Çok nadir arayüz-ROS veri yarışı | `with v.lock:` bloğu içine al | S |
| P2 | `carla_lokalizasyon.launch.py` + `mergen_ws/README.md` eskimiş CARLA komutları | `carla_lokalizasyon.launch.py:4,7,47,51`, `mergen_ws/README.md:241`, `README.md:11` | `waypoint`/`rota`/`gnss_sigma:=0`/`baslangic_bekleme_s:=8` ile çalışmaz | Ortak mimari (`ortak_kontrol` + `davranis_agaci`), `0.0` ve `>=12` ile güncelle | S |
| P2 | `mergen_davranis` ve `docs/` eski köprü/A*/Foxy anlatımları | `mergen_davranis/README.md:4,124,208`, `carla/README.md:51,98-100`, `docs/ogrenme/harita/*.md`, `vslam-plan.md:36,108` | Yeni ekip üyesini kaldırılmış `rota.py`/`waypoint_takip`/köprü akışına yönlendirir | Ortak modül mimarisi, Dijkstra ve BT v4 durumuna göre güncelle | M |
| P2 | `err_analyze.py`, `goal_eval.py`, `traj_align.py`, `gps_heading.py`, `feature_count.py`, `vo_karsilastir.py` uç durum hataları | `err_analyze.py:106,140`, `goal_eval.py:66-69`, `traj_align.py:33-35`, `gps_heading.py:84-90`, `feature_count.py:24`, `vo_karsilastir.py:29-30,44` | GPS yokken KeyError, Polygon'da crash, kısa koşuda SVD crash, ~0.1° yön hatası, boş topic'te çökme | Guard/filtre ekle, `geo_utils` WGS84 kullan, `feature_count` topic'ini düzelt | M |
| P2 | `tools/carla/lok_*.sh` sabit ev yolu; `run_*.sh` `SIGTERM` / RTK; `evo_summary.py` argüman | `tools/carla/lok_kosu.sh:7`, `lok_toplu.sh:6`, `run_gps_test.sh:13`, `evo_summary.py:24` | Başka makinede çalışmaz; timeout temiz kapanmaz | Dinamik repo kökü, `--foreground -s INT`, `"$@"` ekle | S |
| P3 | Kullanılmayan değişken/importlar (`pyflakes`) ve ölü kod (`wp`, `topoloji`, `gps_fit.py`, vb.) | `kokpit/ekranlar.py:161,450-453`, `kokpit.py:42`, `sayfalar.py:7`, `ros_veri.py:101,202,339`, `mutlak_kayit.py:6`, `carla_graf_aktar.py:171`, `rota.py`, `waypoint_takip.py`, `ackermann_field/model.sdf`, `gps_fit.py`, `cart_sim/__init__.py` | Bakım gürültüsü, kafa karışıklığı | Kullanılmayan import/ölü yolları temizle, `results_dir`/`yaw_of` tek yardımcıya indir | M |
| P3 | Küçük temizlik: `Ctrl-C` traceback'leri, `lane_follow_node.py:3` Foxy yorumu, URDF satır 10, `evo_report.sh` global ayar, `moduller.py:212` `open` | `gps_heading.py:183`, `goal_eval.py:194`, `lane_follow_node.py:3`, `golf.urdf.xacro:10`, `evo_report.sh:14`, `kokpit/moduller.py:212` | Kapanışta traceback, yanıltıcı yorum, global `~/.evo` değişimi | `KeyboardInterrupt` yakala, yorumları güncelle, `with open` kullan | S |
