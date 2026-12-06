# CARLA: Bilişim Vadisi (Gebze) parkuru

Takım arkadaşının hazırladığı CARLA 0.9.15 simülasyonu (01.12.2026'da alındı, paket sürümü v1, 30.11.2026).
Parkur: TEKNOFEST yarışma alanı, Bilişim Vadisi / Gebze ("Gebze v3" haritası).

## Bu klasörde ne var, ne yok
| Dosya | Ne |
|---|---|
| `paket_README.md` | Paketin kendi README'si (panel, ROS köprüsü, kontrol modları, Bee1 sensörleri) |
| `KURULUM_NOTLARI.md` | Sistem gereksinimleri, sıfırdan kurulum, bilinen hatalar |
| `demetal_sim_kurulum_v1.tar.gz.md5` | Arşivin doğrulama özeti |
| **`kokpit.sh`, `kokpit/`** | **Bizim kokpit (06.12.2026, sürüm 2: aydınlık, sayfalı, arkadaşın panelinin tüm özellikleri + Rota + Şerit) — günlük kullanım buradan.** Aşağıda "Kokpit" |
| `panel.sh`, `panel/` | Arkadaşın kontrol paneli (Humble uyarlaması). Senaryo/engel düzenleyici için hâlâ işe yarar |
| `calistir.sh` | ROS köprüsü başlatıcı (Humble). Panel bunu çağırır |
| `sim/` | Sunucu başlat/durdur (`sim_baslat.py`), `ayarlar.json` |
| `ros2_ws/src/demetal_lane` | Köprü, waypoint (Pure Pursuit), şerit takibi (Humble uyarlaması) |
| `senaryolar/` | Panel senaryoları (`*.json`) |
| `betikler/` | Bizim ROS'suz deneme betikleri (`carla_kare.py`, `otonom_surus.py`) |
| `veri/` | Loglar, kayıtlar (git'e girmez) |

**Kurulum arşivi repoda YOK** (106,7 MB, GitHub sınırı 100 MB):
`~/Desktop/Dematal-YZT-arsiv/carla/demetal_sim_kurulum_v1.tar.gz` (yedeklenmiyor; asıl kopya arkadaşta).
Doğrulama: `cd ~/Desktop/Dematal-YZT-arsiv/carla && md5sum -c *.md5`

## Kokpit (06.12.2026, sürüm 2)
```bash
carla/kokpit.sh
```
Aydınlık tema, solda sayfalar. Arkadaşın panelindeki her özellik burada (eşleme tablosu aşağıda); hiç bilmeyen biri
"Başlarken → Hepsini sırayla aç → Sürüş → Rota + Şerit" ile aracı yürütebilir. Her öğenin yanında **i** düğmesi
ne olduğunu anlatır; **Yardım** sayfası kullanım, sözlük ve sorun çözme.

| Sayfa | İçerik |
|---|---|
| **Başlarken** | 1 Simülatör (hava, grafik kalitesi, ekransız, gelişmiş: adres/port) · 2 Araç (Demetal / Bee1 görselli seçim, başlangıç, sensör takımı, RViz'i de aç) · 3 Sür. **Hepsini sırayla aç**: simülatör → senaryoyu uygula (engeller, hava) → araç. Sağda "Ne çalışıyor?" |
| **Sürüş** | Kim sürüyor: **Dur · Klavye · Oyun kumandası · Rota takibi · Şerit takibi · Rota + Şerit · Harici** (araç giderken değişir). Rota, **hedef hız** ve **şerit payı** canlı. Şerit algılama (osm / yolo / cv, kendi penceresi). Canlı şerit: hız, direksiyonu kim belirliyor, açı, şerit güveni, rota kalan/sapma. Ön kamera + kuşbakışı (yollar, rota, gerçek, VSLAM, EKF) |
| **Konum ve VSLAM** | RTAB-Map (yeni harita / kayıtlı haritada konum bul), RTAB-Map penceresi, EKF, anlık hata (VSLAM, EKF), VSLAM kamerası + kuşbakışı |
| **Senaryo** | Arkadaşın harita düzenleyicisi: başlangıç noktası (şeride oturur), engeller (tür listesi + arama, şerit yönüne çevir, sürükle, Q/E döndür, sil), ad/açıklama, Yeni/Aç/Kaydet/Farklı kaydet, kayıtlılar, simülatöre uygula / engelleri kaldır, canlı araç. Dosyalar `carla/senaryolar/*.json` (iki panel ortak) |
| **Kayıtlar** | rosbag (sensör, arşive) + **CARLA kaydedici** (başlat/durdur, liste, oynat), klasörü aç |
| **Sistem** | Bütün parçalar + her birinin günlüğü, **gömülü RViz**, Bee1 ekleri (LiDAR engel, CAN: Humble'a uyarlanmadı, açılamaz ve nedenini söyler), kokpit günlüğü |

Ekranlar (ön kamera, VSLAM, kuşbakışı) **⧉ Ayrı pencere** ile ikinci monitöre alınır, kapatınca geri gelir.
Ayarlar `~/.config/demetal_kokpit.json`'da kalır (son senaryo dahil).

**Sürüş modları ve köprü.** Hepsi köprü yeniden başlamadan değişir (`/demetal/surus_modu_istek`):
- `waypoint` (Rota takibi): Pure Pursuit, konum simülatörden hatasız; kamera kullanmaz.
- `serit` (Şerit takibi): osm şerit algoritmasının açısı; sim kilit adım (her kare şerit düğümünü bekler).
- `hibrit` (**Rota + Şerit**, yeni): `açı = w·şerit + (1−w)·rota`, hız rotadan. Şerit komutu eskiyse, osm güveni
  `serit_guven_esik` (0,4) altındaysa ya da iki öneri `hibrit_max_fark_deg`'den (12°) fazla ayrışırsa (kavşak, yanlış
  şerit) `w = 0`. Şerit düğümü güvenini `/demetal/serit/guven`'e yayınlıyor. Test (ucuncutur, 40 s): zamanın %63'ünde
  şerit katkıda, gerisinde yalnız rota; araç rotada kaldı.
- `kumanda`: artık çalışırken de seçilebilir; joystick yoksa köprü "Dur"da kalır ve hatayı kokpite yazar.
- `harici`: köprü `apply_control` basmaz.
- Canlı ayar `/demetal/surus_ayar` (JSON: `hedef_hiz` m/s, `serit_agirlik` 0–1). Durum `/demetal/surus_durum` (JSON, 5 Hz).

**Arkadaşın paneli → kokpit eşlemesi:** Sunucu/port/kalite/ekransız → Başlarken 1 · Sim başlat/durdur → anahtar ·
Bağlan → otomatik (simülatör hazır olunca, köprüden önce) · Hepsini aç/kapat → Başlarken / üst şerit · Araç seçimi →
Başlarken 2 · Hedef hız → Sürüş (canlı) · Şerit takibi + Dedektör + Pencere → Sürüş "Şerit algılama" · Kontrol
(kumanda/otonom/waypoint/harici) → Sürüş modları · RViz kutucuğu + RViz sekmesi → Başlarken 2 Gelişmiş + Sistem ·
Rota → Sürüş · Kumanda durum yazısı → Sürüş "Oyun kumandası" kartı · LiDAR/CAN → Sistem (uyarlanmadı) · Senaryo +
Engeller + Harita → Senaryo · Kaydı başlat → Kayıtlar · Günlük → Sistem.

**Kokpit yazılırken öğrenilenler (06.12.2026):**
1. **CARLA portuna "açık mı?" diye TCP ile bağlanma.** Kokpit ilk sürümde saniyede onlarca boş bağlantı açıp kapatıyordu; CARLA 1 s içinde segfault verdi. Port durumu artık `/proc/net/tcp`'den (= `ss -ltn`) okunuyor.
2. **Port açık ≠ CARLA hazır.** `sim_baslat.py` haritayı yükleyip havayı ayarlarken köprü bağlanınca CARLA yine çöktü. Kokpit, `sim_baslat.py` "hazır" deyip çıkana kadar bekliyor.
3. ROS parametre tipi: `gnss_sigma:=0` tamsayı sayılır, köprü ondalık bekler → `0.0` yaz.
4. **Köprü bağlantısı:** köprü senkron moddayken yeni istemci sunucuyu kilitler. Kokpit CARLA bağlantısını (senaryo, hava, kayıt) köprüden **önce** kurar ve tutar.
5. **Çift Ctrl-C aracı dünyada bırakıyordu.** Ctrl-C (terminal ya da kokpit) tüm süreç grubuna gider, `ros2 launch` köprüye bir tane daha iletir; ikinci sinyal köprünün `destroy()`'unu yarıda kesiyordu (`KeyboardInterrupt` günlükte). Kalan araç, başlangıcın 4 m önünde takılıysa yeni araç ona çarpıp kalkamıyordu. Düzeltme: köprü temizlikte SIGINT'i yok sayar, açılışta kalan aracı silip doğrular.
6. **osm şerit takibi bu başlangıç noktasından güvenilmez:** ilk 2 s'de direksiyonu +25° sonra −25° kırıyor; denemelerin yaklaşık yarısında ilk 4 m'de bariyere girdi (hız 0, açı −30°). Rota ve Rota + Şerit her denemede gitti. Kokpit, otonom modda araç 4 s ilerleyemezse uyarı verir.

## Hızlı başlangıç (eski panel)
```bash
carla/panel.sh          # panel: Sim başlat -> Kontrol seç -> "ROS köprüsünü aç"
```
- **Şerit takibi:** Kontrol = "Otonom (şerit takibi sürer)", Şerit takibi + Pencere işaretli → "Lane Follow" penceresi.
- **Waypoint:** Kontrol = "Waypoint (yalnız rota takibi)", Rota = **ucuncutur** (birincitur haritadaki kopuklukta takılır).
- "Beemobs kumandası" fiziksel joystick ister. Bee1'in LiDAR/CAN kutucukları bizde çalışmaz (uyarlanmadı).
- Elle: `carla/sim/sim_baslat.py [--ekransiz] [--kalite Orta]` (çalıştırmak için `~/.venvs/carla/bin/python`), `--durdur`;
  köprü `carla/calistir.sh [control:=waypoint rota:=ucuncutur]`.

## ⚠️ Uyumluluk
Paket **Ubuntu 20.04 + ROS 2 Foxy + Python 3.8** için yazılmış. Bu bilgisayar **22.04 + Humble + Python 3.10**.
- CARLA 0.9.15 sunucusu 22.04'te çalışır; Python API 3.7–3.10 destekliyor.
- `demetal_lane` + panel Humble'a uyarlandı (aşağıda). LiDAR/CAN paketleri uyarlanmadı.
- Disk: CARLA ~20 GB + torch ~2,5 GB (torch yalnız `detector:=yolo` için; kurulmadı).

## Lokalizasyon / VSLAM için neden önemli
- Görüntü Gazebo'dan çok daha gerçekçi (Unreal Engine) → Visual SLAM için köşe noktası bol. Gazebo'nun düz dünyasında ORB 0 nokta bulmuştu.
- Gerçek parkurun kopyası: GEOJSON görev noktaları (`carla_ek/python/gebze_sim_araclar/gebze_gorev_gorevnoktalari.geojson`),
  haritanın GPS datumu (40.7903314, 29.50896659), bizim araç modeli `vehicle.demetal.robotaksi`.
- İçinde waypoint takibi var: A* rota + **Pure Pursuit** (Ld = 3 + 0,8·v), virajda hız sınırı.
- Bee1 aracı gerçek sensör topic adlarıyla geliyor (ZED2 640x360 15 Hz, Xsens IMU/GNSS). Bee1 hazır araç; bizim araç değil.

## Kurulum (bu PC, 01.12.2026) ✅
- Paketin açık orijinali: `~/demetal_carla/demetal_sim_kurulum_v1/` (repo dışı, dokunulmadı; `kaldir.sh` orada). CARLA: `~/carla` (20 GB, yedekler `~/carla/.demetal_yedek`).
- Kurulum: `bash kur.sh --pip-atla --derleme-atla` → CARLA + Gebze + araçlar kuruldu, sonda beklenen "ROS2 Foxy yok" hatasıyla durur.
- **Python: sanal ortam `~/.venvs/carla`** (`--system-site-packages`; içinde `carla==0.9.15`, pygame, networkx). Sistem numpy 1.21.5 / opencv 4.5.4 / rclpy aynen kullanılır.
  Paketin `pip.txt`'si `--user` kurulursa numpy/opencv'i ezer, **ROS 2 Humble'ı bozabilir**: kullanma.
- Sunucu artık repodaki kopyadan: `~/.venvs/carla/bin/python carla/sim/sim_baslat.py`, loglar `carla/veri/loglar/`.
- Test geçti: harita gebze, `vehicle.demetal.robotaksi` + `vehicle.beemobs.bee1` var, geoReference (40.790331, 29.508967), 194 spawn noktası.
- **ROS köprüsü Humble'a uyarlandı** (aşağıda).

## İlk görsel test
`betikler/carla_kare.py`: aracı start'a (-0.31, 1.24, yaw 139) koyar, 1280x720 / FOV 100 kamera, tek kare + nokta sayımı.
Sonuç (`gorseller/start_noktalar.png`): **ORB 2000 (sınır), GFTT 375**. Karşılaştırma: Gazebo düz dünya 0, senaryo2 922 / 202.
Noktalar ufuk şeridinde ve tekrar eden bariyerlerde; asfalt ve gökyüzü boş.

## ROS 2 Humble uyarlaması (01.12.2026)
Arkadaşın `demetal_lane` paketi (köprü + waypoint + şerit takibi) repoya kopyalandı: `carla/ros2_ws/src/demetal_lane`. Orijinal `~/demetal_carla`'da dokunulmadan duruyor.
LiDAR engel zinciri (`gebze_engel`, `talos_*`) ve Bee1 CAN emülatörü alınmadı: bizim araçta LiDAR yok, CAN Bee1'e özel.

```bash
cd carla/ros2_ws && source /opt/ros/humble/setup.bash && colcon build --symlink-install   # bir kez
# sunucu acikken (sim/sim_baslat.py):
carla/calistir.sh control:=waypoint lane:=false rota:=ucuncutur   # ya da panel
```

**Değişiklikler** (kodda `[Demetal-YZT ...]` notuyla işaretli):
| Dosya | Ne | Neden |
|---|---|---|
| `carla_bridge.py` `_dingil_mesafesi` | teker konumları aracın kendi çerçevesine çevriliyor | Dünya x farkı alınıyordu: yalnız yaw=0'da doğru. Start yaw 139'da 1,50 m yerine 1,13 m çıkıyordu → Pure Pursuit az direksiyon kırıyor, araç ilk keskin virajda (birincitur i=58) takılıyordu. Düzeltince geçiyor. |
| `carla_bridge.py`, `lane_follow_node.py` `main` | `if rclpy.ok(): rclpy.shutdown()` | **Foxy→Humble farkı:** Humble'da Ctrl-C gelince rclpy bağlamı kendisi kapatır; ikinci shutdown `rcl_shutdown already called` hatası verir. |
| `calistir.sh` (yeniden yazıldı) | Humble + `~/.venvs/carla` PYTHONPATH + `LC_NUMERIC=C`; `engel`/`can` uyarı verir | Foxy'li orijinal `/opt/ros/foxy` + `env -i` kullanıyordu |
| `panel.sh` | PYTHONPATH (carla) + Vulkan yalnız NVIDIA | panel ve açtığı her süreç carla'yı bulsun |
| `sim/sim_baslat.py` | sunucuya `VK_ICD_FILENAMES=nvidia_icd.json` | Hibrit grafikli laptopta (prime on-demand) pencereli sunucu `VK_ERROR_DEVICE_LOST` ile 2 kez çöktü (ekransızda hiç). Düzeltmeden sonra çökme görülmedi (gözlem kısa) |

Bunun dışında kod Humble'da **değişiklik olmadan** çalıştı (saf Python, aynı rclpy API'si).

**Rotalar** (planlayıcı, sürüşsüz kontrol):
| Rota | Uzunluk | Boşluk (harita kopukluğu) | Sonuç |
|---|---|---|---|
| birincitur | 335 m | 2 tane: 160. noktada 9,6 m, 195.'de 11,2 m | ❌ i=159'da bariyer. Hem köprü hem `betikler/otonom_surus.py` aynı yerde → **rota sorunu** |
| ikincitur | 43 m | yok | kısa |
| **ucuncutur** | 150 m | yok | ✅ köprüyle baştan sona, park girişinde durdu; yanal hata ort 0,20 m, max 1,01 m (viraj kesme) |

**Test tuzakları (yaşandı):**
- Köprü çalışırken CARLA'ya ikinci istemci bağlama (sunucu donabilir; `get_actors()` da senkron modda eski sahneyi verir). Durumu ROS'tan oku (`/demetal/waypoint_durum`, `/demetal/odom`).
- Betikten kapatma: `timeout --foreground -s INT`. Arka planda `&` SIGINT'i yok sayar; `--foreground`'suz timeout çift SIGINT atar (temizlik yarıda kalır).
- `ros2 topic` hiçbir şey göremiyorsa ama düğüm çalışıyorsa: `ros2 daemon stop; ros2 daemon start`.
- `pkill -f <desen>` kendi kabuğunu da öldürür; PID ile kapat.
- Pencereli sunucu `VK_ERROR_DEVICE_LOST` ile 2 kez çöktü → `sim_baslat.py`'de Vulkan yalnız NVIDIA. Tekrar ederse: `prime-select nvidia` (sudo + oturum yeniden) dene. Arkadaşın notu: `t.MaxFPS` bu derlemede etkisiz (~250–340 FPS), GPU tam yükte.

## Panel ve iki sürüş modu (01.12.2026)
Arkadaşın videosu (`~/Desktop/Dematal-YZT-arsiv/carla/arkadas_panel_videosu_20261201.mp4`): panel + CarlaUE4 + RViz (panele gömülü) + "Lane Follow".
Arkadaş **şerit takibi** modunu kullanıyor; o modda harita rotası kullanılmadığı için birincitur kopukluğuna takılmıyor.

| | Waypoint | Şerit takibi (otonom) |
|---|---|---|
| Neye bakar | harita rotası + **konum** | ön kamera → şerit (osm dedektörü) |
| Lokalizasyon | gerekir | gerekmez (yalnız şeride göre sapma, CTE) |
| Gözlenen | ucuncutur tam; birincitur harita kopukluğunda takılır | düzde iyi (CTE ±0,1 m); bir kavşakta şeridi kaybetti ("3D HAFIZA güven 0.10") ve bariyere dayandı |

Gerçek araçta ikisi birlikte: şerit takibi aracı şeritte tutar, lokalizasyon + waypoint "hangi yoldan, nerede dur" kararını verir.
Panel düğmeyle uçtan uca denenmedi (aynı `calistir.sh` argümanları elle denendi; panel açıldı, CARLA'ya bağlandı, harita çizildi).

## YOLO şerit dedektörü (03.12.2026)
`~/.venvs/carla`'ya `ultralytics` kuruldu (torch 2.14 + CUDA 13, RTX 4070'i görüyor; venv 6 GB; numpy 1.24 / opencv 4.11 **yalnız venv'de**, sistem 1.21 / 4.5 aynı). `best.pt` = **segmentasyon**, tek sınıf `lane`.
- **Görme:** start karesinde şerit çizgilerini iyi buluyor (sağ çizgi 0,87, sol kıvrık işaret 0,79, orta kesikli 0,10–0,15). "Gerçek fotoğrafla eğitilmiş model simde kör" beklentisi yanlış çıktı.
- **Sürüş:** `detector:=yolo` ile araç start'tan ~2 m sonra sağa (çadırlara) döndü; toplam 68 m. `osm` aynı koşulda 245 m gitti.
  Tespit iyi ama direksiyon kötü → sorun tespit→karar halkasında. Hipotezler (doğrulanmadı): (1) Talos yöntemi en sol/en sağ çizginin ortasını yol merkezi sayıyor; start'ta en soldaki çizgi yol kenarı değil kıvrık işaret; (2) ilk YOLO karesi (GPU'ya yükleme) birkaç saniye sürüyor, köprü bu arada fren yapıyor (araç uzun süre kıpırdamadı).
- Not: `kareler.py` denemesinde 6 karenin hepsi aynı yerden çekildi (`wp.next` beklenen gibi ilerlemedi); rota boyunca karşılaştırma yapılmadı.
- Kapanışta bir kez `Fatal Python error: PyGILState_Release` (köprü, Ctrl-C sonrası CARLA iş parçacıkları). Zararsız.

## Sunucu kararlılığı
Ekransız sunucu ~40 dk ve birçok köprü bağlan/kopar sonrası **segfault (Signal 11)** ile çöktü (bir köprü kapanırken takılıp −9 ile öldürüldü). Uzun testlerde her koşu için sunucuyu yeniden başlat (`tools/carla/lok_toplu.sh` öyle yapıyor).

## Klavye ile sürüş (manual_control.py) — açık hata (04.12.2026)
`~/carla/PythonAPI/examples/manual_control.py --filter vehicle.demetal.robotaksi --spawn=-0.306,1.242` (venv python, sunucu açıkken).
Pencere açılıyor, ama **dokunulmasa da ~54 s sonra segfault** (çıkış 139; bir kez önce "destroyed actor" hatası). 3/3 tekrarlandı, sebebi bakılmadı.
Ayrıca: waypoint modunda `lane_follow.launch.py` şerit düğümünü bilerek başlatmaz. Şerit penceresi için ayrıca
`ros2 run demetal_lane lane_follow --ros-args -p detector:=osm -p show:=true` (köprü `/line`'ı waypoint'te dinlemez, sürüşe karışmaz).
