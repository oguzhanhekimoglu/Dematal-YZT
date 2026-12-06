# CARLA: Bilişim Vadisi (Gebze) parkuru

Takım arkadaşının hazırladığı CARLA 0.9.15 simülasyonu (01.12.2026'da alındı, paket sürümü v1, 30.11.2026).
Parkur: TEKNOFEST yarışma alanı, Bilişim Vadisi / Gebze ("Gebze v3" haritası).

## Bu klasörde ne var, ne yok
| Dosya | Ne |
|---|---|
| `demetal_sim_kurulum_v1.tar.gz.md5` | Arşivin doğrulama özeti |
| `../kokpit.sh`, `../kokpit/` | **Kokpit** (repo köküne taşındı; CARLA + Gazebo tek arayüzü) — bkz. [`kokpit/README.md`](../kokpit/README.md) |
| `calistir.sh` | ROS köprüsü başlatıcı (Humble). Kokpit bunu çağırır; elle de çalışır |
| `sim/` | Sunucu başlat/durdur (`sim_baslat.py`), `ayarlar.json` |
| `ros2_ws/src/demetal_lane` | Köprü adaptörü (`dur`/`klavye`/`kumanda`/`ortak`), şerit algılama (`/serit/durum`) (Humble uyarlaması) |
| `senaryolar/` | Senaryolar (`*.json`, arkadaşın paneliyle aynı biçim) |
| `betikler/` | Bizim ROS'suz deneme betikleri (`carla_kare.py`, `otonom_surus.py`) |
| `veri/` | Loglar, kayıtlar (git'e girmez) |

**Kurulum arşivi repoda YOK** (106,7 MB, GitHub sınırı 100 MB):
`~/Desktop/Dematal-YZT-arsiv/carla/demetal_sim_kurulum_v1.tar.gz` (yedeklenmiyor; asıl kopya arkadaşta).
Doğrulama: `cd ~/Desktop/Dematal-YZT-arsiv/carla && md5sum -c *.md5`

**Temizlik (06.12.2026):** arkadaşın paneli (`panel.sh`, `panel/panel.py`) kaldırıldı; kokpitin kullandığı dosyaları
(`harita.py`, `carla_baglanti.py`, `ortak.py`, `gorseller/`, `onbellek/`) `kokpit/`'e taşındı (daha sonra repo köküne: [`../kokpit/`](../kokpit/)). Eski panel gerekirse git
geçmişinde (`b355168`). Arkadaşın Foxy dönemi belgeleri (`paket_README.md`, `KURULUM_NOTLARI.md`) arşivde:
`~/Desktop/Dematal-YZT-arsiv/carla/foxy_belgeleri/`. Bu klasörde güncel olan belge **bu README**.

## Kokpit
Kokpit artık hem CARLA hem Gazebo için repo kökünde: `./kokpit.sh` ve [`kokpit/`](../kokpit/).
Ayrıntılar için [`kokpit/README.md`](../kokpit/README.md).

## Kokpitsiz (elle) başlatma
- `carla/sim/sim_baslat.py [--ekransiz] [--kalite Orta]` (çalıştırmak için `~/.venvs/carla/bin/python`), `--durdur`;
- Köprü (yalnız adaptör — `dur`, `klavye`, `kumanda`, `ortak` `/arac/komut` modları; `lane:=false` varsayılan):
  `carla/calistir.sh [control:=ortak lane:=false]`
- **Önemli:** `carla/calistir.sh` ile köprü açıldığında planlama (`mergen_planlama`) ve kontrol (`mergen_kontrol`) **otomatik açılmaz** (ayrı modüllerdir). Rota / hibrit / şerit sürüşü için ayrıca:
  - Lokalizasyon (rota için): `ros2 launch mergen_localization carla_lokalizasyon.launch.py gps:=true gps_kalibrasyon:=true`
  - Planlama + kontrol: `ros2 launch mergen_kontrol ortak_kontrol.launch.py sim:=carla`
  - İstenirse şerit algılama (`/serit/durum`): `ros2 run demetal_lane lane_follow --ros-args -p detector:=osm`
- Eski mod adları (`waypoint`, `hibrit`, `serit`, `otonom`, `harici`) köprüye gönderilirse geriye uyumluluk için `ortak` moduna eşlenir ve bir kez uyarı loglanır. Köprüde `mergen_kontrol.hiz_pid` import edilemezse `ortak` modu açık hata ile reddedilir.

## ⚠️ Uyumluluk
Paket **Ubuntu 20.04 + ROS 2 Foxy + Python 3.8** için yazılmış. Bu bilgisayar **22.04 + Humble + Python 3.10**.
- CARLA 0.9.15 sunucusu 22.04'te çalışır; Python API 3.7–3.10 destekliyor.
- `demetal_lane` + panel Humble'a uyarlandı (aşağıda). LiDAR/CAN paketleri uyarlanmadı.
- Disk: CARLA ~20 GB + torch ~2,5 GB (torch yalnız `detector:=yolo` için; kurulmadı).

## Lokalizasyon / VSLAM için neden önemli
- Görüntü Gazebo'dan çok daha gerçekçi (Unreal Engine) → Visual SLAM için köşe noktası bol. Gazebo'nun düz dünyasında ORB 0 nokta bulmuştu.
- Gerçek parkurun kopyası: GEOJSON görev noktaları (`carla_ek/python/gebze_sim_araclar/gebze_gorev_gorevnoktalari.geojson`),
  haritanın GPS datumu (40.7903314, 29.50896659), bizim araç modeli `vehicle.demetal.robotaksi`.
- Ortak planlama/kontrol (`mergen_planlama` + `mergen_kontrol`): `gebze_yol_grafi.json` üzerinde Dijkstra rota + **Pure Pursuit** (`Ld = 3 + 0,8·v`), viraj/karar hız sınırı.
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
carla/calistir.sh control:=ortak lane:=false   # yalniz kopru adaptoru (planlama/kontrol ayri baslatilir)
```

**Değişiklikler** (kodda `[Demetal-YZT ...]` notuyla işaretli):
| Dosya | Ne | Neden |
|---|---|---|
| `carla_bridge.py` `_dingil_mesafesi` | teker konumları aracın kendi çerçevesine çevriliyor | Dünya x farkı alınıyordu: yalnız yaw=0'da doğru. Start yaw 139'da 1,50 m yerine 1,13 m çıkıyordu → Pure Pursuit az direksiyon kırıyor, araç ilk keskin virajda (birincitur i=58) takılıyordu. Düzeltince geçiyor. |
| `carla_bridge.py`, `lane_follow_node.py` `main` | `if rclpy.ok(): rclpy.shutdown()` | **Foxy→Humble farkı:** Humble'da Ctrl-C gelince rclpy bağlamı kendisi kapatır; ikinci shutdown `rcl_shutdown already called` hatası verir. |
| `calistir.sh` (yeniden yazıldı) | Humble + `~/.venvs/carla` PYTHONPATH + `LC_NUMERIC=C`; `engel`/`can` uyarı verir | Foxy'li orijinal `/opt/ros/foxy` + `env -i` kullanıyordu |
| `panel.sh` (06.12'de kaldırıldı: kokpit carla yolunu kendisi ekler, Vulkan ayarını `sim_baslat.py` yapar) | PYTHONPATH (carla) + Vulkan yalnız NVIDIA | panel ve açtığı her süreç carla'yı bulsun |
| `sim/sim_baslat.py` | sunucuya `VK_ICD_FILENAMES=nvidia_icd.json` | Hibrit grafikli laptopta (prime on-demand) pencereli sunucu `VK_ERROR_DEVICE_LOST` ile 2 kez çöktü (ekransızda hiç). Düzeltmeden sonra çökme görülmedi (gözlem kısa) |

Bunun dışında kod Humble'da **değişiklik olmadan** çalıştı (saf Python, aynı rclpy API'si).

**Rotalar** (planlayıcı, sürüşsüz kontrol):
| Rota | Uzunluk | Boşluk (harita kopukluğu) | Sonuç |
|---|---|---|---|
| birincitur | 335 m | 2 tane: 160. noktada 9,6 m, 195.'de 11,2 m | ❌ i=159'da bariyer. Hem köprü hem `betikler/otonom_surus.py` aynı yerde → **rota sorunu** |
| ikincitur | 43 m | yok | kısa |
| **ucuncutur** | 150 m | yok | ✅ köprüyle baştan sona, park girişinde durdu; yanal hata ort 0,20 m, max 1,01 m (viraj kesme). Varsayılan rota |
| **ornek_sartname_bicimi** | 150 m | yok | `ucuncutur` konumlarının şartname GEOJSON biçimindeki (`name`/`description`/`nokta_id` + `coordinates`) karşılığı |

### Şartname GEOJSON biçimi ve ön uç bitişi (`on_uc_ofset_m`)
- **Koordinat kaynağı (`mergen_planlama`, `kokpit/ortak.py`):** 06.12 tam rota testinde `ucuncutur.geojson` içindeki `local_x`/`local_y` (UTM 35 gridinden) ile `coordinates` `[boylam, enlem]` arasında 0,8–1,8 m tutarsızlık ölçüldü (`gorev_1` 1,78 m, `gorev_2` 1,14 m, `park_giris` 0,83 m). Köprü artık `rota.py` ve `waypoint_takip.py` kullanmaz; planlamayı `mergen_planlama/planlayici.py` (şartnameye uygun olarak her zaman `coordinates` üzerinden, `uzatma_m:=3.0`) ve yürütmeyi `mergen_kontrol` + `mergen_davranis` yapar.
- **Çevrimdışı doğrulama (`rota.py --dene`, CARLA/ROS olmadan):** `python3 carla/ros2_ws/src/demetal_lane/demetal_lane/rota.py --dene carla/ros2_ws/src/demetal_lane/rotalar/ucuncutur.geojson` (`local_x` fark uyarıları beklenir) ve `ornek_sartname_bicimi.geojson` (`ucuncutur` `coordinates` ile fark 0,0 m). `rota.py` yalnızca bu `--dene` aracı için tutulur.
- **Ön uç ölçüsü ve bitişi (`on_uc_ofset_m := auto`):** Köprü (`carla_bridge.py`) aracın sınır kutusu ve arka aksından `on_uc = bb.location.x + bb.extent.x - base.x` değerini hesaplayıp `/demetal/arac_olculeri` (`transient_local` JSON) olarak yayınlar. Durma kararı köprüde değil `mergen_davranis` (`on_uc_ofset_m:="auto"`, yoksa `2.10 m` uyarısı) tarafındadır; `mergen_planlama` planı son hedefin `uzatma_m:=3.0 m` ötesine uzatır.

### Şerit takibi Pure Pursuit düzeltmesi (`osm_serit.py`, `lane_follow_node.py`)
- **Sorun (06.12 CARLA):** *Rota + Şerit* (hibrit) modunda `/serit/durum` sürekli `±30°` (`±0.5236 rad`) sınırına doyuyordu; rota açısı `7–14°` iken `|aci_serit - aci_rota| > 12°` olduğundan `mergen_kontrol` şeridi hiç kullanamıyordu.
- **Kök neden:** `osm_serit.py` dingil mesafesini sabit `2.10 m` alıyor (CARLA `1.50 m`, KTR `1.15 m`), açıyı ayrıca `×1.85` ile büyütüyor (`~2.6×` fazla) ve kamera zemin izdüşümündeki `x_bakis`'i arka aksa taşımadan Pure Pursuit'e veriyordu (`x_arka = x_bakis + kamera_arka_aks_m`, CARLA ön kamera için `≈ 1.70 m`). Ayrıca `lane_follow_node.py` `max_angle=30°` iken CARLA robotaksinin gerçek tam direksiyonu `25.0°` idi.
- **Düzeltme:** `carla_bridge.py` `/demetal/arac_olculeri` JSON'una `max_steer_deg` ve `kamera_arka_aks_m` alanlarını ekler; `lane_follow_node.py` `dingil_m='auto'` (yoksa `1.50 m` + uyarı), `kamera_arka_aks_m='auto'` (yoksa `1.70 m`), `max_angle='auto'` (yoksa `25.0°`) ve `aci_kazanc=1.0` (eski `1.85` için parametre) değerlerini `osm_serit.SeritTakipci3D`'ye geçirir; saf Pure Pursuit fonksiyonları `test/test_osm_pure_pursuit.py` ile doğrulanır.

**Test tuzakları (yaşandı):**
- Köprü çalışırken CARLA'ya ikinci istemci bağlama (sunucu donabilir; `get_actors()` da senkron modda eski sahneyi verir). Durumu ROS'tan oku (`/kontrol/durum`, `/demetal/surus_durum`, `/demetal/odom`).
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
