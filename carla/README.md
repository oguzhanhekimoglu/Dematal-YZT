# CARLA: Bilişim Vadisi (Gebze) parkuru

Takım arkadaşının hazırladığı CARLA 0.9.15 simülasyonu (01.12.2026'da alındı, paket sürümü v1, 30.11.2026).
Parkur: TEKNOFEST yarışma alanı, Bilişim Vadisi / Gebze ("Gebze v3" haritası).

## Bu klasörde ne var, ne yok
| Dosya | Ne |
|---|---|
| `paket_README.md` | Paketin kendi README'si (panel, ROS köprüsü, kontrol modları, Bee1 sensörleri) |
| `KURULUM_NOTLARI.md` | Sistem gereksinimleri, sıfırdan kurulum, bilinen hatalar |
| `demetal_sim_kurulum_v1.tar.gz.md5` | Arşivin doğrulama özeti |

**Kurulum arşivi repoda YOK** (106,7 MB, GitHub sınırı 100 MB):
`~/Desktop/Dematal-YZT-arsiv/carla/demetal_sim_kurulum_v1.tar.gz` (yedeklenmiyor; asıl kopya arkadaşta).
Doğrulama: `cd ~/Desktop/Dematal-YZT-arsiv/carla && md5sum -c *.md5`

## ⚠️ Uyumluluk
Paket **Ubuntu 20.04 + ROS 2 Foxy + Python 3.8** için yazılmış. Bu bilgisayar **22.04 + Humble + Python 3.10**.
- CARLA 0.9.15 sunucusu 22.04'te çalışır; Python API 3.7–3.10 destekliyor.
- `ros2_ws` paketleri (Foxy) Humble'da yeniden derlenmeli, küçük uyarlamalar gerekebilir. Denenmedi.
- Disk: CARLA ~20 GB + torch ~2,5 GB.

## Lokalizasyon / VSLAM için neden önemli
- Görüntü Gazebo'dan çok daha gerçekçi (Unreal Engine) → Visual SLAM için köşe noktası bol. Gazebo'nun düz dünyasında ORB 0 nokta bulmuştu.
- Gerçek parkurun kopyası: GEOJSON görev noktaları (`carla_ek/python/gebze_sim_araclar/gebze_gorev_gorevnoktalari.geojson`),
  haritanın GPS datumu (40.7903314, 29.50896659), bizim araç modeli `vehicle.demetal.robotaksi`.
- İçinde waypoint takibi var: A* rota + **Pure Pursuit** (Ld = 3 + 0,8·v), virajda hız sınırı.
- Bee1 aracı gerçek sensör topic adlarıyla geliyor (ZED2 640x360 15 Hz, Xsens IMU/GNSS). Bee1 hazır araç; bizim araç değil.

## Kurulum (bu PC, 01.12.2026) ✅
- Paket açık hali: `~/demetal_carla/demetal_sim_kurulum_v1/` (repo dışı). CARLA: `~/carla` (20 GB, yedekler `~/carla/.demetal_yedek`).
- Kurulum: `bash kur.sh --pip-atla --derleme-atla` → CARLA + Gebze + araçlar kuruldu, sonda beklenen "ROS2 Foxy yok" hatasıyla durur.
- **Python: sanal ortam `~/.venvs/carla`** (`--system-site-packages`; içinde `carla==0.9.15`, pygame, networkx). Sistem numpy 1.21.5 / opencv 4.5.4 / rclpy aynen kullanılır.
  Paketin `pip.txt`'si `--user` kurulursa numpy/opencv'i ezer, **ROS 2 Humble'ı bozabilir**: kullanma.
- Sunucu: `cd ~/demetal_carla/demetal_sim_kurulum_v1 && ~/.venvs/carla/bin/python sim/sim_baslat.py [--ekransiz] [--kalite Orta]`, kapatma `--durdur`.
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
carla/calistir_humble.sh control:=waypoint lane:=false rota:=ucuncutur
```

**Değişiklikler** (kodda `[Demetal-YZT ...]` notuyla işaretli):
| Dosya | Ne | Neden |
|---|---|---|
| `carla_bridge.py` `_dingil_mesafesi` | teker konumları aracın kendi çerçevesine çevriliyor | Dünya x farkı alınıyordu: yalnız yaw=0'da doğru. Start yaw 139'da 1,50 m yerine 1,13 m çıkıyordu → Pure Pursuit az direksiyon kırıyor, araç ilk keskin virajda (birincitur i=58) takılıyordu. Düzeltince geçiyor. |
| `carla_bridge.py`, `lane_follow_node.py` `main` | `if rclpy.ok(): rclpy.shutdown()` | **Foxy→Humble farkı:** Humble'da Ctrl-C gelince rclpy bağlamı kendisi kapatır; ikinci shutdown `rcl_shutdown already called` hatası verir. |
| `calistir_humble.sh` (yeni) | Humble + `~/.venvs/carla` PYTHONPATH + `LC_NUMERIC=C` | Foxy'li `calistir.sh`'nin karşılığı |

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
- Sunucu bir kez `VK_ERROR_DEVICE_LOST` ile çöktü (Vulkan, NVIDIA 580, pencereli Orta kalite). Ekransız Düşük'te tekrar etmedi.
