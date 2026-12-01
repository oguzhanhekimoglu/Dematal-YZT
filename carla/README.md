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
- **ROS köprüsü (`ros2_ws`, Foxy) henüz Humble'a uyarlanmadı.**

## İlk görsel test
`betikler/carla_kare.py`: aracı start'a (-0.31, 1.24, yaw 139) koyar, 1280x720 / FOV 100 kamera, tek kare + nokta sayımı.
Sonuç (`gorseller/start_noktalar.png`): **ORB 2000 (sınır), GFTT 375**. Karşılaştırma: Gazebo düz dünya 0, senaryo2 922 / 202.
Noktalar ufuk şeridinde ve tekrar eden bariyerlerde; asfalt ve gökyüzü boş.
