# Kurulum notları: sistem gereksinimleri, sıfırdan kurulum, bilinen hatalar

Bu paket 30.11.2026'da şu makinede uçtan uca denendi: **Ubuntu 20.04.6, çekirdek 5.15, RTX 4060 8 GB, NVIDIA 570.133.07,
16 GB RAM, 12 çekirdek, Python 3.8.10, ROS2 Foxy, Xorg oturumu.**
Ayrıca boş bir CARLA klasörüne sıfırdan kurulum ve `kaldir.sh` ile geri alma (dosyalar md5 düzeyinde ilk haline döndü) sınandı.

## 1. Sistem gereksinimleri

| | En az | Önerilen / denenen |
|---|---|---|
| İşletim sistemi | Ubuntu 20.04 (ROS2 Foxy yalnız 20.04'te) | 20.04.6 |
| GPU | NVIDIA, Vulkan destekli, 6 GB | RTX 4060 8 GB (kalite "Yuksek") |
| NVIDIA sürücüsü | ≥ 470 | 570 |
| RAM | 12 GB | 16 GB |
| Disk | ~25 GB boş (CARLA 20 GB + torch 2.5 GB + paket/derleme ~1 GB); indirme sırasında arşiv diske yazılmaz | 30 GB |
| Python | 3.8 (sistem python3; carla 0.9.15 tekerleği 3.7–3.10) | 3.8.10 |
| Ekran | Xorg (RViz'in panele gömülmesi X11 ister) | — |
| İnternet | CARLA 8.4 GB + pip ~3 GB (yalnız ilk kurulumda) | — |
| Kumanda (isteğe bağlı) | evdev joystick (`/dev/input/by-id/*-event-joystick`) | Logitech F310 / Dual Action |

## 2. Sıfırdan kurulum (temiz Ubuntu 20.04)

```bash
# 2.1 NVIDIA sürücüsü (yoksa) — sonra yeniden başlatın
sudo ubuntu-drivers autoinstall
# 2.2 ROS2 Foxy deposu (https://docs.ros.org/en/foxy/Installation/Ubuntu-Install-Debians.html)
sudo apt update && sudo apt install -y curl gnupg lsb-release software-properties-common
sudo add-apt-repository universe
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(lsb_release -cs) main" | sudo tee /etc/apt/sources.list.d/ros2.list
sudo apt update
# 2.3 Paket ve sistem bağımlılıkları
tar -xzf demetal_sim_kurulum_<sürüm>.tar.gz && cd demetal_sim_kurulum_<sürüm>
sudo apt install -y $(grep -vE '^\s*(#|$)' gereksinimler/apt.txt)
# 2.4 Kurulum (sudo KULLANMAYIN) + test
bash kur.sh --test
# 2.5 Çalıştır
./panel.sh
```
`kur.sh` CARLA'yı varsayılan olarak `~/carla`'ya kurar. Başka yere kurarsanız (`bash kur.sh /yol`) `~/carla` bağlantısı açılır,
`sim_baslat.py` ve panel onu kullanır (ya da `export CARLA_ROOT=/yol`). Var olan bir CARLA 0.9.15'e kurulabilir; indirme atlanır.

Kontrol listesi (kurulum sonrası):
- `bash kur.sh --test` → `[test] harita: gebze {'vehicle.demetal.robotaksi': True, 'vehicle.beemobs.bee1': True}` ve `Test geçti.`
- `./panel.sh` → "▶ Hepsini aç" → CARLA penceresi, haritada kırmızı ok (araç), RViz sekmesi.

## 3. Bilinen hatalar ve çözümleri

| Belirti | Neden | Çözüm |
|---|---|---|
| Sunucu açılmıyor; logda `Failed to find /Engine/EngineFonts/Roboto` | `CarlaUE4/Content/Paks/` içine Gebze `*_P.pak` konmuş. Resmi Linux CARLA loose-cooked; pak eklenince pak moduna geçer | Pak'i kaldırın (kur.sh bulursa `.demetal_yedek/Paks_devre_disi/`'ye taşır). Bu paket araçları açık dosya olarak kurar; pak kullanmayın |
| Sunucu hemen kapanıyor, `vkCreateInstance failed` / Vulkan hatası | NVIDIA sürücüsü ya da `libvulkan1` yok, ya da nouveau sürücüsü | `sudo ubuntu-drivers autoinstall`, `sudo apt install libvulkan1`, yeniden başlatın; `nvidia-smi` çalışmalı |
| Sunucu açılıyor ama çok yavaş / GPU belleği doluyor | 6 GB altı VRAM | Panelde/`sim_baslat.py --kalite Dusuk` ya da `Orta`; "Ekransız" seçeneği |
| `kur.sh`: "VehicleFactory ne resmi 0.9.15 ne bu yama" | CARLA'ya başka özel araç eklenmiş | O aracı kaldırın ya da temiz CARLA 0.9.15 kullanın (üzerine yazmamak için durur) |
| `kur.sh`: "CARLA sunucusu açık" | İçerik değişirken sunucu çalışıyor | `python3 sim/sim_baslat.py --durdur` |
| pip: `opencv-python` / `torch` kaynaktan derlenmeye çalışıyor, uzun süre sonra hata | Ubuntu 20.04'ün pip 20.0.2'si yeni tekerlek etiketlerini tanımaz | kur.sh pip'i kullanıcıya yükseltir; elle: `python3 -m pip install --user -U "pip>=21,<24"` |
| `ImportError: ... carla` / `No matching distribution found for carla==0.9.15` | Python 3.8 değil ya da pip eski | Sistem python3 (3.8) kullanın; çare: `pip install --user ~/carla/PythonAPI/carla/dist/carla-0.9.15-cp38-*.whl` |
| Köprü açılırken `_TYPE_SUPPORT` / ROS1 mesaj hatası | `~/.bashrc` Noetic (ROS1) source ediyor ve derleme o terminalde yapılmış | `calistir.sh` ve `kur.sh` temiz ortam (`env -i`) kullanır; elle derlerken README'deki `env -i` komutunu kullanın, `ros2_ws/{build,install,log}`'u silip yeniden derleyin |
| Köprü/panel "harita yüklenemedi", `s <= road->GetLength()` | Türkçe yerel ayarda (ondalık virgül) OpenDRIVE yanlış ayrıştırılır | Panel `LC_NUMERIC=C` yapar; kendi betiğinizde `locale.setlocale(locale.LC_NUMERIC, 'C')` ya da `LC_NUMERIC=C` ile çalıştırın |
| Köprü açıkken sunucu donuyor, `time-out of 10000ms while waiting for the simulator` | Köprü senkron moddayken CARLA'ya **ikinci istemci** bağlandı (başka betik, manual_control, panelde "Bağlan") | Engelleri köprüden ÖNCE koyun; başka araçları köprü kapalıyken çalıştırın. Donarsa sunucuyu yeniden başlatın |
| Köprü kapandıktan sonra sunucu "takılı" (dünya ilerlemiyor) | Köprü `kill -9` ile ya da çift Ctrl-C ile öldürüldü, senkron mod geri alınmadı | Köprüyü tek SIGINT/Ctrl-C ile kapatın. Elle düzeltme: `python3 -c "import carla;w=carla.Client('127.0.0.1',2000).get_world();s=w.get_settings();s.synchronous_mode=False;s.fixed_delta_seconds=None;w.apply_settings(s)"` |
| Arka planda (`&`) başlatılan `calistir.sh` Ctrl-C/`kill -INT` ile kapanmıyor | Etkileşimsiz kabuk arka plan işlerinde SIGINT'i yok sayar | Ön planda çalıştırın ya da `kill -TERM`; betikte `timeout --foreground -s INT` (`--foreground`'suz `timeout` tüm gruba sinyal atar → çift SIGINT) |
| `pkill -f CarlaUE4` kendi terminalinizi kapatıyor | Desen kabuğun komut satırıyla da eşleşir | `python3 sim/sim_baslat.py --durdur` kullanın |
| Kumanda: "kumanda bulunamadı" ya da `Permission denied: /dev/input/event…` | Joystick takılı değil / SSH ya da uzak masaüstü oturumu (yerel oturum ACL'i yok) | Kumandayı takın; uzak oturumda `sudo usermod -aG input $USER` ve oturumu yeniden açın. Belirli aygıt: `joy_dev:=/dev/input/eventN` |
| Kumanda tuşları yanlış / araç kıpırdamıyor | Kontak kapalı, el freni çekili (araç el freni çekili başlar) | START (kontak) → X/1 ileri vites → B/3 el frenini indir → sağ çubuk yukarı gaz |
| RViz panele gömülmüyor, ayrı pencere açılıyor | Wayland oturumu ya da `xwininfo` (x11-utils) yok | Giriş ekranında "Ubuntu on Xorg" seçin; `sudo apt install x11-utils` |
| `detector:=yolo` çok yavaş / CUDA hatası | ultralytics/torch kurulu değil ya da GPU CARLA ile paylaşılıyor | `detector:=osm` (varsayılan, modelsiz) ya da `cv`; YOLO için pip.txt |
| Bee1 lidar engel zinciri / CAN emülatörü açık ama `/obstacles`, `/beemobs/FB_*` boş | 30.11 denemesinde köprüyle aynı anda açılınca düğümler yayın yapmadan kaldı (kök neden belirsiz) | Panel bunları köprüden 5 ve 9 sn sonra sırayla açar. Elle: köprü hazır olduktan sonra `./calistir.sh engel`, birkaç sn sonra `./calistir.sh can`; boş kalırsa o zinciri yeniden başlatın |
| CAN emülatörü açık ama araç kendi kendine gidiyor / komut çakışıyor | Köprü `control:=harici` değil | Panel CAN seçiliyken otomatik harici yapar; elle `./calistir.sh vehicle:=vehicle.beemobs.bee1 control:=harici` |
| Waypoint modunda "atlamalı" uyarısı | Gebze xodr'unda gorev_2 → gorev_3 arası ~10 m kopukluk | Beklenen; planlayıcı ≤15 m / ≤45° atlama kenarıyla geçer |
| Araç ters yönde doğuyor | Start noktasında iki yön var | Yaw **139** kullanın (v3 belgesindeki -41 değil) |
| `kur.sh`: "Paket bozuk (MD5SUMS tutmuyor)" | Arşiv eksik/bozuk indirildi ya da paket dosyaları elle değiştirildi | Arşivi yeniden indirin; `md5sum -c demetal_sim_kurulum_<sürüm>.tar.gz.md5` |
| Derleme: `talos_ground_removal` stderr uyarıları | `-Wsign-compare` uyarıları | Zararsız; `Summary: 8 packages finished` görmek yeterli |
| `colcon build` PCL/Eigen bulunamadı | apt bağımlılıkları eksik | `sudo apt install $(grep -vE '^\s*(#|$)' gereksinimler/apt.txt)` |

## 4. Paketin içeriği / dışında kalanlar
- **İçinde:** `carla_ek/` (Gebze v3 haritası, pak'siz araç yaması + md5, PythonAPI/gebze araçları), `ros2_ws/src` (8 paket, `best.pt`,
  `GlobalMap.pcd`), `panel/`, `sim/`, `senaryolar/`, `araclar/`, `gereksinimler/`, `kur.sh`, `kaldir.sh`, `calistir.sh`, `panel.sh`, `MD5SUMS`.
- **Dışında (kurulumda indirilir):** resmi CARLA 0.9.15 (8.4 GB), ROS2 Foxy ve apt paketleri, pip paketleri (torch dahil).
- **Dışında (çalışma verisi):** bag kayıtları, CARLA kayıtları, loglar, karşılaştırma verileri, gerçek araç konteyner kodu (`talos_paket`).
