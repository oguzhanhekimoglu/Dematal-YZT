# Dematal-YZT — Robotaksi Lokalizasyon Çalışma Alanı

TEKNOFEST Robotaksi, Demetal - YZT takımı. Lokalizasyon + Visual SLAM çalışmaları: ROS 2 Humble simülasyonu, teker odometrisi, EKF, GPS'li Dual-EKF, notlar ve raporlar.

Bu repo **kişisel ve private**; amacı iki makine (Windows + Ubuntu) arasında senkron ve tam yedek olmak.

## İçerik

| Klasör | Ne |
|---|---|
| `mergen_ws/` | ROS 2 workspace: TALOS sim portu (`cart_sim`), lokalizasyon (`mergen_localization`), küresel planlama (`mergen_planlama`), ortak kontrol (`mergen_kontrol`), davranış ağacı (`mergen_davranis`). Ayrıntı: [`mergen_ws/README.md`](mergen_ws/README.md) |
| `kokpit.sh`, `kokpit/` | **Kokpit** (CARLA + Gazebo tek arayüzü): başlatma `./kokpit.sh`. Ayrıntı: [`kokpit/README.md`](kokpit/README.md) |
| `docs/takim/` | takım raporları (`raporlar_2026/`, KTR dahil), şartnameler, araç ölçüleri |
| `docs/ogrenme/harita/` | **buradan başla:** teknoloji haritası (dört kutu: algı, lokalizasyon, planlama, kontrol) + konu notları (osm, Pure Pursuit, PID, davranış ağacı, RTAB-Map) |
| `docs/ogrenme/` | öğrenme notları (`localization-01/02`, otonom araç, terimler, yol haritası) |
| `carla/` | arkadaşın CARLA Bilişim Vadisi parkuru: notlar ve uyumluluk. Kurulum arşivi repo dışında (100 MB+) |
| `setup/` | boş Ubuntu 22.04 kurulum script'i |
| `tools/` | test yardımcıları |
| `CLAUDE.md` | Claude Code için proje bağlamı ve "nerede kaldık" |

## Sıfırdan kurulum (Ubuntu 22.04)

```bash
git clone https://github.com/oguzhanhekimoglu/Dematal-YZT.git
cd Dematal-YZT
bash setup/install_ubuntu.sh          # ROS 2 Humble + Gazebo 11 + paketler (sudo ister)
cd mergen_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
ros2 launch cart_sim cart_sim.launch.py
```

## Günlük akış

```bash
git pull                     # oturum başında
# ... çalış ...
git add -A && git commit -m "ne yaptım" && git push   # oturum sonunda
```

Windows'ta: doküman, okuma, kod düzenleme. Sim ve ROS 2 yalnızca Ubuntu'da (veya WSL2'de) çalışır.

## Repoda olmayanlar

- Derleme çıktıları (`build/`, `install/`, `log/`): her makinede `colcon build` ile yeniden üretilir.
- Orijinal ROS 1 sim (`talos sim v 0.2`) ve kullanılmayan 319 MB'lık eski `senaryo2` mesh'i: sadece Ubuntu makinesinde `~/Desktop/Dematal-YZT-arsiv/`.
- Claude Docs dokümanları (öğrenme planı, anlatımlı rehber): claude.ai'da; bağlantılar `CLAUDE.md`'de.
