# ROS 2 dağıtım seçimi: test kaydı

Takım görevi (01.12.2026 haftası): dağıtımları araştır, basit bir TurtleBot ile test et, öneri sun.
Asıl soru: **"Bizim yazılımımız bu dağıtımda, Jetson'da çalışır mı?"**

## Seviyeler ve durum (03.12.2026)

| Seviye | Ne | Humble | Jazzy | Lyrical |
|---|---|---|---|---|
| 1. Paketler | apt'te var mı (`paket_kontrol.sh` → `sonuc_seviye1.md`) | ✅ hepsi | ✅ Gazebo Classic hariç | ❌ Gazebo Classic, BT v3, turtlebot3 yok |
| 2. TurtleBot sim | Gazebo açılıyor, sensörler geliyor mu | ✅ (mergen-01) | ✅ scan 10 Hz, odom 50, IMU 200, RTF ≈ 1 | — |
| 3. Bizim parçalar | robot_localization EKF, Nav2 | ⏳ | ⏳ | — |
| 4. Bizim kod | mergen-01 engelden kaçınma | ✅ 9/9 | ✅ 9 dünyada temas 0; 8'i Humble'la ±2 cm aynı; `w7` farklı (park) | — |
| 5. Jetson + takım | JetPack sürümü, dağıtımlar arası haberleşme | ❓ kaptana sor | ❓ | Ubuntu 26.04 ister → Jetson'da doğal değil |

## Seviye 2 + 4: Jazzy portu (`mergen-jazzy/`, çalışma kopyası `~/Desktop/mergen-jazzy`)

- Docker (`ros:jazzy` + TurtleBot3 + Gazebo Harmonic), tek komut: `./calistir.sh [dunya] [gui|headless|rviz]`. Ayrıntı ve tablo: o klasörün README'si.
- **Karar kodu ve ROS düğümleri hiç değişmedi**, 50/50 birim testi geçti. Bütün iş simülatörde:
  - Gazebo Classic → Harmonic
  - `ros_gz_bridge`
  - dünyaya sistem eklentileri
  - `cmd_vel` Jazzy'de `TwistStamped`
  - yaya (w8) için kızak eklemi
- **Gerçek araç için anlamı:** robot kodunu taşımak ucuz. Maliyet Jetson'ı JetPack 7.2'ye yeniden kurmak, sürücüleri (ZED, VESC, radar, GPS) doğrulamak ve takımın Gazebo Classic sim'ini taşımak.

## Karar için eksik iki bilgi (kaptana)
1. Jetson'da hangi JetPack var? (`cat /etc/nv_tegra_release`)
2. Yarışma tarihi Mayıs 2027'den sonra mı? (Humble'ın desteği o zaman bitiyor)
