# ROS 2 dağıtım seçimi: test kaydı

Takım görevi (01.12.2026 haftası): dağıtımları araştır, basit bir TurtleBot ile test et, öneri sun.
Asıl soru: **"Bizim yazılımımız bu dağıtımda, Jetson'da çalışır mı?"**

**Takıma sunulacak rapor: [`docs/takim/ros2_dagitim_raporu.md`](../../docs/takim/ros2_dagitim_raporu.md)** (04.12.2026, öneri: Jazzy, iki koşullu)

## Seviyeler ve durum (04.12.2026)

| Seviye | Ne | Humble | Iron | Jazzy | Kilted |
|---|---|---|---|---|---|
| 1. Paketler (19) | `paket_kontrol.sh` → `sonuc_seviye1_dort.md` | ✅ hepsi | ❌ turtlebot3 | ✅ Gazebo Classic hariç | Gazebo Classic, BT v3 yok |
| 2+4. TurtleBot3, 9 senaryo | `mergen-klasik/` (Classic), `mergen-jazzy/` (yeni Gazebo; `DAGITIM=kilted`) | ✅ 8/9, w7 sürttü | ❌ imaj kurulamadı (`turtlebot3-description` yok) | ✅ 8/9, temas 0 | ✅ 8/9, temas 0 |
| 3. Bizim lokalizasyon | `seviye3/`: aynı rosbag, Dual-EKF + navsat, 3 koşu | global 0,288 m | 0,288 m | 0,291–0,299 m | 0,291–0,300 m |
| 5. Jetson + ekosistem | `dis_kriterler.md` (web) | JetPack 6, Isaac ROS 3.2 | — | JetPack 7.2, Isaac ROS 4.6 | — |

Rolling 26.04'e geçmiş (kapsam dışı). Lyrical 26.04 ister (Jetson'da yok). w7 (kapan cebi) hiçbir dağıtımda çözülmüyor ve koşudan koşuya değişiyor.
Açık: yerel EKF bazı koşularda 0,1–0,4 m oynuyor (dağıtımdan bağımsız; muhtemelen `imu_bias` başlangıç zamanlaması).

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
