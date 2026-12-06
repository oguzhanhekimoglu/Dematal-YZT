# `mergen_kontrol` — Simülatör Bağımsız Ortak Yol Takip ve Adaptör Paketi

**Kutu:** Kontrol (`Pure Pursuit` + `HizPID`, ROS 2 Humble).  
**Amaç:** Yol takibini (`yol_takip.py`) simülatör ve araç donanımından ayırarak standart `/arac/komut` (`ackermann_msgs/AckermannDriveStamped`) arayüzü üzerinde çalıştırmak; CARLA, Gazebo ve gerçek aracı yalnızca ince birer **adaptör** olarak tutmak.

---

## Mimari

```text
  [/plan (nav_msgs/Path)] <── mergen_planlama/planlayici.py (graf | duz, map)
         │
         ▼
  [/plan_yerel (Path)]    <── mergen_planlama/yerel_planlayici.py (statik engel rota kaydirma)
         │ (1 s gelmezse /plan'a dus)
         ▼
  [konum (/odometry/global)] ─┐
  [/serit/durum (JSON)] ──────┼─► yol_takip.py (/kontrol/kaynak: rota|serit|hibrit) ──► /arac/komut (AckermannDriveStamped, speed<0 geri)
  [/karar/komut (JSON)] ──────┤   └── /kontrol/ayar (hedef_hiz, serit_agirlik)            │
  [/kontrol/durum (JSON)] ◄───┘                                                            ├──► CARLA: carla_bridge.py (mod='ortak', reverse) -> VehicleControl
                                                                                           ├──► Gazebo: gazebo_adaptor.py (REVERSE) -> /cart (CartControl)
                                                                                           └──► Gerçek araç: adaptör yazılacak:
                                                                                                /arac/komut -> VESC (hız) + STM32 (direksiyon açısı, fren)
```

---

## Topic Tablosu

| Topic | Tip | Yayıncı | Abone | Açıklama |
|---|---|---|---|---|
| `/plan_yerel` | `nav_msgs/Path` (`transient_local`) | `mergen_planlama/yerel_planlayici.py` | `yol_takip.py` | Statik engelden kaydırılmış yerel rota (`plan_topic` varsayılanı; `1 s` gelmezse `/plan`'a düşer) |
| `/plan` | `nav_msgs/Path` (`transient_local`) | `mergen_planlama/planlayici.py` | `yerel_planlayici.py`, `yol_takip.py` | Aracın izleyeceği küresel rota (`map` çerçevesinde) |
| `/odometry/global` | `nav_msgs/Odometry` | Global EKF (`robot_localization`) | `yol_takip.py`, `planlayici.py` | Varsayılan `konum_topic`: arka aks (`base_link`) konumu ve hızı (iki simde ve gerçek araçta aynı) |
| `/karar/komut` | `std_msgs/String` (JSON) | `mergen_davranis` | `yol_takip.py` | `{"mod": ..., "hedef_hiz": v, "neden": ...}` (`mod=="dur"` anında `speed=0`) |
| `/serit/durum` | `std_msgs/String` (JSON) | `lane_follow_node.py` | `yol_takip.py` | `{"aci_rad": +sol, "guven": 0..1, "kaynak": "osm"|"yolo"|"cv"}` |
| `/kontrol/kaynak` | `std_msgs/String` | Kokpit / CLI | `yol_takip.py` | Çalışırken sürüş kaynağı seçimi: `rota` \| `serit` \| `hibrit` |
| `/kontrol/ayar` | `std_msgs/String` (JSON) | Kokpit | `yol_takip.py` | Canlı ayar: `{"hedef_hiz": v, "serit_agirlik": w}` |
| `/demetal/arac_olculeri` | `std_msgs/String` (`transient_local`) | `carla_bridge` | `yol_takip.py` | `dingil_m:="auto"` iken dingil mesafesi okunur |
| `/arac/komut` | `ackermann_msgs/AckermannDriveStamped` | `yol_takip.py` (20 Hz) | `carla_bridge` / `gazebo_adaptor` | `steering_angle` (rad, + sol), `speed` (m/s; `< 0` iken geri vites kurtarma) |
| `/kontrol/durum` | `std_msgs/String` (JSON) | `yol_takip.py` (20 Hz) | İzleme / Kokpit | `surus_kaynagi`, `kaynak`, `kalan_m`, `hedef_hiz`, `aci_rad`, `aci_deg`, `serit_guven`, `bitti` |
| `/cart` | `cart_sim_msgs/CartControl` | `gazebo_adaptor.py` (20 Hz) | Gazebo `CartPlugin` | `throttle`, `brake`, `steer` (+ sol), `shift_gears=FORWARD\|REVERSE` |

---

## Yön Arama Aşamasında Düz İlerleme (`plan_yok_duz_ilerle`)

Başlangıçta araç dururken GPS datumu henüz kurulmamıştır (`lok_asama == "bekleme"` → `"yon_arama"`). Bu aşamada:
1. `/odometry/gps` henüz gelmediği için `planlayici.py` datum bekler ve `/plan` yayınlamaz.
2. Davranış ağacı (`mergen_davranis`) yönü bulmak için `gps_heading.py`'nin istediği 15 m düz sürüşü başlatır ve `/karar/komut` üzerinden `{"mod": "waypoint", "hedef_hiz": 2.0, "neden": "yon_arama"}` gönderir.
3. `yol_takip.py`, `/plan` henüz yokken ve taze `/karar/komut` modu `'waypoint'` (veya `'hibrit'`) iken **direksiyon açısı `0.0` rad** ve karar hızıyla (**en fazla `2.0 m/s`**) düz ileri `/arac/komut` üretir; `/kontrol/durum` içinde `"durum": "plan_yok_duz_ilerle"` alanını yazar.
4. Araç 15 m düz gidip `/datum` kurulduğunda `/odometry/gps` gelir, `planlayici.py` `/plan`'ı yayınlar ve `yol_takip.py` kesintisiz olarak Pure Pursuit rota takibine geçer.

---

## Neden Radyan ve Bisiklet Modeli?

- `yol_takip.py` kinematik bisiklet modelini kullanır:
  $$\kappa = \frac{\tan(\delta)}{L}, \qquad \delta = \operatorname{atan2}\left(2 L \sin(\alpha),\, L_d\right)$$
  Burada $\delta$ sanal ön tekerlek açısı (**radyan**, REP-103: **+ sola**), $L$ ise aracın dingil mesafesidir (`CARLA: 1.50 m`, `Gazebo golf: 1.60 m`, `gerçek araç: 1.15 m`).
- Bu sayede **adaptörün dingil mesafesini (`L`) bilmesine gerek yoktur**; yalnızca fiziksel direksiyon sınırını (`max_steer_rad`) ve gerekiyorsa simülatörün işaret kuralını (`CARLA: + sağ`, `Gazebo: + sol`) bilir: `steer = clamp(±delta / max_steer_rad, -1, 1)`.
- Hız çevirimi (`speed` → `throttle`/`brake`) ise ortak `mergen_kontrol.hiz_pid.HizPID` sınıfı ile her adaptörün kendi içinde yapılır.

---

## Derleme ve Test

```bash
cd ~/Desktop/Dematal-YZT/mergen_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select mergen_planlama mergen_kontrol mergen_davranis
python3 -m pytest src/mergen_kontrol/test
```

---

## Deneme Adımları

### CARLA'da deneme
```bash
# Terminal 1: CARLA sunucusu + köprü adaptörü (dur modunda, Bee1 sensörleri açık, TF kapalı)
carla/calistir.sh control:=dur lane:=false sensors:=bee1 publish_tf:=false gnss_sigma:=0.0 gnss_hz:=10.0

# Terminal 2: Dual-EKF lokalizasyon (/odometry/global, /odometry/gps, /fromLL)
source ~/Desktop/Dematal-YZT/mergen_ws/install/setup.bash
ros2 launch mergen_localization carla_lokalizasyon.launch.py gps:=true gps_kalibrasyon:=true

# Terminal 3: Ortak planlama + kontrol (planlayici + yol_takip)
ros2 launch mergen_kontrol ortak_kontrol.launch.py sim:=carla

# Terminal 4: Davranış ağacı (ortak uygulayıcı varsayılan: köprüyü 'ortak' moda alır)
ros2 launch mergen_davranis davranis_agaci.launch.py sim:=carla
```

### Gazebo'da deneme
```bash
# Terminal 1: Gazebo simülatörü
source ~/Desktop/Dematal-YZT/mergen_ws/install/setup.bash
ros2 launch cart_sim cart_sim.launch.py world:=$(ros2 pkg prefix cart_sim)/share/cart_sim/worlds/flat.world x:=0 y:=0 z:=0.3 yaw:=0 publish_gt_tf:=false publish_map_tf:=false

# Terminal 2: Lokalizasyon (EKF; realistic:=false yalnız IMU/tekeri kusursuz tutar, GPS varsayılanı yine RTK'sız 0:NORTK)
ros2 launch mergen_localization gazebo_lokalizasyon.launch.py gps:=true realistic:=false

# Terminal 3: Ortak planlama + kontrol (planlayici [duz] + gazebo_adaptor + yol_takip)
ros2 launch mergen_kontrol ortak_kontrol.launch.py sim:=gazebo
```
