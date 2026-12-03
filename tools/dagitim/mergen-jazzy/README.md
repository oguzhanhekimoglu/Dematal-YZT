# mergen-jazzy: TurtleBot3 engelden kaçınma, ROS 2 Jazzy (Ubuntu 24.04, Docker)

`~/Desktop/mergen-01`'in (ROS 2 Humble, Gazebo Classic 11) **Jazzy'ye taşınmış hali**. Amaç: takımın ROS 2 dağıtım seçimi için bir kodu Humble'dan Jazzy'ye taşımanın gerçek maliyetini ölçmek.
Bilgisayar Ubuntu 22.04 olduğu için Jazzy bir **Docker konteynerinde** çalışıyor; bilgisayara ROS kurulmuyor.

Kopyalanan: `ros2_ws/src/mergen_avoidance` (karar mantığı, düğümler, dünyalar), `scripts/` (dünya üreteci, 2B sim raporu, grafikler).
Alınmayan: `ros1_noetic/`, `install/` (Humble apt betikleri; yerini `docker/` aldı), `docs/`, `ogren/`, `results/`, derleme çıktıları.

## Çalıştırma

```bash
cd ~/Desktop/mergen-jazzy
./calistir.sh                          # w2_cone_slalom, Gazebo penceresi
./calistir.sh w8_pedestrian            # başka dünya
./calistir.sh w4_lane_block headless   # penceresiz (hızlı)
./calistir.sh w2_cone_slalom rviz      # Gazebo + RViz
./calistir.sh kabuk                    # konteynerde terminal (çalışan varsa ona bağlanır)
./calistir.sh test                     # 50 birim testi (Gazebo'suz)
./toplu_test.sh                        # 9 dünyanın hepsi, özet: sonuclar/toplu_*.md
```

- İlk çalıştırmada Docker imajı kurulur (`docker/Dockerfile`, birkaç dakika).
- Kullanıcı `docker` grubunda değilse komutların başına `sg docker -c "..."` ekle.
- Dünyalar: `w1_empty`, `w2_cone_slalom`, `w3_corridor`, `w4_lane_block`, `w5_dead_end`, `w6_dense_clutter`, `w7_trap_pocket`, `w8_pedestrian`, `w9_parkur`.
- Konteyner `ROS_DOMAIN_ID=42` ve yalnız localhost kullanıyor; bilgisayardaki Humble ile karışmaz.
- Sonuç CSV'leri: `sonuclar/`.

## Humble → Jazzy: ne değişti?

**Karar mantığı (1555 satır saf Python) ve üç ROS düğümü hiç değişmedi.** 50 birim testi Jazzy'de olduğu gibi geçti. Bütün değişiklik simülatör katmanında:

| Konu | Humble (mergen-01) | Jazzy (bu klasör) | Neden |
|---|---|---|---|
| Simülatör | Gazebo Classic 11 | **Gazebo Harmonic** (yeni Gazebo) | Jazzy'de Gazebo Classic paketi yok (destek 01.2025'te bitti) |
| Başlatma | `gazebo_ros`: `gzserver` + `gzclient`, `spawn_entity.py` | `ros_gz_sim`: `gz_sim.launch.py`, `create` | Yeni Gazebo'nun ROS paketi |
| Sensör → ROS | Eklentiler doğrudan ROS konusu yayınlıyor | **`ros_gz_bridge`** gerekiyor (`config/gz_bridge.yaml`) | Yeni Gazebo kendi mesaj sistemini kullanıyor (`gz.msgs`) |
| Dünya dosyası | Fizik/sensör sistemleri otomatik | Physics, Sensors, Imu, SceneBroadcaster **elle eklenmeli** | Eklenmezse lidar ve IMU veri üretmiyor |
| Hız komutu | `cmd_vel` = `Twist` | Jazzy TurtleBot3 varsayılanı **`TwistStamped`** | Köprüde `Twist` seçildi; kod değişmedi. Nav2 ile çalışırken dikkat! |
| Model yolu | `GAZEBO_MODEL_PATH` | `GZ_SIM_RESOURCE_PATH` | |
| Yaya (w8) | `gazebo_ros_planar_move` + `<kinematic>` gövde | **Kızak eklemi + `JointController`** + `yaya_kopru.py` | Aşağıda |

### Hata ayıklama kaydı: w8 yayası

Port sonrası ilk w8 koşusu "başarılıydı" (temas 0), ama robot yayayı **hiç görmedi**: geçiş boyunca öndeki mesafe hep 3,00 m kaldı. Yaya düğümü "yola çıktım" diyordu, ama Gazebo'daki kutu yerinden kalkmamıştı. **Ders: test geçti demek, test edilen şey oldu demek değil.** Yaptığımız ölçümler sırasıyla:

| Adım | Ölçüm | Sonuç |
|---|---|---|
| 1 | Komut Gazebo'ya ulaşıyor mu? (`gz topic -i`) | Evet, abone var |
| 2 | VelocityControl + 0,45 m/s, 4 s | Kutu 4 mm kaydı → hareket yok |
| 3 | Zemin sürtünmesi mi? (yerçekimi kapalı, kutu 2 cm havada) | Yine yok |
| 4 | Köprü mü, Gazebo mu? (komutu doğrudan `gz topic -p` ile gönder) | Gazebo da hareket ettirmiyor → sorun Gazebo tarafında |
| 5 | Yavaş simülasyon mu? (`/stats`) | RTF 0,67, değil; kutu komuttan bağımsız ~1 mm/s kayıyor |
| 6 | Yöntem değişikliği: dünyaya sabit kızak (prismatic) + `JointController` | Elle komutla 2,4 m gitti ✅ |
| 7 | Tam koşu | Yine hareket yok ❌ |
| 8 | Fark ne? Gazebo'nun önerisiyle eklenen `<effort>` sınırı | Sınır kaldırılınca çalıştı ✅ |

Sonuç: yaya artık geçiyor, robot sakınma moduna giriyor, en yakın yaklaşma **1,01 m** (Humble: 1,00 m).
VelocityControl'un neden çalışmadığı çözülmedi (park edildi).

## Sonuçlar (Humble ile karşılaştırma)

Humble referansı: `~/Desktop/mergen-01/docs/test-sonuclari-gazebo.md` (17.11.2026).

Toplu test 03.12.2026 (`./toplu_test.sh`, her koşu 125 s, bitiş x = 17 m):

| Dünya | Humble: en yakın / temas / sonuç | Jazzy: en yakın / temas / sonuç |
|---|---|---|
| `w1_empty` | — / 0 / başarılı | — / 0 / hedefe vardı |
| `w2_cone_slalom` | 0,26 m / 0 / başarılı | 0,25 m / 0 / hedefe vardı |
| `w3_corridor` | 0,39 m / 0 / başarılı | 0,39 m / 0 / hedefe vardı |
| `w4_lane_block` | 0,46 m / 0 / başarılı | 0,47 m / 0 / hedefe vardı |
| `w5_dead_end` | 0,26 m / 0 / başarılı | 0,25 m / 0 / hedefe vardı |
| `w6_dense_clutter` | 0,25 m / 0 / başarılı | 0,24 m / 0 / hedefe vardı |
| `w7_trap_pocket` | 0,89 m / 0 / beklenen (kapan fark edildi, BLOCKED %40) | 0,25 m / 0 / **farklı**: kapanı fark edip (BLOCKED, RECOVER) cepten çıktı, alanda dolaştı, hedefe varmadı (BLOCKED %5) |
| `w8_pedestrian` | 1,00 m / 0 / başarılı | 1,01 m / 0 / hedefe vardı |
| `w9_parkur` | 0,24 m / 0 / başarılı | 0,26 m / 0 / hedefe vardı |

**Özet:** 9 dünyada temas 0. 8 dünyada en yakın yaklaşma Humble'la ±2 cm aynı. `w7` (bilerek çözümsüz kurulmuş "yerel minimum" cebi) farklı davranıyor. Sebep ölçülmedi; aday: fizik motoru (Classic ODE ↔ Harmonic DART) ya da lidar modeli farkı. Tek koşu; ayrıca bakılmalı (park).

9 dünyanın tam tablosu: `sonuclar/toplu_*.md` (`./toplu_test.sh`).
Not: Humble koşuları 58 s'de kesilmiş (~12 m); Jazzy koşuları 17 m'deki bitiş çizgisine kadar sürüyor. Yol uzunlukları bu yüzden karşılaştırılamaz; en yakın yaklaşma ve temas karşılaştırılabilir.

## Teknik notlar

- **Ekran kartı:** Docker'da NVIDIA desteği (nvidia-container-toolkit) yok. Konteyner `/dev/dri` üzerinden **Intel** kartı Mesa ile kullanıyor. `libEGL warning: ... 10de:2820` uyarıları NVIDIA kartın atlanmasından; zararsız. Pencereli modda RTF ≈ 1,0.
- **Pencere:** `calistir.sh` yalnız bu kullanıcıya X izni veriyor (`xhost +SI:localuser:...`).
- **Dosya sahipliği:** Konteyner uid 1000 ile çalışıyor; `build/`, `install/` root'a ait olmuyor.
- **Dünyaları yeniden üretmek:** `python3 scripts/generate_worlds.py` (sim2d senaryolarından; `[Jazzy]` yorumları farkları gösteriyor).
