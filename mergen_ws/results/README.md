# Test sonuçları dizini

> ⚠️ **Araçta RTK yok (28.11.2026): GPS hatası ~0,8 m.** "GPS varsayımı" sütunu **ideal** ya da **RTK FIX** olan
> sonuçlar (26–27.11) gerçek araç için **iyimserdir**, yalnız yöntem karşılaştırması için kullan. Gerçeğe en yakın sonuçlar:
> `nortk_20261130/` (Gazebo) ve `carla_gps_kal_20261203/` (CARLA).

Her klasör bir test. Ayrıntılı yorum ve tablolar: [`../README.md`](../README.md) (bölüm adı "Bölüm" sütununda).
Yeni klasör adı önerisi: `<konu>_<YYYYAAGG>/kosuN/` (ör. `nortk_20261130/kosu1`).

**Güncellik:** 27.11 öğleden sonra simde iki temel düzeltme yapıldı: teker teması (ERP 0,91 → 0,17) ve global EKF yön gürültüsü (Q 0,06 → 0,001).
Bu düzeltmelerden önceki koşular yalnız **tarihçe** içindir; yeni sonuçlarla sayı karşılaştırması yapma.

| Klasör | Tarih | Ne | GPS varsayımı | Durum | Bölüm |
|---|---|---|---|---|---|
| `baseline_pre_upgrade_20261126/` | 26.11 | apt güncellemesi öncesi referans (teker + EKF, GPS'siz) | — | tarihçe | Ölçülen sonuçlar |
| `post_upgrade_20261126/` | 26.11 | aynı test, güncelleme sonrası (değişmedi) | — | tarihçe | Ölçülen sonuçlar |
| `gps_yaw0/`, `gps_yaw2_6m/`, `gps_yaw0_15m/`, `gps_yaw2_15m/` | 26.11 | Dual-EKF + GPS, "imu modu" yön tespiti (6 m / 15 m hat, başlangıç yönü 0 / 2 rad) | ideal | tarihçe (eski ERP) | GPS (Dual-EKF) |
| `gps_datum_yaw0.0/`, `gps_datum_yaw2.0/` | 26.11 | aynı, "datum modu" + anten düzeltmesi (seçilen yöntem) | ideal | tarihçe (eski ERP) | GPS (Dual-EKF) |
| `imu_check_20261127/` | 27.11 | IMU → EKF doğrulaması (`yaw_rate_check.py`) | — | tarihçe | IMU → EKF |
| `imu_erp_deney_20261127/` | 27.11 | teker teması ERP deneyi (0,5 / 0,17) | — | kök neden kanıtı | IMU → EKF |
| `gps_erp017_yaw2/` | 27.11 | ERP düzeltmesi sonrası GPS regresyonu | ideal | ERP sonrası, Q öncesi | IMU → EKF |
| `goals_20261127/` | 27.11 | GEOJSON hedefleri, 2 koşu | ideal | Q öncesi | GEOJSON hedefleri |
| `err_20261127/` | 27.11 | yaklaşırken sapma: saat 10/100 Hz, yön Q 0,06 / 0,001 | ideal | kök neden kanıtı | Yaklaşırken anlık sapma |
| `evo_20261127/` | 27.11 | **5 koşu evo istatistiği, son ayarlar** | ideal (kusursuz) | ✅ güncel referans | evo ile 5 koşu |
| `gercekci_20261127/` | 27.11 | **gerçekçi sensör modu**: düzeltmesiz / düzeltmeli (3 koşu) / ideal zincir | RTK FIX (~2 cm) | ✅ güncel, ama RTK varsayımı | Gerçekçi sensör modu |
| `nortk_20261130/` | 30.11 | **RTK'sız GPS (~0,8 m, ilintili)**, gerçekçi mod, 3 koşu (seed 1/2/3) | NORTK | ✅ en gerçekçi; **yorumlanmadı** | — (README'ye yazılacak) |
| `carla_gps_kal_20261203/` | 03.12 | **CARLA** Bilişim Vadisi ucuncutur: yerel EKF (`carla_lok1`), global EKF kalibrasyonsuz/kalibrasyonlu × 3 seed (`kal{true,false}_sN`), `mutlak.csv` = hizalamasız. Analiz: `tools/carla/kal_analiz.py` | NORTK (+ start kalibrasyonu) | ✅ güncel | CARLA'da lokalizasyon |

**Dikkat (nortk):** `analiz.txt` map→dünya hizalaması yapıyor; GPS'in sabit kaymasını da hizalayıp **gizler**.
Gerçek hedef hatası için `goal_eval.csv`'ye bak.

`eval_<zaman>/` klasörleri `odom_eval.py`'nin otomatik çıktısıdır (git'e eklenmez; 06.12'de bir tane silindi). Test betikleri kendi açtıklarını siler. Elle açılan sim'den kalırsa silinebilir (uzun koşuda 50 MB'a çıkabiliyor).
