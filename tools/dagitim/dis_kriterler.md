# Seviye 5 (ön): dış kriterler — donanım ve ekosistem (04.12.2026, web araştırması)

Ölçmedik, kaynaklardan okuduk. **Kaynakların bir kısmı üçüncü taraf blog / forum; gerçek araçta doğrulanmalı.**

| Kriter | Humble (22.04) | Jazzy (24.04) | Kaynak |
|---|---|---|---|
| Destek sonu (EOL) | **05.2027** | 05.2029 | ROS REP 2000 / Stereolabs dokümanı |
| ZED kamera sürücüsü (`zed-ros2-wrapper`) | resmi destek | resmi destek | Stereolabs (ikisi + Lyrical LTS) |
| Jetson Orin JetPack | **JetPack 6.x** (Ubuntu 22.04) doğal | **JetPack 7.2** (Ubuntu 24.04, 06.2026) doğal | NVIDIA forum, RidgeRun, Seeed |
| Isaac ROS (cuVSLAM) Orin'de | **Isaac ROS 3.2** (eski dal, JetPack 6.1/6.2) | **Isaac ROS 4.6** (08.2026, güncel dal, JetPack 7.2) | Isaac ROS sürüm notları, NVIDIA forum |
| Gazebo | Classic 11 (bizim `cart_sim`, desteği 01.2025'te bitti) + Fortress | Harmonic (Classic yok) | paket kontrolü (seviye 1) |

Dikkat edilecekler:
- **Orin Nano + JetPack 7.2:** bazı kaynaklar geliştirme kiti için SD kart imajı olmadığını, **NVMe SSD** gerektiğini söylüyor; NVIDIA'nın JetPack sayfası bir kaynağa göre hâlâ "yakında". Kaptana: araçtaki Jetson'da SSD var mı, `cat /etc/nv_tegra_release` ne diyor?
- Isaac ROS'un Orin için yeni sürümleri artık yalnız Jazzy'de. Humble'da kalınırsa cuVSLAM 3.2'de donar.
- Iron ve Kilted ara sürüm (1,5 yıl destek), ikisinin de desteği bitti: Iron 11.2024, Kilted 11.2026.
- Rolling 04.12.2026 itibarıyla Ubuntu 26.04'e geçmiş (22.04/24.04 kapsamı dışı).

Kaynaklar:
- https://docs.stereolabs.com/docs/integrations/ros-2
- https://github.com/stereolabs/zed-ros2-wrapper
- https://nvidia-isaac-ros.github.io/releases/index.html
- https://forums.developer.nvidia.com/t/is-ros2-jazzy-the-correct-version-to-use-with-jetpack-7-2-1-ubuntu-24-04/382439
- https://forums.developer.nvidia.com/t/roadmap-for-isaac-ros-jazzy-on-orin-devices/375982/3
- https://developer.ridgerun.com/wiki/index.php/NVIDIA_Jetson_Orin/JetPack_7.2
- https://premioinc.com/blogs/blog/whats-new-in-nvidia-jetpack-7-2
- https://wiki.juxitech.com/tutorials/jetson-orin-nano/robotics
