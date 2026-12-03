# Seviye 1: paket kontrolu (03.12.2026)

| Paket | Neden | humble | jazzy | lyrical |
|---|---|---|---|---|
| `robot-localization` | EKF, navsat_transform (lokalizasyonun cekirdegi) | 3.5.5-1jammy.20261110.114902 | 3.8.4-1noble.20261105.105419 | 3.10.0-4resolute.20260915.143618 |
| `rtabmap-ros` | gorsel SLAM / lokalizasyon | 0.23.13-1jammy.20261123.225923 | 0.23.13-1noble.20261109.093920 | 0.23.13-1resolute.20261001.193708 |
| `navigation2` | Nav2: planlama + davranis agaci ornegi | 1.1.20-1jammy.20261123.222744 | 1.3.14-1noble.20261109.092756 | 1.5.2-2resolute.20260921.023906 |
| `behaviortree-cpp` | davranis agaci kutuphanesi (v4) | 4.11.1-1jammy.20261116.182701 | 4.11.0-1noble.20261109.015207 | 4.10.0-1resolute.20260915.080455 |
| `behaviortree-cpp-v3` | davranis agaci v3 (KTR bunu yaziyor) | 3.8.7-1jammy.20261110.093800 | 3.8.8-1noble.20261105.102508 | **YOK** |
| `turtlebot3` | test robotu | 2.3.7-1jammy.20261123.225757 | 2.3.7-1noble.20261110.042829 | **YOK** |
| `turtlebot3-gazebo` | test robotunun simu | 2.3.8-1jammy.20261110.114008 | 2.3.7-1noble.20261105.142500 | 2.3.7-3resolute.20260930.020940 |
| `gazebo-ros-pkgs` | Gazebo Classic 11 baglantisi (bizim cart_sim) | 3.9.0-1jammy.20261110.113910 | **YOK** | **YOK** |
| `ros-gz` | yeni Gazebo (Harmonic+) baglantisi | 0.244.27-1jammy.20261123.223715 | 1.0.25-1noble.20261105.155008 | 3.0.10-1resolute.20260930.020431 |
| `imu-tools` | IMU filtreleri | 2.1.6-1jammy.20261123.204641 | 2.1.6-1noble.20261105.152808 | 2.2.2-3resolute.20260915.152129 |
| `vision-opencv` | cv_bridge (kamera -> OpenCV) | 3.2.1-1jammy.20261105.211920 | 4.1.0-1noble.20261105.101505 | 4.1.0-3resolute.20260915.074847 |
| `image-pipeline` | kamera kalibrasyon / stereo isleme | 3.0.9-1jammy.20261110.122038 | 5.0.13-1noble.20261105.120543 | 7.1.7-1resolute.20260915.153607 |
| `nmea-navsat-driver` | GPS surucusu | 2.0.1-1jammy.20261105.224711 | 2.0.1-3noble.20261105.091805 | 2.0.1-4resolute.20260915.070834 |
| `ublox` | u-blox GPS surucusu | 2.3.0-2jammy.20261110.114142 | 2.3.0-4noble.20261105.095114 | 3.0.0-3resolute.20260915.142616 |

Ubuntu: humble=22.04 jazzy=24.04 lyrical=26.04

Not: ZED kamera surucusu (zed-ros2-wrapper) ve Isaac ROS (cuVSLAM) apt'te degil; kaynaktan / NVIDIA deposundan kurulur, ayrica bakilmali.
