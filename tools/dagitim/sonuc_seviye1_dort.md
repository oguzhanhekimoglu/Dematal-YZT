# Seviye 1: paket kontrolu (04.12.2026)

| Paket | Neden | humble | iron | jazzy | kilted | rolling |
|---|---|---|---|---|---|---|
| `robot-localization` | EKF, navsat_transform (lokalizasyonun cekirdegi) | 3.5.5-1jammy.20261110.114902 | 3.7.1-1jammy.20241114.232719 | 3.8.4-1noble.20261105.105419 | 3.9.5-1noble.20261127.234250 | 4.0.0-1resolute.20261201.104623 |
| `rtabmap-ros` | gorsel SLAM / lokalizasyon | 0.23.13-1jammy.20261123.225923 | 0.21.5-1jammy.20241126.222026 | 0.23.13-1noble.20261109.093920 | 0.23.13-1noble.20261130.082649 | 0.23.13-2resolute.20261202.085601 |
| `navigation2` | Nav2: planlama + davranis agaci ornegi | 1.1.20-1jammy.20261123.222744 | 1.2.10-1jammy.20241126.215637 | 1.3.14-1noble.20261109.092756 | 1.4.2-1noble.20261129.003744 | **YOK** |
| `behaviortree-cpp` | davranis agaci kutuphanesi (v4) | 4.11.1-1jammy.20261116.182701 | 4.6.2-1jammy.20241114.234640 | 4.11.0-1noble.20261109.015207 | 4.11.1-1noble.20261127.232052 | 4.11.1-1resolute.20261201.101445 |
| `behaviortree-cpp-v3` | davranis agaci v3 (KTR bunu yaziyor) | 3.8.7-1jammy.20261110.093800 | 3.8.7-1jammy.20241114.223934 | 3.8.8-1noble.20261105.102508 | **YOK** | **YOK** |
| `turtlebot3` | test robotu | 2.3.7-1jammy.20261123.225757 | **YOK** | 2.3.7-1noble.20261110.042829 | 2.3.7-1noble.20261129.010107 | **YOK** |
| `turtlebot3-gazebo` | test robotunun simu | 2.3.8-1jammy.20261110.114008 | 2.2.5-4jammy.20241115.002753 | 2.3.7-1noble.20261105.142500 | 2.3.7-1noble.20261128.012043 | 2.3.7-2resolute.20261201.114058 |
| `gazebo-ros-pkgs` | Gazebo Classic 11 baglantisi (bizim cart_sim) | 3.9.0-1jammy.20261110.113910 | 3.7.0-3jammy.20241115.002727 | **YOK** | **YOK** | **YOK** |
| `ros-gz` | yeni Gazebo (Harmonic+) baglantisi | 0.244.27-1jammy.20261123.223715 | 0.254.2-1jammy.20241126.215851 | 1.0.25-1noble.20261105.155008 | 2.1.19-1noble.20261129.003357 | 4.0.3-1resolute.20261201.120254 |
| `imu-tools` | IMU filtreleri | 2.1.6-1jammy.20261123.204641 | 2.1.5-1jammy.20241126.211648 | 2.1.6-1noble.20261105.152808 | 2.2.3-1noble.20261128.232258 | 2.2.5-1resolute.20261201.112521 |
| `vision-opencv` | cv_bridge (kamera -> OpenCV) | 3.2.1-1jammy.20261105.211920 | 3.5.0-1jammy.20241114.231914 | 4.1.0-1noble.20261105.101505 | 4.1.0-2noble.20261127.235908 | 4.1.0-2resolute.20261201.102116 |
| `image-pipeline` | kamera kalibrasyon / stereo isleme | 3.0.9-1jammy.20261110.122038 | 4.0.2-1jammy.20241115.002656 | 5.0.13-1noble.20261105.120543 | 6.0.13-1noble.20261128.011739 | 8.0.2-1resolute.20261201.112254 |
| `nmea-navsat-driver` | GPS surucusu | 2.0.1-1jammy.20261105.224711 | 2.0.1-1jammy.20241114.221649 | 2.0.1-3noble.20261105.091805 | 2.0.1-3noble.20261127.231443 | 2.0.1-3resolute.20261201.100238 |
| `ublox` | u-blox GPS surucusu | 2.3.0-2jammy.20261110.114142 | 2.3.0-3jammy.20241114.234049 | 2.3.0-4noble.20261105.095114 | 2.3.0-4noble.20261127.233924 | **YOK** |
| `slam-toolbox` | 2B SLAM (lidar) | 2.6.10-1jammy.20261123.222934 | 2.7.4-1jammy.20241126.220209 | 2.8.5-1noble.20261105.115130 | 2.9.0-2noble.20261129.003837 | **YOK** |
| `cartographer-ros` | SLAM (TurtleBot3 ornekleri) | 2.0.9002-1jammy.20261110.122816 | 2.0.9002-1jammy.20241114.234852 | 2.0.9003-2noble.20261105.105320 | 2.0.9003-2noble.20261128.004949 | **YOK** |
| `nav2-bringup` | Nav2 hazir baslatma | 1.1.20-1jammy.20261123.224650 | 1.2.10-1jammy.20241126.221527 | 1.3.14-1noble.20261109.092855 | 1.4.2-1noble.20261129.005402 | **YOK** |
| `ros2-control` | donanim arayuzu (motor/aktuator) | 2.54.4-1jammy.20261110.132950 | 3.30.0-1jammy.20241114.234559 | 4.50.0-1noble.20261105.150451 | 5.21.0-1noble.20261128.011736 | 6.14.0-1resolute.20261201.105013 |
| `foxglove-bridge` | uzaktan izleme | 3.6.3-1jammy.20261110.123757 | 0.8.1-1jammy.20241127.231618 | 3.6.3-1noble.20261105.114855 | 3.6.3-1noble.20261128.005624 | 3.7.0-1resolute.20261202.145948 |

Ubuntu: humble=22.04 iron=22.04 jazzy=24.04 kilted=24.04 rolling=26.04

Not: ZED kamera surucusu (zed-ros2-wrapper) ve Isaac ROS (cuVSLAM) apt'te degil; kaynaktan / NVIDIA deposundan kurulur, ayrica bakilmali.
