#!/bin/bash
# Demetal / Beemobs CARLA paneli (Humble uyarlamasi). PyQt5 sistemden (python3-pyqt5), carla ~/.venvs/carla'dan.
# PYTHONPATH panelin actigi her surece (sim_baslat.py, calistir.sh) de gecer.
export PYTHONPATH="$HOME/.venvs/carla/lib/python3.10/site-packages:$PYTHONPATH"
export LC_NUMERIC=C
# Hibrit grafik (prime on-demand) + pencereli CARLA: Vulkan Intel surucusunu de yukleyince VK_ERROR_DEVICE_LOST ile
# cokuyordu (01.12.2026, 2 kez). Vulkan'a yalniz NVIDIA'yi goster; sunucu (sim_baslat.py) bu ortami miras alir.
export VK_ICD_FILENAMES=/usr/share/vulkan/icd.d/nvidia_icd.json __NV_PRIME_RENDER_OFFLOAD=1
exec /usr/bin/python3 "$(dirname "$0")/panel/panel.py" "$@"
