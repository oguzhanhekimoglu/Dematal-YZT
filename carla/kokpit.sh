#!/bin/bash
# Demetal-YZT CARLA kokpiti: simulator, arac, surus modu, VSLAM, lokalizasyon, kayit tek pencereden.
# Ayrinti: carla/kokpit/kokpit.py basindaki aciklama ve carla/README.md "Kokpit".
BURASI="$(cd "$(dirname "$0")" && pwd)"
source /opt/ros/humble/setup.bash
source "$BURASI/ros2_ws/install/local_setup.bash"
source "$BURASI/../mergen_ws/install/local_setup.bash" 2>/dev/null || echo "uyari: mergen_ws derlenmemis (lokalizasyon modulu calismaz)"
export LC_NUMERIC=C
exec /usr/bin/python3 "$BURASI/kokpit/kokpit.py" "$@"
