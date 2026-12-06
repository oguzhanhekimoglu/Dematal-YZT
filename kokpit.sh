#!/bin/bash
# Demetal-YZT kokpiti: CARLA / Gazebo simulator, arac, surus modu, VSLAM, lokalizasyon, kayit tek pencereden.
# Ayrinti: kokpit/kokpit.py basindaki aciklama ve kokpit/README.md.
BURASI="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/humble/setup.bash
source "$BURASI/carla/ros2_ws/install/local_setup.bash" 2>/dev/null || echo "uyari: carla/ros2_ws derlenmemis (CARLA modulleri calismaz; Gazebo yine calisir)"
source "$BURASI/mergen_ws/install/local_setup.bash" 2>/dev/null || echo "uyari: mergen_ws derlenmemis (Gazebo ve lokalizasyon modulleri calismaz)"
export LC_NUMERIC=C
exec /usr/bin/python3 "$BURASI/kokpit/kokpit.py" "$@"
