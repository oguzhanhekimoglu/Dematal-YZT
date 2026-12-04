#!/usr/bin/env bash
# mergen-01 engelden kacinma, ROS 2 HUMBLE ya da IRON + Gazebo Classic 11 (Ubuntu 22.04), Docker'da.
# Dagitim DAGITIM ortam degiskeniyle secilir (varsayilan humble):  DAGITIM=iron ./calistir.sh
# Kod mergen-01'den DEGISTIRILMEDEN kopyalandi.
#
#   ./calistir.sh                         # w2_cone_slalom, Gazebo penceresiyle
#   ./calistir.sh w8_pedestrian           # baska dunya (worlds/ altindakiler)
#   ./calistir.sh w4_lane_block headless  # pencere yok (hizli test)
#   ./calistir.sh w2_cone_slalom rviz     # Gazebo + RViz
#   ./calistir.sh kabuk                   # konteynerde terminal (calisiyorsa ona baglanir)
#   ./calistir.sh test                    # birim testleri (Gazebo'suz)
#   ./calistir.sh derle                   # sadece colcon build
#
# Ilk calistirmada Docker imaji kurulur (~5 dk). Docker grubunda degilsen: sg docker -c "./calistir.sh"
set -euo pipefail
cd "$(dirname "$(readlink -f "$0")")"
DIR="$PWD"
DAGITIM="${DAGITIM:-humble}"
IMAJ=mergen-klasik-$DAGITIM
AD=mergen-klasik-$DAGITIM

ARG1="${1:-w2_cone_slalom}"
MOD="${2:-gui}"

if ! docker image inspect "$IMAJ" >/dev/null 2>&1; then
  echo "==> Docker imaji yok, kuruluyor (ilk sefer, birkac dakika)"
  docker build --build-arg DAGITIM="$DAGITIM" -t "$IMAJ" docker/
fi

# Calisan konteynere ikinci terminal
if [ "$ARG1" = "kabuk" ] && docker ps -q -f name="^${AD}$" | grep -q .; then
  exec docker exec -it "$AD" bash
fi

# Ayni adla calisan konteyner varsa ikincisini acma; kapanmakta olani bekle
if docker ps -q -f name="^${AD}$" | grep -q .; then
  echo "HATA: $AD zaten calisiyor. Ikinci terminal icin: ./calistir.sh kabuk  (kapatmak: docker stop $AD)"; exit 1
fi
for _ in $(seq 1 20); do docker ps -aq -f name="^${AD}$" | grep -q . || break; sleep 0.5; done

# Pencereler (Gazebo, RViz) masaustunde acilsin: yalniz bu kullaniciya X izni
xhost +SI:localuser:"$(id -un)" >/dev/null 2>&1 || echo "UYARI: xhost calismadi, pencere acilmayabilir"

RENDER_GID=$(getent group render | cut -d: -f3 || true)
DOCKER_ARGS=(
  --rm --name "$AD"
  --net=host --ipc=host                  # ROS 2 kesfi icin (domain 42, yalniz localhost)
  --user "$(id -u):$(id -g)" -e HOME=/home/ubuntu
  --device /dev/dri --group-add video ${RENDER_GID:+--group-add "$RENDER_GID"}   # Intel GPU (Mesa)
  -e DISPLAY="$DISPLAY" -v /tmp/.X11-unix:/tmp/.X11-unix:ro
  -v "$DIR":/ws -w /ws
)
[ -t 0 ] && DOCKER_ARGS+=(-it)

ORTAM="source /opt/ros/$DAGITIM/setup.bash"
DERLE='cd /ws/ros2_ws && colcon build --symlink-install 2>&1 | tail -3 && source install/setup.bash && cd /ws'

case "$ARG1" in
  kabuk) exec docker run "${DOCKER_ARGS[@]}" "$IMAJ" bash ;;
  test)  exec docker run "${DOCKER_ARGS[@]}" "$IMAJ" bash -c \
           "$ORTAM && cd ros2_ws/src/mergen_avoidance && python3 test/run_tests.py" ;;
  derle) exec docker run "${DOCKER_ARGS[@]}" "$IMAJ" bash -c "$ORTAM && $DERLE" ;;
esac

case "$MOD" in
  gui)      L="gui:=true rviz:=false" ;;
  rviz)     L="gui:=true rviz:=true" ;;
  viz)      L="gui:=false rviz:=true" ;;
  headless) L="gui:=false rviz:=false" ;;
  *) echo "bilinmeyen mod: $MOD (gui | rviz | viz | headless)"; exit 1 ;;
esac
mkdir -p "$DIR/sonuclar"
echo "==> $DAGITIM konteyneri (Gazebo Classic): dunya $ARG1, mod $MOD  (Ctrl-C ile kapat)"
exec docker run "${DOCKER_ARGS[@]}" "$IMAJ" bash -c \
  "$ORTAM && $DERLE && ros2 launch mergen_avoidance avoid.launch.py world:=$ARG1 $L output_dir:=/ws/sonuclar ${EK_ARGS:-}"
