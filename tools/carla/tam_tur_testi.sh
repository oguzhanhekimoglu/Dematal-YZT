#!/bin/bash
# Ekransiz CARLA tam tur testi (sim_baslat + calistir.sh + yarisma.launch.py).
#
# Kullanim:
#   tools/carla/tam_tur_testi.sh [--sure 150] [--rota <geojson>] [--test-engeller "<x,y,yaw,tur;...>"] [--algi-kaynagi gt|gercek] [--kayit true|false] [--cikti-klasor <dizin>]
set -u

BURASI="$(cd "$(dirname "$0")" && pwd)"
REPO="$(cd "$BURASI/../.." && pwd)"
VENV_PY="${CARLA_VENV_PY:-$HOME/.venvs/carla/bin/python}"

SURE=150
ROTA="$REPO/carla/ros2_ws/src/demetal_lane/rotalar/ucuncutur.geojson"
TEST_ENGELLER=""
ALGI_KAYNAGI="gt"
KAYIT="true"
KALITE="Dusuk"
TARIH="$(date +%Y%m%d_%H%M%S)"
CIKTI_DIR="$REPO/carla/veri/tam_tur_${TARIH}"

while [ $# -gt 0 ]; do
  case "$1" in
    --sure) SURE="$2"; shift 2 ;;
    --rota) ROTA="$2"; shift 2 ;;
    --test-engeller) TEST_ENGELLER="$2"; shift 2 ;;
    --algi-kaynagi) ALGI_KAYNAGI="$2"; shift 2 ;;
    --kayit) KAYIT="$2"; shift 2 ;;
    --kalite) KALITE="$2"; shift 2 ;;
    --cikti-klasor) CIKTI_DIR="$2"; shift 2 ;;
    -h|--help)
      echo "Kullanim: $0 [--sure 150] [--rota <geojson>] [--test-engeller \"x,y,yaw,tur;...\"] [--algi-kaynagi gt|gercek] [--kayit true|false] [--cikti-klasor <dizin>]"
      exit 0 ;;
    *)
      echo "Bilinmeyen secenek: $1" >&2
      exit 2 ;;
  esac
done

mkdir -p "$CIKTI_DIR"
SIM_LOG="$CIKTI_DIR/sim.log"
KOPRU_LOG="$CIKTI_DIR/kopru.log"
YARISMA_LOG="$CIKTI_DIR/yarisma.log"
OZET_DOSYA="$CIKTI_DIR/ozet.txt"
KAYIT_DIR="$HOME/Desktop/Dematal-YZT-arsiv/kayitlar/yarisma_${TARIH}"
IHLAL_CSV="$CIKTI_DIR/serit_ihlal.csv"

KOPRU_PID=""
YARISMA_PID=""
TEMIZLENDI=0

surec_grubu_bitir() {
  local pid="$1"
  local ad="$2"
  local bekle="${3:-10}"
  [ -z "$pid" ] && return 0
  if kill -0 "$pid" 2>/dev/null; then
    echo "[test] $ad kapatiliyor (SIGINT, pid=$pid)..."
    kill -INT -- -"$pid" 2>/dev/null || kill -INT "$pid" 2>/dev/null || true
    local i=0
    while [ "$i" -lt "$bekle" ]; do
      kill -0 "$pid" 2>/dev/null || break
      sleep 1
      i=$((i + 1))
    done
    if kill -0 "$pid" 2>/dev/null; then
      echo "[test] $ad SIGTERM gonderiliyor..."
      kill -TERM -- -"$pid" 2>/dev/null || kill -TERM "$pid" 2>/dev/null || true
      sleep 2
    fi
  fi
}

yetim_dugumleri_kapat() {
  local sig="$1"
  local pidler
  pidler=$(ps -eo pid=,args= | awk -v self="$$" '
    $1 == self { next }
    /awk/ { next }
    /(mergen_ws\/install|carla\/ros2_ws\/install|ros2 launch mergen_|ros2 bag record|serit_ihlal_olcer|carla_bridge|geojson_goals|planlayici\.py|yerel_planlayici\.py|yol_takip\.py|davranis_agaci|ekf_node|navsat_transform_node|carla_adaptor|sensor_model|imu_bias|wheel_odometry|gps_ofset_kalibrasyon|gps_stamp_fix|gps_heading)/ {
      print $1
    }
  ')
  if [ -n "$pidler" ]; then
    echo "$pidler" | while read -r p; do
      [ -n "$p" ] && kill "-$sig" "$p" 2>/dev/null || true
    done
  fi
}

temizle() {
  [ "$TEMIZLENDI" -eq 1 ] && return 0
  TEMIZLENDI=1

  surec_grubu_bitir "$YARISMA_PID" "yarisma.launch.py" 12
  surec_grubu_bitir "$KOPRU_PID" "carla_bridge" 12

  yetim_dugumleri_kapat TERM
  sleep 2
  yetim_dugumleri_kapat KILL

  echo "[test] CARLA sunucusu durduruluyor (sim_baslat.py --durdur)..."
  "$VENV_PY" "$REPO/carla/sim/sim_baslat.py" --durdur >> "$SIM_LOG" 2>&1 || true
  local i=0
  while [ "$i" -lt 30 ]; do
    ss -ltn | grep -q ":2000 " || break
    sleep 1
    i=$((i + 1))
  done
}

trap temizle EXIT INT TERM

cd "$REPO"
set +u  # ROS setup betikleri tanimsiz degisken okur
source /opt/ros/humble/setup.bash
source "$REPO/mergen_ws/install/setup.bash"
set -u

echo "[test] CARLA ekransiz baslatiliyor (kalite=$KALITE)..."
"$VENV_PY" "$REPO/carla/sim/sim_baslat.py" --ekransiz --kalite "$KALITE" > "$SIM_LOG" 2>&1

echo "[test] CARLA koprusu baslatiliyor (ideal_algi:=true)..."
KOPRU_ARGS=(
  control:=dur
  lane:=false
  sensors:=bee1
  publish_tf:=false
  gnss_sigma:=0.0
  gnss_hz:=10.0
  ideal_algi:=true
)
if [ -n "$TEST_ENGELLER" ]; then
  KOPRU_ARGS+=("test_engeller:=$TEST_ENGELLER")
fi
setsid "$REPO/carla/calistir.sh" "${KOPRU_ARGS[@]}" > "$KOPRU_LOG" 2>&1 < /dev/null &
KOPRU_PID=$!

# Koprunun araci spawn edip senkron moda gecmesini bekle (en fazla 35 s)
i=0
while [ "$i" -lt 35 ]; do
  if ! kill -0 "$KOPRU_PID" 2>/dev/null; then
    echo "[test] HATA: Kopru beklenmedik sekilde kapandi. Log: $KOPRU_LOG" >&2
    exit 1
  fi
  if grep -qE "Senkron mod:|Araç:" "$KOPRU_LOG" 2>/dev/null; then
    break
  fi
  sleep 1
  i=$((i + 1))
done
sleep 2

echo "[test] yarisma.launch.py baslatiliyor (sure=${SURE}s, algi=${ALGI_KAYNAGI}, kayit=${KAYIT})..."
YARISMA_ARGS=(
  sim:=carla
  "geojson:=$ROTA"
  "algi_kaynagi:=$ALGI_KAYNAGI"
  "kayit:=$KAYIT"
  "kayit_klasoru:=$KAYIT_DIR"
  "serit_ihlal_csv:=$IHLAL_CSV"
  ideal_algi:=true
  "test_engeller:=$TEST_ENGELLER"
)
setsid ros2 launch mergen_davranis yarisma.launch.py "${YARISMA_ARGS[@]}" > "$YARISMA_LOG" 2>&1 < /dev/null &
YARISMA_PID=$!

gecen=0
while [ "$gecen" -lt "$SURE" ]; do
  if ! kill -0 "$YARISMA_PID" 2>/dev/null; then
    echo "[test] yarisma.launch.py erken kapandi (t=${gecen}s)."
    break
  fi
  if grep -qE "Park tamamlandi:|Park zaman asimi" "$YARISMA_LOG" 2>/dev/null; then
    echo "[test] Park sonucu algilandi (t=${gecen}s); 3 s sonra kapatiliyor..."
    sleep 3
    break
  fi
  sleep 2
  gecen=$((gecen + 2))
done

temizle

# Ozet raporu uret
GOREVLER="$(grep -E "Gorev tamamlandi:|Gorev kacirildi" "$YARISMA_LOG" 2>/dev/null || true)"
[ -z "$GOREVLER" ] && GOREVLER="(gorev kaydi yok)"

PARK_SONUCU="$(grep -E "Park tamamlandi:|Park zaman asimi" "$YARISMA_LOG" 2>/dev/null | tail -n 1 || true)"
[ -z "$PARK_SONUCU" ] && PARK_SONUCU="(park sonucu yok)"

IHLAL_OZET="$(grep "Serit ihlali ozeti:" "$YARISMA_LOG" 2>/dev/null | tail -n 1 || true)"
if [ -n "$IHLAL_OZET" ]; then
  IHLAL_SAYISI="$(echo "$IHLAL_OZET" | sed -n 's/.*sayi=\([0-9]*\).*/\1/p')"
elif [ -f "$IHLAL_CSV" ]; then
  IHLAL_SAYISI="$(tail -n 1 "$IHLAL_CSV" | awk -F, '{print $3}')"
  IHLAL_OZET="csv_son_satir (sayi=${IHLAL_SAYISI})"
else
  IHLAL_SAYISI="bilinmiyor"
  IHLAL_OZET="(serit ihlal ozeti bulunamadi)"
fi

TAKILMA_SON="$(grep -oE "takilma_sayisi=[0-9]+" "$YARISMA_LOG" 2>/dev/null | tail -n 1 | cut -d= -f2 || true)"
[ -z "$TAKILMA_SON" ] && TAKILMA_SON="0"

{
  echo "=== TAM TUR TEST OZETI ($TARIH) ==="
  echo "Rota: $ROTA"
  echo "Algi kaynagi: $ALGI_KAYNAGI"
  echo "Test engeller: ${TEST_ENGELLER:-yok}"
  echo "Kayit klasoru: $([ "$KAYIT" = "true" ] && echo "$KAYIT_DIR" || echo "kapali")"
  echo "Serit ihlal CSV: $IHLAL_CSV"
  echo "Serit ihlal sayisi: ${IHLAL_SAYISI:-0} ($IHLAL_OZET)"
  echo "Takilma sayisi: $TAKILMA_SON"
  echo "Park sonucu: $PARK_SONUCU"
  echo "--- Gorev sonuclari ---"
  echo "$GOREVLER"
  echo "--- Loglar ---"
  echo "Sim:     $SIM_LOG"
  echo "Kopru:   $KOPRU_LOG"
  echo "Yarisma: $YARISMA_LOG"
} | tee "$OZET_DOSYA"
