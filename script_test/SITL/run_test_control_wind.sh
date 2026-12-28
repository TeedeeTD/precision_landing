#!/usr/bin/env bash
# Standalone SITL Control, Landing Funnel CEP & Descent Speed test WITH crosswind.
# Keeps run_test_control.sh untouched as the no-wind baseline.

set -euo pipefail

RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[0;33m'
CYAN='\033[0;36m'
BOLD='\033[1m'
NC='\033[0m'

log_info()  { echo -e "${CYAN}[INFO]${NC} $*"; }
log_ok()    { echo -e "${GREEN}[OK]${NC} $*"; }
log_warn()  { echo -e "${YELLOW}[WARN]${NC} $*"; }
log_error() { echo -e "${RED}[ERROR]${NC} $*" >&2; }

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PX4_DIR="${PX4_DIR:-$HOME/PX4}"
PRECLAND_WS="${PRECLAND_WS:-$HOME/precision_landing_ws}"
WORLD_NAME="fractal_aruco_landing_wind"
SRC_SDF="${PX4_DIR}/Tools/simulation/gz/worlds/fractal_aruco_landing.sdf"
DST_SDF="${PX4_DIR}/Tools/simulation/gz/worlds/${WORLD_NAME}.sdf"
DELAY_CLEANUP="${DELAY_CLEANUP:-2}"
DELAY_PX4="${DELAY_PX4:-15}"
DELAY_MAVROS="${DELAY_MAVROS:-6}"
MAVROS_WAIT_TIMEOUT="${MAVROS_WAIT_TIMEOUT:-25}"
DELAY_PRECLAND="${DELAY_PRECLAND:-5}"

WIND_SPEED="5"
TRIALS=3
SKIP_RQT=0
USE_TABS=0
DRY_RUN=0
EXTRA_ARGS=()

usage() {
  cat <<EOF
Usage: $(basename "$0") [OPTIONS] [-- <test_control_cep.py args>]

Bai test Control co gio ngang (+X) cho precision_landing (tai su dung test_control_cep.py).

Options:
  --wind <m/s>    Toc do gio ngang 1-20 m/s (mac dinh: 5)
  --trials <N>    So lan bay thu (mac dinh: 3)
  --no-rqt        Khong mo rqt_image_view
  --tabs          Mo cac terminal dang tab (gnome-terminal)
  --dry-run       In ra cac buoc va lenh ma khong thuc thi
  -h, --help      Hien thi huong dan nay

Vi du:
  $(basename "$0") --no-rqt --trials 3 --wind 5
  $(basename "$0") --no-rqt --trials 3 --wind 8 -- --approach-offset-x 2.0
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --wind)
      if [[ $# -lt 2 ]]; then log_error "Thieu toc do gio sau --wind"; exit 1; fi
      WIND_SPEED="$2"; shift 2 ;;
    --trials)
      if [[ $# -lt 2 ]]; then log_error "Thieu so luong sau --trials"; exit 1; fi
      TRIALS="$2"; shift 2 ;;
    --no-rqt) SKIP_RQT=1; shift ;;
    --tabs) USE_TABS=1; shift ;;
    --dry-run) DRY_RUN=1; shift ;;
    -h|--help) usage; exit 0 ;;
    --) shift; EXTRA_ARGS=("$@"); break ;;
    *) log_error "Tham so khong hop le: $1"; usage; exit 1 ;;
  esac
done

if ! python3 -c "v = float('$WIND_SPEED'); assert 1.0 <= v <= 20.0" 2>/dev/null; then
  log_error "Gia tri --wind khong hop le (${WIND_SPEED}). Chap nhan 1-20 m/s."
  exit 1
fi

WIND_FORCE=$(python3 -c "v=float('$WIND_SPEED'); print(f'{0.036*v*v + 0.22*v:.2f}')")
OUT_DIR="${SCRIPT_DIR}/results/control_cep_wind${WIND_SPEED}mps_$(date +%Y%m%d_%H%M%S)"
WIND_LOG="${OUT_DIR}/wind_driver.log"

SESSION_DIR=""
PID_FILE=""
SHUTDOWN_FILE=""
SLEEP_PID=""
WIND_PID=""
CLEANING_UP=0
TERMINAL_CMD=""
SITL_CLEANUP_PATTERN="gz sim|px4|mavros|detect_node|control_node|tracker|lander|offboard_precland|aruco_fractal|rqt_image_view|ros_gz|plan_upload|telemetry_node|sitl_crosswind_driver"

clear_wind_wrench() {
  gz topic -t "/world/${WORLD_NAME}/wrench/clear" -m gz.msgs.Entity \
    -p 'name: "x500_gimbal_0::base_link", type: LINK' >/dev/null 2>&1 || true
}

generate_wind_world() {
  if [[ "$DRY_RUN" -eq 1 ]]; then
    echo -e "${CYAN}[DRY-RUN] Generate world:${NC} ${DST_SDF} (wind=${WIND_SPEED} m/s, F_x=${WIND_FORCE} N)"
    return 0
  fi
  python3 - "$SRC_SDF" "$DST_SDF" "$WORLD_NAME" "$WIND_SPEED" <<'PYEOF'
import sys
src, dst, world_name, v_str = sys.argv[1:5]
v = float(v_str)
s = open(src).read()
s = s.replace('<world name="fractal_aruco_landing">', f'<world name="{world_name}">', 1)
s = s.replace("<enable_wind>false</enable_wind>", "<enable_wind>true</enable_wind>", 1)
vmin, vmax = max(0.8, v - 0.5), v + 0.5
lifetime = max(1.2, min(6.0, 22.0 / max(1.0, v)))
rate = int(min(90, max(25, 20 + v * 3.5)))
plen = min(0.75, max(0.20, 0.18 + v * 0.025))
wind_xml = f"""    <wind>
      <linear_velocity>{v:.2f} 0 0</linear_velocity>
    </wind>

    <!-- Visual luong gio ngang {v:.1f} m/s (+X) bang Particle Emitter -->
    <model name="crosswind_visual">
      <static>true</static>
      <pose>-9.0 -3.5 7.0 0 0 0</pose>
      <link name="emitter_link">
        <particle_emitter name="crosswind_stream" type="box">
          <emitting>true</emitting>
          <size>0.5 15.0 14.0</size>
          <particle_size>{plen:.2f} 0.05 0.05</particle_size>
          <lifetime>{lifetime:.2f}</lifetime>
          <min_velocity>{vmin:.2f}</min_velocity>
          <max_velocity>{vmax:.2f}</max_velocity>
          <scale_rate>0.0</scale_rate>
          <rate>{rate}</rate>
          <material>
            <diffuse>0.85 0.95 1.0 0.7</diffuse>
            <emissive>0.65 0.88 1.0 0.55</emissive>
          </material>
          <color_range_image></color_range_image>
        </particle_emitter>
      </link>
    </model>

"""
s = s.replace("    <spherical_coordinates>", wind_xml + "    <spherical_coordinates>", 1)
open(dst, "w").write(s)
PYEOF
  log_ok "Da tao ${DST_SDF} (wind=${WIND_SPEED} m/s, F_x=${WIND_FORCE} N)."
}

kill_pattern_safe() {
  local pattern="$1" sig="${2:-KILL}" p cmdline
  for p in $(pgrep -f "$pattern" 2>/dev/null || true); do
    if [[ "$p" == "$$" || "$p" == "$PPID" ]]; then continue; fi
    if [[ -r "/proc/$p/cmdline" ]]; then
      cmdline=$(tr '\0' ' ' < "/proc/$p/cmdline" 2>/dev/null || true)
      if [[ "$cmdline" == *"run_test_control_wind"* || "$cmdline" == *"test_control_cep.py"* ]]; then continue; fi
    fi
    kill -"$sig" "$p" 2>/dev/null || true
  done
}

interruptible_sleep() {
  local secs="$1"
  if [[ "$secs" -le 0 ]]; then return 0; fi
  sleep "$secs" &
  SLEEP_PID=$!
  wait "$SLEEP_PID" 2>/dev/null || true
  SLEEP_PID=""
}

cleanup_all() {
  local exit_code="${1:-130}"
  if [[ "$CLEANING_UP" -eq 1 ]]; then return 0; fi
  CLEANING_UP=1
  set +e
  trap - INT TERM

  echo ""
  log_warn "Dang tat wind driver, wrench, terminal con va tien trinh SITL..."
  if [[ -n "$SLEEP_PID" ]]; then kill "$SLEEP_PID" 2>/dev/null || true; SLEEP_PID=""; fi
  if [[ -n "$WIND_PID" ]]; then kill "$WIND_PID" 2>/dev/null || true; WIND_PID=""; fi
  clear_wind_wrench
  if [[ -n "$SHUTDOWN_FILE" ]]; then touch "$SHUTDOWN_FILE" 2>/dev/null || true; fi

  local pids=()
  if [[ -n "$PID_FILE" && -f "$PID_FILE" ]]; then
    while IFS= read -r pid; do
      [[ "$pid" =~ ^[0-9]+$ ]] && pids+=("$pid")
    done < "$PID_FILE"
  fi
  for pid in "${pids[@]}"; do kill -INT -- "-$pid" 2>/dev/null || true; kill -INT "$pid" 2>/dev/null || true; done
  sleep 2
  for pid in "${pids[@]}"; do kill -TERM -- "-$pid" 2>/dev/null || true; kill -HUP "$pid" 2>/dev/null || true; done
  sleep 1
  for pid in "${pids[@]}"; do kill -KILL -- "-$pid" 2>/dev/null || true; kill -KILL "$pid" 2>/dev/null || true; done
  kill_pattern_safe "$SITL_CLEANUP_PATTERN" KILL
  [[ -n "$SESSION_DIR" && -d "$SESSION_DIR" ]] && rm -rf "$SESSION_DIR" 2>/dev/null || true
  log_ok "Da don dep xong."
  exit "$exit_code"
}

detect_terminal() {
  if [[ "$DRY_RUN" -eq 1 ]]; then TERMINAL_CMD="dry-run"; return 0; fi
  for term in gnome-terminal terminator xfce4-terminal konsole xterm; do
    if command -v "$term" >/dev/null 2>&1; then TERMINAL_CMD="$term"; return 0; fi
  done
  log_error "Khong tim thay terminal emulator ho tro."
  exit 1
}

open_terminal() {
  local title="$1" cmd="$2"
  local runner='echo "$$" >> "$3"; printf "\033[1;36m=== %s ===\033[0m\n" "$1"; eval "$2"; rc=$?; if [[ -f "$4" ]]; then exit 0; fi; printf "\n\033[1;33m[%s] exited with code %d. Shell kept open.\033[0m\n" "$1" "$rc"; exec bash'
  if [[ "$DRY_RUN" -eq 1 ]]; then
    echo -e "${CYAN}[DRY-RUN] Open terminal:${NC} ${BOLD}${title}${NC}"
    echo "    $cmd"
    echo ""
    return 0
  fi
  log_info "Mo terminal: ${BOLD}${title}${NC}"
  case "$TERMINAL_CMD" in
    gnome-terminal)
      if [[ "$USE_TABS" -eq 1 ]]; then
        gnome-terminal --tab --title="$title" -- bash -c "$runner" _ "$title" "$cmd" "$PID_FILE" "$SHUTDOWN_FILE"
      else
        gnome-terminal --window --title="$title" -- bash -c "$runner" _ "$title" "$cmd" "$PID_FILE" "$SHUTDOWN_FILE"
      fi ;;
    terminator)
      terminator -T "$title" -e "bash -c $(printf '%q' "$runner") _ $(printf '%q' "$title") $(printf '%q' "$cmd") $(printf '%q' "$PID_FILE") $(printf '%q' "$SHUTDOWN_FILE")" & ;;
    xfce4-terminal)
      xfce4-terminal --title="$title" -x bash -c "$runner" _ "$title" "$cmd" "$PID_FILE" "$SHUTDOWN_FILE" & ;;
    konsole)
      konsole --new-tab -p tabtitle="$title" -e bash -c "$runner" _ "$title" "$cmd" "$PID_FILE" "$SHUTDOWN_FILE" & ;;
    xterm)
      xterm -T "$title" -e bash -c "$runner" _ "$title" "$cmd" "$PID_FILE" "$SHUTDOWN_FILE" & ;;
  esac
}

countdown() {
  local secs="$1" label="$2"
  if [[ "$secs" -le 0 ]]; then return 0; fi
  if [[ "$DRY_RUN" -eq 1 ]]; then echo -e "${YELLOW}[DRY-RUN]${NC} Sleep ${secs}s before ${label}"; return 0; fi
  log_info "Cho ${secs}s truoc khi ${label}..."
  interruptible_sleep "$secs"
}

wait_for_topic_pattern() {
  local topic="$1" pattern="$2" qos_args="$3" label="$4"
  if [[ "$DRY_RUN" -eq 1 ]]; then
    echo -e "${CYAN}[DRY-RUN] Poll ${topic}${NC} (timeout ${MAVROS_WAIT_TIMEOUT}s) -> ${label}"
    echo ""
    return 0
  fi
  log_info "Cho ${label} (${topic}, timeout ${MAVROS_WAIT_TIMEOUT}s)..."
  local start_ts; start_ts=$(date +%s)
  while true; do
    local out=""
    out=$(bash -c "source /opt/ros/humble/setup.bash && source '${PRECLAND_WS}/install/setup.bash' && timeout 3 ros2 topic echo --once ${qos_args} ${topic}" 2>/dev/null || true)
    if echo "$out" | grep -q "$pattern"; then
      log_ok "${label} OK!"
      return 0
    fi
    if (( $(date +%s) - start_ts >= MAVROS_WAIT_TIMEOUT )); then
      log_warn "Qua ${MAVROS_WAIT_TIMEOUT}s chua thay ${label}. Tiep tuc..."
      return 0
    fi
    interruptible_sleep 2
  done
}

start_wind_driver() {
  if [[ "$DRY_RUN" -eq 1 ]]; then
    echo -e "${CYAN}[DRY-RUN] Start wind driver:${NC} F_x=${WIND_FORCE} N on x500_gimbal_0::base_link (ON z>0.5m, OFF z<=0.25m) -> ${WIND_LOG}"
    echo ""
    return 0
  fi
  mkdir -p "$OUT_DIR"
  clear_wind_wrench
  log_info "Bat wind wrench driver (+X, F_x=${WIND_FORCE} N, log: ${WIND_LOG})..."
  bash -c "source /opt/ros/humble/setup.bash && exec python3 -u - '${WORLD_NAME}' '${WIND_FORCE}' <<'PYEOF'
import subprocess, sys, time, rclpy
from datetime import datetime
from geometry_msgs.msg import PoseStamped
from rclpy.qos import qos_profile_sensor_data

world, fx = sys.argv[1], float(sys.argv[2])
rclpy.init()
node = rclpy.create_node('sitl_crosswind_driver')
alt = [0.0]
node.create_subscription(PoseStamped, '/mavros/local_position/pose', lambda m: alt.__setitem__(0, m.pose.position.z), qos_profile_sensor_data)
active = False
def stamp(): return datetime.now().strftime('%H:%M:%S.%f')[:-3]
print(f'[{stamp()}] [WIND INIT] world={world} fx={fx:.2f}N (ON z>0.50m, OFF z<=0.25m)', flush=True)
try:
    while rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.25)
        z = alt[0]
        if z > 0.5 and not active:
            payload = f'entity: {{name: \"x500_gimbal_0::base_link\", type: LINK}}, wrench: {{force: {{x: {fx:.2f}, y: 0.0, z: 0.0}}}}'
            r = subprocess.run(['gz', 'topic', '-t', f'/world/{world}/wrench/persistent', '-m', 'gz.msgs.EntityWrench', '-p', payload],
                               capture_output=True, text=True)
            print(f'[{stamp()}] [WIND ON] z={z:.2f}m fx={fx:.2f}N rc={r.returncode} {r.stderr.strip()}', flush=True)
            active = True
        elif z <= 0.25 and active:
            r = subprocess.run(['gz', 'topic', '-t', f'/world/{world}/wrench/clear', '-m', 'gz.msgs.Entity',
                                '-p', 'name: \"x500_gimbal_0::base_link\", type: LINK'],
                               capture_output=True, text=True)
            print(f'[{stamp()}] [WIND OFF] z={z:.2f}m rc={r.returncode} {r.stderr.strip()}', flush=True)
            active = False
        time.sleep(0.25)
except KeyboardInterrupt:
    pass
finally:
    if active:
        subprocess.run(['gz', 'topic', '-t', f'/world/{world}/wrench/clear', '-m', 'gz.msgs.Entity',
                        '-p', 'name: \"x500_gimbal_0::base_link\", type: LINK'],
                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        print(f'[{stamp()}] [WIND OFF] shutdown clear', flush=True)
PYEOF" > "$WIND_LOG" 2>&1 &
  WIND_PID=$!
}

EXTRA_STR=""
if [[ ${#EXTRA_ARGS[@]} -gt 0 ]]; then
  printf -v EXTRA_STR '%q ' "${EXTRA_ARGS[@]}"
fi
RUN_PY_CMD="source /opt/ros/humble/setup.bash && source \"${PRECLAND_WS}/install/setup.bash\" && python3 \"${SCRIPT_DIR}/test_control_cep.py\" --trials ${TRIALS} --out-dir \"${OUT_DIR}\" ${EXTRA_STR}"

detect_terminal
if [[ "$DRY_RUN" -eq 0 ]]; then
  SESSION_DIR=$(mktemp -d /tmp/sitl_control_wind_session.XXXXXX)
  PID_FILE="${SESSION_DIR}/terminals.pids"
  SHUTDOWN_FILE="${SESSION_DIR}/SHUTDOWN"
  touch "$PID_FILE"
  trap 'cleanup_all 130' INT TERM
fi

echo -e "${BOLD}${GREEN}=== SITL CONTROL & CEP FUNNEL TEST - CROSSWIND ${WIND_SPEED} m/s (F_x=${WIND_FORCE} N, trials=${TRIALS}) ===${NC}"
generate_wind_world

if [[ "$DRY_RUN" -eq 1 ]]; then
  echo -e "${CYAN}[DRY-RUN] Cleanup:${NC} kill_pattern_safe \"$SITL_CLEANUP_PATTERN\" KILL"
else
  log_info "Don tien trinh cu..."
  kill_pattern_safe "$SITL_CLEANUP_PATTERN" KILL
  log_ok "Da don xong."
fi
countdown "$DELAY_CLEANUP" "mo T1 (PX4 SITL wind)"

# T1: PX4 SITL with crosswind world
open_terminal "WIND T1 - PX4 SITL (${WIND_SPEED}m/s)" "cd \"${PX4_DIR}\" && PX4_GZ_WORLD=${WORLD_NAME} PX4_GZ_NO_FOLLOW=1 make px4_sitl gz_x500_gimbal"
countdown "$DELAY_PX4" "mo T2 (MAVROS)"

# T2: MAVROS
open_terminal "WIND T2 - MAVROS" "source /opt/ros/humble/setup.bash && ros2 launch mavros px4.launch fcu_url:=udp://:14540@127.0.0.1:14580"
countdown "$DELAY_MAVROS" "kiem tra MAVROS"
wait_for_topic_pattern "/mavros/state" "connected: true" "--qos-durability transient_local --qos-reliability reliable" "MAVROS connected"

# T3: Full SITL Precland with matching wind world_name
open_terminal "WIND T3 - SITL Precland (${WORLD_NAME})" "source /opt/ros/humble/setup.bash && source \"${PRECLAND_WS}/install/setup.bash\" && ros2 launch precision_landing sitl_precland.launch.py world_name:=${WORLD_NAME}"
countdown "$DELAY_PRECLAND" "chay test_control_cep.py"

if [[ "$SKIP_RQT" -eq 0 ]]; then
  open_terminal "WIND T4 - rqt_image_view" "source /opt/ros/humble/setup.bash && ros2 run rqt_image_view rqt_image_view"
fi

wait_for_topic_pattern "/mavros/home_position/home" "latitude:" "" "PX4 EKF/GPS home"
start_wind_driver

if [[ "$DRY_RUN" -eq 1 ]]; then
  echo -e "${CYAN}[DRY-RUN] Run in foreground:${NC}"
  echo "    $RUN_PY_CMD"
  exit 0
fi

log_info "Bat dau chay test_control_cep.py (wind=${WIND_SPEED} m/s, trials=${TRIALS})..."
set +e
bash -c "$RUN_PY_CMD"
TEST_RC=$?
set -e
log_info "test_control_cep.py ket thuc voi exit code: ${TEST_RC}"
cleanup_all "$TEST_RC"
