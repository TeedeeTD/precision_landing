#!/usr/bin/env bash
# Automated standalone SITL detection test launcher.
# Launches PX4 SITL + MAVROS + camera bridges + detect_node (NO control_node),
# then runs test_detect.py in the foreground (11.0m -> 0.5m, step 0.5m, hold 3s, 1 image/altitude).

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
PAD_X="${PAD_X:-4.0}"
PAD_Y="${PAD_Y:--3.5}"
PAD_Z="${PAD_Z:-0.172}"
DELAY_CLEANUP="${DELAY_CLEANUP:-2}"
DELAY_PX4="${DELAY_PX4:-15}"
DELAY_MAVROS="${DELAY_MAVROS:-6}"
MAVROS_WAIT_TIMEOUT="${MAVROS_WAIT_TIMEOUT:-25}"
DELAY_TRACKER="${DELAY_TRACKER:-5}"

WORLD_NAME="${WORLD_NAME:-fractal_aruco_landing}"
RECORD_VIDEO=""
ATTACH_ONLY=0
SKIP_CLEANUP=0
SKIP_RQT=0
USE_TABS=0
DRY_RUN=0
EXTRA_ARGS=()

usage() {
  cat <<EOF
Usage: $(basename "$0") [OPTIONS] [-- <test_detect.py args>]

Bai test don le: Detect marker theo tung do cao (11.0m -> 0.5m, buoc 0.5m, dung 3s, chup 1 anh).

Options:
  --world <name>          Ten world Gazebo (mac dinh: fractal_aruco_landing)
  --record-video <path>   Ghi video /gimbal_camera vao file mp4 (chi thu du lieu, khong chay detect_node)
  --attach        Chay test_detect.py truc tiep tren SITL + MAVROS + tracker dang chay
  --no-cleanup    Bo qua buoc don tien trinh cu
  --no-rqt        Khong mo rqt_image_view
  --tabs          Mo cac terminal dang tab (gnome-terminal)
  --dry-run       In ra cac buoc va lenh ma khong thuc thi
  -h, --help      Hien thi huong dan nay

Vi du:
  $(basename "$0")
  $(basename "$0") --tabs --no-rqt -- --hold-sec 5 --step 1.0
  $(basename "$0") --attach -- --start-alt 5.0 --end-alt 1.0
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --world)
      if [[ $# -lt 2 ]]; then log_error "Thieu ten world sau --world"; exit 1; fi
      WORLD_NAME="$2"; shift 2 ;;
    --record-video)
      if [[ $# -lt 2 ]]; then log_error "Thieu duong dan video sau --record-video"; exit 1; fi
      RECORD_VIDEO="$2"; shift 2 ;;
    --attach) ATTACH_ONLY=1; shift ;;
    --no-cleanup) SKIP_CLEANUP=1; shift ;;
    --no-rqt) SKIP_RQT=1; shift ;;
    --tabs) USE_TABS=1; shift ;;
    --dry-run) DRY_RUN=1; shift ;;
    -h|--help) usage; exit 0 ;;
    --) shift; EXTRA_ARGS=("$@"); break ;;
    *) log_error "Tham so khong hop le: $1"; usage; exit 1 ;;
  esac
done

SESSION_DIR=""
PID_FILE=""
SHUTDOWN_FILE=""
SLEEP_PID=""
CLEANING_UP=0
TERMINAL_CMD=""
SITL_CLEANUP_PATTERN="gz sim|px4|mavros|detect_node|control_node|tracker|lander|offboard_precland|aruco_fractal|rqt_image_view|ros_gz|plan_upload|telemetry_node"

kill_pattern_safe() {
  local pattern="$1"
  local sig="${2:-KILL}"
  local p cmdline
  for p in $(pgrep -f "$pattern" 2>/dev/null || true); do
    if [[ "$p" == "$$" || "$p" == "$PPID" ]]; then continue; fi
    if [[ -r "/proc/$p/cmdline" ]]; then
      cmdline=$(tr '\0' ' ' < "/proc/$p/cmdline" 2>/dev/null || true)
      if [[ "$cmdline" == *"run_test_detect"* || "$cmdline" == *"test_detect.py"* ]]; then continue; fi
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
  log_warn "Dang tat cac terminal con va tien trinh SITL..."
  if [[ -n "$SLEEP_PID" ]]; then kill "$SLEEP_PID" 2>/dev/null || true; SLEEP_PID=""; fi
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
  local title="$1"
  local cmd="$2"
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

EXTRA_STR=""
if [[ ${#EXTRA_ARGS[@]} -gt 0 ]]; then
  printf -v EXTRA_STR '%q ' "${EXTRA_ARGS[@]}"
fi
RECORD_STR=""
if [[ -n "$RECORD_VIDEO" ]]; then
  printf -v RECORD_STR -- '--record-video %q --record-only ' "$RECORD_VIDEO"
fi
RUN_PY_CMD="source /opt/ros/humble/setup.bash && source \"${PRECLAND_WS}/install/setup.bash\" && python3 \"${SCRIPT_DIR}/test_detect.py\" --pad-x ${PAD_X} --pad-y ${PAD_Y} --pad-z ${PAD_Z} ${RECORD_STR}${EXTRA_STR}"

if [[ "$ATTACH_ONLY" -eq 1 ]]; then
  echo -e "${BOLD}${GREEN}=== CHAY DETECT TEST (ATTACH MODE) ===${NC}"
  if [[ "$DRY_RUN" -eq 1 ]]; then
    echo -e "${CYAN}[DRY-RUN]${NC} $RUN_PY_CMD"
    exit 0
  fi
  bash -c "$RUN_PY_CMD"
  exit $?
fi

detect_terminal
if [[ "$DRY_RUN" -eq 0 ]]; then
  SESSION_DIR=$(mktemp -d /tmp/sitl_detect_session.XXXXXX)
  PID_FILE="${SESSION_DIR}/terminals.pids"
  SHUTDOWN_FILE="${SESSION_DIR}/SHUTDOWN"
  touch "$PID_FILE"
  trap 'cleanup_all 130' INT TERM
fi

echo -e "${BOLD}${GREEN}=== STANDALONE SITL DETECT TEST (11.0m -> 0.5m, step 0.5m, hold 3s) ===${NC}"

if [[ "$SKIP_CLEANUP" -eq 0 ]]; then
  if [[ "$DRY_RUN" -eq 1 ]]; then
    echo -e "${CYAN}[DRY-RUN] Cleanup:${NC} kill_pattern_safe \"$SITL_CLEANUP_PATTERN\" KILL"
  else
    log_info "Don tien trinh cu..."
    kill_pattern_safe "$SITL_CLEANUP_PATTERN" KILL
    log_ok "Da don xong."
  fi
  countdown "$DELAY_CLEANUP" "mo T1 (PX4 SITL)"
fi

# T1: PX4 SITL
open_terminal "DETECT T1 - PX4 SITL" "cd \"${PX4_DIR}\" && PX4_GZ_WORLD=${WORLD_NAME} PX4_GZ_NO_FOLLOW=1 make px4_sitl gz_x500_gimbal"
countdown "$DELAY_PX4" "mo T2 (MAVROS)"

# T2: MAVROS
open_terminal "DETECT T2 - MAVROS" "source /opt/ros/humble/setup.bash && ros2 launch mavros px4.launch fcu_url:=udp://:14540@127.0.0.1:14580"
countdown "$DELAY_MAVROS" "kiem tra MAVROS"
wait_for_topic_pattern "/mavros/state" "connected: true" "--qos-durability transient_local --qos-reliability reliable" "MAVROS connected"

# T3: Camera bridges (+ detect_node unless recording video only)
CFG_PARAMS="${PRECLAND_WS}/install/precision_landing/share/precision_landing/config/detect_params.yaml"
CFG_MARKER="${PRECLAND_WS}/install/precision_landing/share/precision_landing/config/custom_fractal.yml"
CMD_T3="source /opt/ros/humble/setup.bash && source \"${PRECLAND_WS}/install/setup.bash\"; \
ros2 run ros_gz_bridge parameter_bridge /clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock & \
ros2 run ros_gz_image image_bridge /world/${WORLD_NAME}/model/x500_gimbal_0/link/camera_link/sensor/camera/image --ros-args -p use_sim_time:=true -r /world/${WORLD_NAME}/model/x500_gimbal_0/link/camera_link/sensor/camera/image:=/gimbal_camera & \
ros2 run ros_gz_bridge parameter_bridge /world/${WORLD_NAME}/model/x500_gimbal_0/link/camera_link/sensor/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo --ros-args -p use_sim_time:=true -r /world/${WORLD_NAME}/model/x500_gimbal_0/link/camera_link/sensor/camera/camera_info:=/gimbal_camera/camera_info"
if [[ -n "$RECORD_VIDEO" ]]; then
  CMD_T3="${CMD_T3}; wait"
  T3_TITLE="DETECT T3 - Bridges Only (${WORLD_NAME})"
else
  CMD_T3="${CMD_T3} & ros2 run precision_landing detect_node --ros-args --params-file \"${CFG_PARAMS}\" -p marker_configuration:=\"${CFG_MARKER}\" -p use_sim_time:=true -r image_input_topic:=/gimbal_camera -r camera_info_topic:=/gimbal_camera/camera_info -r image_output_topic:=/landing/annotated_image -r target_output_topic:=/landing/target_camera -r proc_time_topic:=/landing/proc_time_ms"
  T3_TITLE="DETECT T3 - Bridges + detect_node (No Control)"
fi
open_terminal "$T3_TITLE" "$CMD_T3"
countdown "$DELAY_TRACKER" "chay test_detect.py"

if [[ "$SKIP_RQT" -eq 0 ]]; then
  open_terminal "DETECT T4 - rqt_image_view" "source /opt/ros/humble/setup.bash && ros2 run rqt_image_view rqt_image_view"
fi

wait_for_topic_pattern "/mavros/home_position/home" "latitude:" "" "PX4 EKF/GPS home"
if [[ -n "$RECORD_VIDEO" ]]; then
  wait_for_topic_pattern "/gimbal_camera" "encoding:" "--qos-reliability best_effort" "gimbal_camera"
else
  wait_for_topic_pattern "/landing/target_camera" "tag_id:" "" "detect_node"
fi

if [[ "$DRY_RUN" -eq 1 ]]; then
  echo -e "${CYAN}[DRY-RUN] Run in foreground:${NC}"
  echo "    $RUN_PY_CMD"
  exit 0
fi

log_info "Bat dau chay test_detect.py..."
set +e
bash -c "$RUN_PY_CMD"
TEST_RC=$?
set -e
log_info "test_detect.py ket thuc voi exit code: ${TEST_RC}"
cleanup_all "$TEST_RC"
