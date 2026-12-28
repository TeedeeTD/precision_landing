#!/usr/bin/env bash
# Automated sequential SITL test launcher for precision_landing (README.md:L539-L604)
# Launches Step 0 (QGroundControl) followed by Terminals 1-6 with configurable delays.

set -euo pipefail

# ── Colors ────────────────────────────────────────────────────────────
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

# ── Configurable Defaults (override via environment variables) ────────
QGC_PATH="${QGC_PATH:-}"
PX4_DIR="${PX4_DIR:-$HOME/PX4}"
PRECLAND_WS="${PRECLAND_WS:-$HOME/precision_landing_ws}"
TELEMETRY_WS="${TELEMETRY_WS:-$HOME/UAV_PNKX}"
DRONE_ID="${DRONE_ID:-d1}"

DELAY_CLEANUP="${DELAY_CLEANUP:-2}"
DELAY_QGC="${DELAY_QGC:-5}"
QGC_WAIT_TIMEOUT="${QGC_WAIT_TIMEOUT:-15}"
DELAY_PX4="${DELAY_PX4:-15}"
DELAY_MAVROS="${DELAY_MAVROS:-6}"
MAVROS_WAIT_TIMEOUT="${MAVROS_WAIT_TIMEOUT:-25}"
ARM_WAIT_TIMEOUT="${ARM_WAIT_TIMEOUT:-20}"
DELAY_PRECLAND="${DELAY_PRECLAND:-5}"
DELAY_RQT="${DELAY_RQT:-3}"
DELAY_TELEMETRY="${DELAY_TELEMETRY:-5}"

# ── Session Tracking State ────────────────────────────────────────────
SESSION_DIR=""
PID_FILE=""
SHUTDOWN_FILE=""
QGC_PID=""
QGC_LAUNCHED_BY_US=0
SLEEP_PID=""
CLEANING_UP=0

# ── CLI Flags ─────────────────────────────────────────────────────────
SKIP_QGC=0
SKIP_CLEANUP=0
SKIP_MISSION=0
SKIP_WAIT_MAVROS=0
USE_TABS=0
DRY_RUN=0
NO_KEEP_ALIVE=0

usage() {
  cat <<EOF
Usage: $(basename "$0") [OPTIONS]

Chay tu dong tuan tu test SITL precision_landing (Step 0: QGroundControl + Terminals 1-6).

Options:
  --qgc <path>       Duong dan toi QGroundControl AppImage hoac binary
  --no-qgc           Bo qua buoc 0 (mo QGroundControl)
  --no-cleanup       Bo qua buoc don tien trinh cu (pkill)
  --no-mission       Bo qua Terminal 5 & 6 (plan_upload + service call mission_upload)
  --no-wait-mavros   Khong poll /mavros/state de cho connected: true
  --no-keep-alive    Thoat script ngay sau khi mo Terminal 6 (khong giu de bat Ctrl+C)
  --tabs             Mo Terminals 1-6 dang tab (chi ho tro gnome-terminal) thay vi cua so rieng
  --dry-run          In ra tung buoc, do tre va lenh ma khong thuc thi
  -h, --help         Hien thi huong dan nay

Environment variable overrides:
  QGC_PATH             (default: auto-detect)
  PX4_DIR              (default: \$HOME/PX4)
  PRECLAND_WS          (default: \$HOME/precision_landing_ws)
  TELEMETRY_WS         (default: \$HOME/UAV_PNKX)
  DRONE_ID             (default: d1)
  DELAY_CLEANUP        (default: 2s)
  DELAY_QGC            (default: 5s)
  QGC_WAIT_TIMEOUT     (default: 15s)
  DELAY_PX4            (default: 15s)
  DELAY_MAVROS         (default: 6s)
  MAVROS_WAIT_TIMEOUT  (default: 25s)
  DELAY_PRECLAND       (default: 5s)
  DELAY_RQT            (default: 3s)
  DELAY_TELEMETRY      (default: 5s)

Example:
  $(basename "$0") --tabs --qgc ~/Downloads/QGroundControl.AppImage
  DELAY_PX4=20 $(basename "$0") --no-mission
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --qgc)
      if [[ $# -lt 2 ]]; then
        log_error "Thieu duong dan sau --qgc"
        exit 1
      fi
      QGC_PATH="$2"
      shift 2
      ;;
    --no-qgc)
      SKIP_QGC=1
      shift
      ;;
    --no-cleanup)
      SKIP_CLEANUP=1
      shift
      ;;
    --no-mission)
      SKIP_MISSION=1
      shift
      ;;
    --no-wait-mavros)
      SKIP_WAIT_MAVROS=1
      shift
      ;;
    --no-keep-alive)
      NO_KEEP_ALIVE=1
      shift
      ;;
    --tabs)
      USE_TABS=1
      shift
      ;;
    --dry-run)
      DRY_RUN=1
      shift
      ;;
    -h|--help)
      usage
      exit 0
      ;;
    *)
      log_error "Tham so khong hop le: $1"
      usage
      exit 1
      ;;
  esac
done

# ── Helpers ───────────────────────────────────────────────────────────
TERMINAL_CMD=""
SITL_CLEANUP_PATTERN="gz sim|px4|mavros|detect_node|control_node|tracker|lander|offboard_precland|aruco_fractal|rqt_image_view|ros_gz|plan_upload|telemetry_node"

kill_pattern_safe() {
  local pattern="$1"
  local sig="${2:-KILL}"
  local p cmdline
  for p in $(pgrep -f "$pattern" 2>/dev/null || true); do
    if [[ "$p" == "$$" || "$p" == "$PPID" ]]; then
      continue
    fi
    if [[ -r "/proc/$p/cmdline" ]]; then
      cmdline=$(tr '\0' ' ' < "/proc/$p/cmdline" 2>/dev/null || true)
      if [[ "$cmdline" == *"run_sitl_test"* ]]; then
        continue
      fi
    fi
    kill -"$sig" "$p" 2>/dev/null || true
  done
}

find_qgc_pids() {
  local p cmdline
  for p in $(pgrep -f -i "QGroundControl" 2>/dev/null || true); do
    if [[ "$p" == "$$" || "$p" == "$PPID" ]]; then
      continue
    fi
    if [[ -r "/proc/$p/cmdline" ]]; then
      cmdline=$(tr '\0' ' ' < "/proc/$p/cmdline" 2>/dev/null || true)
      if [[ "$cmdline" == *"run_sitl_test"* ]]; then
        continue
      fi
    fi
    echo "$p"
  done
}

interruptible_sleep() {
  local secs="$1"
  if [[ "$secs" -le 0 ]]; then
    return 0
  fi
  sleep "$secs" &
  SLEEP_PID=$!
  wait "$SLEEP_PID" 2>/dev/null || true
  SLEEP_PID=""
}

cleanup_all() {
  local exit_code="${1:-130}"
  if [[ "$CLEANING_UP" -eq 1 ]]; then
    return 0
  fi
  CLEANING_UP=1
  set +e
  trap - INT TERM

  echo ""
  log_warn "Dang tat TOAN BO terminal con, QGroundControl va tien trinh SITL..."

  if [[ -n "$SLEEP_PID" ]]; then
    kill "$SLEEP_PID" 2>/dev/null || true
    SLEEP_PID=""
  fi

  # Signal all terminal runners to exit cleanly instead of falling into exec bash
  if [[ -n "$SHUTDOWN_FILE" ]]; then
    touch "$SHUTDOWN_FILE" 2>/dev/null || true
  fi

  local pids=()
  if [[ -n "$PID_FILE" && -f "$PID_FILE" ]]; then
    while IFS= read -r pid; do
      if [[ "$pid" =~ ^[0-9]+$ ]]; then
        pids+=("$pid")
      fi
    done < "$PID_FILE"
  fi

  # Phase 1: Graceful SIGINT (Ctrl+C) to each terminal's process group
  for pid in "${pids[@]}"; do
    kill -INT -- "-$pid" 2>/dev/null || true
    kill -INT "$pid" 2>/dev/null || true
  done

  if [[ "$QGC_LAUNCHED_BY_US" -eq 1 ]]; then
    if [[ -n "$QGC_PID" ]]; then
      kill -TERM -- "-$QGC_PID" 2>/dev/null || true
      kill -TERM "$QGC_PID" 2>/dev/null || true
    fi
    local qp
    for qp in $(find_qgc_pids); do
      kill -TERM "$qp" 2>/dev/null || true
    done
  fi

  sleep 2

  # Phase 2: SIGTERM + SIGHUP to close idle shells / remaining child processes
  for pid in "${pids[@]}"; do
    kill -TERM -- "-$pid" 2>/dev/null || true
    kill -HUP "$pid" 2>/dev/null || true
  done

  sleep 1

  # Phase 3: SIGKILL fallback for any stragglers
  for pid in "${pids[@]}"; do
    kill -KILL -- "-$pid" 2>/dev/null || true
    kill -KILL "$pid" 2>/dev/null || true
  done

  kill_pattern_safe "$SITL_CLEANUP_PATTERN" KILL

  if [[ "$QGC_LAUNCHED_BY_US" -eq 1 ]]; then
    if [[ -n "$QGC_PID" ]]; then
      kill -KILL -- "-$QGC_PID" 2>/dev/null || true
      kill -KILL "$QGC_PID" 2>/dev/null || true
    fi
    local qp
    for qp in $(find_qgc_pids); do
      kill -KILL "$qp" 2>/dev/null || true
    done
  fi

  if [[ -n "$SESSION_DIR" && -d "$SESSION_DIR" ]]; then
    rm -rf "$SESSION_DIR" 2>/dev/null || true
  fi

  log_ok "Da tat xong toan bo tien trinh."
  exit "$exit_code"
}

detect_terminal() {
  if [[ "$DRY_RUN" -eq 1 ]]; then
    TERMINAL_CMD="dry-run"
    return 0
  fi

  local candidates=(gnome-terminal terminator xfce4-terminal konsole xterm)
  for term in "${candidates[@]}"; do
    if command -v "$term" >/dev/null 2>&1; then
      TERMINAL_CMD="$term"
      log_info "Su dung terminal emulator: ${BOLD}${TERMINAL_CMD}${NC}"
      return 0
    fi
  done

  log_error "Khong tim thay terminal emulator ho tro (gnome-terminal, terminator, xfce4-terminal, konsole, xterm)."
  exit 1
}

countdown() {
  local seconds="$1"
  local next_label="$2"
  if [[ "$seconds" -le 0 ]]; then
    return 0
  fi
  if [[ "$DRY_RUN" -eq 1 ]]; then
    echo -e "${YELLOW}[DRY-RUN]${NC} Sleep ${seconds}s before ${next_label}"
    return 0
  fi
  log_info "Cho ${seconds}s truoc khi ${next_label}..."
  interruptible_sleep "$seconds"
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
      fi
      ;;
    terminator)
      terminator -T "$title" -e "bash -c $(printf '%q' "$runner") _ $(printf '%q' "$title") $(printf '%q' "$cmd") $(printf '%q' "$PID_FILE") $(printf '%q' "$SHUTDOWN_FILE")" &
      ;;
    xfce4-terminal)
      xfce4-terminal --title="$title" -x bash -c "$runner" _ "$title" "$cmd" "$PID_FILE" "$SHUTDOWN_FILE" &
      ;;
    konsole)
      konsole --new-tab -p tabtitle="$title" -e bash -c "$runner" _ "$title" "$cmd" "$PID_FILE" "$SHUTDOWN_FILE" &
      ;;
    xterm)
      xterm -T "$title" -e bash -c "$runner" _ "$title" "$cmd" "$PID_FILE" "$SHUTDOWN_FILE" &
      ;;
  esac
}

find_qgc() {
  if [[ -n "$QGC_PATH" ]]; then
    if [[ -e "$QGC_PATH" ]]; then
      echo "$QGC_PATH"
      return 0
    fi
    return 1
  fi

  if command -v QGroundControl >/dev/null 2>&1; then
    command -v QGroundControl
    return 0
  fi
  if command -v qgroundcontrol >/dev/null 2>&1; then
    command -v qgroundcontrol
    return 0
  fi

  local old_nullglob
  old_nullglob=$(shopt -p nullglob || true)
  shopt -s nullglob

  local candidates=(
    "$HOME"/QGroundControl*.AppImage
    "$HOME"/Downloads/QGroundControl*.AppImage
    "$HOME"/Desktop/QGroundControl*.AppImage
    "$HOME"/Applications/QGroundControl*.AppImage
    /opt/QGroundControl*.AppImage
    /opt/qgroundcontrol/QGroundControl*
    /usr/local/bin/QGroundControl*
  )

  eval "$old_nullglob"

  local candidate
  # Pass 1: prefer already-executable files
  for candidate in "${candidates[@]}"; do
    if [[ -f "$candidate" && -x "$candidate" ]]; then
      echo "$candidate"
      return 0
    fi
  done
  # Pass 2: fall back to regular files (auto chmod +x in launch_qgc)
  for candidate in "${candidates[@]}"; do
    if [[ -f "$candidate" ]]; then
      echo "$candidate"
      return 0
    fi
  done

  if command -v flatpak >/dev/null 2>&1 && flatpak info org.mavlink.qgroundcontrol >/dev/null 2>&1; then
    echo "FLATPAK:org.mavlink.qgroundcontrol"
    return 0
  fi

  return 1
}

qgc_is_alive() {
  if [[ -n "$QGC_PID" ]] && kill -0 "$QGC_PID" 2>/dev/null; then
    return 0
  fi
  if [[ -n "$(find_qgc_pids)" ]]; then
    return 0
  fi
  return 1
}

launch_qgc() {
  echo -e "${BOLD}${GREEN}--- Buoc 0: Mo QGroundControl ---${NC}"

  if [[ "$DRY_RUN" -eq 1 ]]; then
    local dry_qgc
    if dry_qgc=$(find_qgc); then
      echo -e "${CYAN}[DRY-RUN] Launch QGroundControl:${NC} ${dry_qgc}"
    else
      echo -e "${YELLOW}[DRY-RUN] QGroundControl chua duoc tim thay tu dong (co the truyen --qgc /path/to/QGroundControl.AppImage)${NC}"
    fi
    echo ""
    return 0
  fi

  local existing_pids
  existing_pids=$(find_qgc_pids)
  if [[ -n "$existing_pids" ]]; then
    log_ok "QGroundControl da dang chay (PID: $(echo "$existing_pids" | tr '\n' ' ')), bo qua khoi dong lai."
    return 0
  fi

  local qgc_bin=""
  if ! qgc_bin=$(find_qgc); then
    log_error "Khong tim thay QGroundControl tu dong!"
    log_error "Hay truyen --qgc /path/to/QGroundControl.AppImage, dat QGC_PATH=..., hoac dung --no-qgc de bo qua."
    cleanup_all 1
  fi

  local qgc_log="/tmp/qgc_sitl_test.log"
  : > "$qgc_log"

  if [[ "$qgc_bin" == FLATPAK:* ]]; then
    local app_id="${qgc_bin#FLATPAK:}"
    log_info "Khoi dong QGroundControl qua Flatpak (${app_id})..."
    setsid flatpak run "$app_id" >"$qgc_log" 2>&1 </dev/null &
    QGC_PID=$!
    QGC_LAUNCHED_BY_US=1
  else
    if [[ ! -x "$qgc_bin" ]]; then
      log_info "Cap quyen thuc thi (chmod +x) cho: ${qgc_bin}"
      if ! chmod +x "$qgc_bin"; then
        log_error "Khong the cap quyen thuc thi cho: ${qgc_bin}"
        cleanup_all 1
      fi
    fi
    log_info "Khoi dong QGroundControl: ${qgc_bin}"
    setsid "$qgc_bin" >"$qgc_log" 2>&1 </dev/null &
    QGC_PID=$!
    QGC_LAUNCHED_BY_US=1
  fi

  interruptible_sleep 2

  if ! qgc_is_alive; then
    if [[ "$qgc_bin" != FLATPAK:* ]] && grep -qi "fuse" "$qgc_log" 2>/dev/null; then
      log_warn "QGroundControl gap loi FUSE, thu lai voi --appimage-extract-and-run..."
      : > "$qgc_log"
      setsid "$qgc_bin" --appimage-extract-and-run >"$qgc_log" 2>&1 </dev/null &
      QGC_PID=$!
      interruptible_sleep 3
    fi
  fi

  if ! qgc_is_alive; then
    log_error "QGroundControl khong khoi dong duoc! Noi dung log (${qgc_log}):"
    cat "$qgc_log" >&2 || true
    cleanup_all 1
  fi

  log_ok "QGroundControl da khoi dong (PID: ${QGC_PID}, log: ${qgc_log})."
}

wait_for_mavros_connection() {
  if [[ "$DRY_RUN" -eq 1 ]]; then
    echo -e "${CYAN}[DRY-RUN] Poll /mavros/state${NC} (timeout ${MAVROS_WAIT_TIMEOUT}s) den khi connected: true"
    echo ""
    return 0
  fi

  log_info "Kiem tra ket noi MAVROS <-> PX4 (/mavros/state, timeout ${MAVROS_WAIT_TIMEOUT}s)..."
  local start_ts
  start_ts=$(date +%s)

  while true; do
    local out=""
    out=$(bash -c "source /opt/ros/humble/setup.bash && source '${PRECLAND_WS}/install/setup.bash' && timeout 3 ros2 topic echo --once --qos-durability transient_local --qos-reliability reliable /mavros/state" 2>/dev/null || true)
    if echo "$out" | grep -q "connected: true"; then
      log_ok "MAVROS da ket noi PX4 (connected: true)!"
      return 0
    fi

    local now_ts
    now_ts=$(date +%s)
    if (( now_ts - start_ts >= MAVROS_WAIT_TIMEOUT )); then
      log_warn "Qua ${MAVROS_WAIT_TIMEOUT}s chua thay 'connected: true' tu /mavros/state. Tiep tuc mo cac terminal tiep theo..."
      return 0
    fi
    interruptible_sleep 2
  done
}

wait_for_home_position() {
  if [[ "$DRY_RUN" -eq 1 ]]; then
    echo -e "${CYAN}[DRY-RUN] Poll /mavros/home_position/home${NC} (timeout ${MAVROS_WAIT_TIMEOUT}s) cho EKF/GPS san sang"
    echo ""
    return 0
  fi

  log_info "Cho PX4 EKF/GPS san sang (/mavros/home_position/home, timeout ${MAVROS_WAIT_TIMEOUT}s)..."
  local start_ts
  start_ts=$(date +%s)

  while true; do
    local out=""
    out=$(bash -c "source /opt/ros/humble/setup.bash && source '${PRECLAND_WS}/install/setup.bash' && timeout 3 ros2 topic echo --once /mavros/home_position/home" 2>/dev/null || true)
    if echo "$out" | grep -q "latitude:"; then
      log_ok "PX4 EKF/GPS da san sang (da nhan /mavros/home_position/home)!"
      return 0
    fi

    local now_ts
    now_ts=$(date +%s)
    if (( now_ts - start_ts >= MAVROS_WAIT_TIMEOUT )); then
      log_warn "Qua ${MAVROS_WAIT_TIMEOUT}s chua thay /mavros/home_position/home. Tiep tuc gui mission..."
      return 0
    fi
    interruptible_sleep 2
  done
}

clear_old_mission() {
  if [[ "$DRY_RUN" -eq 1 ]]; then
    echo -e "${CYAN}[DRY-RUN] Clear old mission (/mavros/mission/clear)${NC}"
    echo ""
    return 0
  fi

  log_info "Xoa mission cu tren PX4 (/mavros/mission/clear) de tranh ket current_seq..."
  local out=""
  out=$(bash -c "source /opt/ros/humble/setup.bash && source '${PRECLAND_WS}/install/setup.bash' && timeout 5 ros2 service call /mavros/mission/clear mavros_msgs/srv/WaypointClear '{}'" 2>/dev/null || true)
  if echo "$out" | grep -q "success=True"; then
    log_ok "Da xoa mission cu thanh cong."
  else
    log_warn "Khong xoa duoc mission cu (se reset current_seq=0 sau khi upload)."
  fi
}

ensure_armed_in_mission() {
  if [[ "$DRY_RUN" -eq 1 ]]; then
    echo -e "${CYAN}[DRY-RUN] Reset current_seq=0 (/mavros/mission/set_current) & verify armed: true${NC} (retry /mavros/cmd/arming toi da ${ARM_WAIT_TIMEOUT}s)"
    echo ""
    return 0
  fi

  log_info "Kiem tra current_seq & trang thai arm sau khi upload mission (timeout ${ARM_WAIT_TIMEOUT}s)..."
  interruptible_sleep 3
  local start_ts
  start_ts=$(date +%s)

  while true; do
    # Reset current_seq to 0 if PX4 persisted an old index (e.g. final LAND wp in dataman)
    local wp_out=""
    wp_out=$(bash -c "source /opt/ros/humble/setup.bash && source '${PRECLAND_WS}/install/setup.bash' && timeout 3 ros2 topic echo --once --qos-durability transient_local --qos-reliability reliable /mavros/mission/waypoints" 2>/dev/null || true)
    if echo "$wp_out" | grep -qE "^current_seq: [1-9]"; then
      local cur_seq
      cur_seq=$(echo "$wp_out" | grep -m1 "^current_seq:" | awk '{print $2}')
      log_warn "PX4 dang o current_seq=${cur_seq} (khong phai 0) — dat lai ve waypoint 0..."
      bash -c "source /opt/ros/humble/setup.bash && source '${PRECLAND_WS}/install/setup.bash' && timeout 4 ros2 service call /mavros/mission/set_current mavros_msgs/srv/WaypointSetCurrent '{wp_seq: 0}'" >/dev/null 2>&1 || true
    fi

    local state_out=""
    state_out=$(bash -c "source /opt/ros/humble/setup.bash && source '${PRECLAND_WS}/install/setup.bash' && timeout 3 ros2 topic echo --once --qos-durability transient_local --qos-reliability reliable /mavros/state" 2>/dev/null || true)
    if echo "$state_out" | grep -q "armed: true"; then
      interruptible_sleep 2
      local verify_out=""
      verify_out=$(bash -c "source /opt/ros/humble/setup.bash && source '${PRECLAND_WS}/install/setup.bash' && timeout 3 ros2 topic echo --once --qos-durability transient_local --qos-reliability reliable /mavros/state" 2>/dev/null || true)
      if echo "$verify_out" | grep -q "armed: true"; then
        log_ok "Drone da ARM thanh cong va dang giu trang thai bay mission!"
        return 0
      fi
      log_warn "Drone vua tu disarm (co the do mission ket thuc som) — thu dat lai current_seq=0 va arm lai..."
      continue
    fi

    if ! echo "$state_out" | grep -q "mode: AUTO.MISSION"; then
      log_info "Chuyen mode ve AUTO.MISSION..."
      bash -c "source /opt/ros/humble/setup.bash && source '${PRECLAND_WS}/install/setup.bash' && timeout 4 ros2 service call /mavros/set_mode mavros_msgs/srv/SetMode \"{custom_mode: 'AUTO.MISSION'}\"" >/dev/null 2>&1 || true
      interruptible_sleep 1
    fi

    log_warn "Drone chua ARM — thu goi /mavros/cmd/arming..."
    local arm_out=""
    arm_out=$(bash -c "source /opt/ros/humble/setup.bash && source '${PRECLAND_WS}/install/setup.bash' && timeout 4 ros2 service call /mavros/cmd/arming mavros_msgs/srv/CommandBool '{value: true}'" 2>/dev/null || true)
    if echo "$arm_out" | grep -q "success=True"; then
      interruptible_sleep 2
      local verify_out=""
      verify_out=$(bash -c "source /opt/ros/humble/setup.bash && source '${PRECLAND_WS}/install/setup.bash' && timeout 3 ros2 topic echo --once --qos-durability transient_local --qos-reliability reliable /mavros/state" 2>/dev/null || true)
      if echo "$verify_out" | grep -q "armed: true"; then
        log_ok "Da ARM drone thanh cong va dang bay mission!"
        return 0
      fi
      log_warn "Arm thanh cong nhung bi disarm ngay (co the do current_seq) — dang thu lai..."
    fi

    local now_ts
    now_ts=$(date +%s)
    if (( now_ts - start_ts >= ARM_WAIT_TIMEOUT )); then
      log_warn "Qua ${ARM_WAIT_TIMEOUT}s van chua ARM on dinh. Hay kiem tra thong bao preflight tren QGroundControl / T1 PX4."
      return 0
    fi
    interruptible_sleep 2
  done
}

# ── Main Sequence ─────────────────────────────────────────────────────
detect_terminal

if [[ "$DRY_RUN" -eq 0 ]]; then
  SESSION_DIR=$(mktemp -d /tmp/sitl_test_session.XXXXXX)
  PID_FILE="${SESSION_DIR}/terminals.pids"
  SHUTDOWN_FILE="${SESSION_DIR}/SHUTDOWN"
  touch "$PID_FILE"
  trap 'cleanup_all 130' INT TERM
fi

echo -e "${BOLD}${GREEN}=== AUTO LAUNCH SITL PRECISION LANDING TEST ===${NC}"
echo "  PX4_DIR     : ${PX4_DIR}"
echo "  PRECLAND_WS : ${PRECLAND_WS}"
echo "  TELEMETRY_WS: ${TELEMETRY_WS}"
echo "  DRONE_ID    : ${DRONE_ID}"
if [[ "$DRY_RUN" -eq 0 ]]; then
  echo "  Ctrl+C      : Nhan Ctrl+C bat ky luc nao de tat TOAN BO"
fi
echo ""

# Cleanup old processes
if [[ "$SKIP_CLEANUP" -eq 0 ]]; then
  echo -e "${BOLD}${GREEN}--- Don tien trinh cu ---${NC}"
  if [[ "$DRY_RUN" -eq 1 ]]; then
    echo -e "${CYAN}[DRY-RUN] Cleanup:${NC}"
    echo "    kill_pattern_safe \"$SITL_CLEANUP_PATTERN\" KILL (bo qua chinh script)"
    echo ""
  else
    log_info "Dang don tien trinh cu..."
    kill_pattern_safe "$SITL_CLEANUP_PATTERN" KILL
    log_ok "Da don tien trinh cu."
  fi
  countdown "$DELAY_CLEANUP" "mo QGroundControl"
else
  log_info "Bo qua buoc don tien trinh cu (--no-cleanup)."
fi

# Step 0: QGroundControl
if [[ "$SKIP_QGC" -eq 0 ]]; then
  launch_qgc
  countdown "$DELAY_QGC" "mo Terminal 1 (PX4 SITL)"
else
  log_info "Bo qua buoc 0: QGroundControl (--no-qgc)."
fi

# Terminal 1: PX4 SITL
CMD_T1="cd \"${PX4_DIR}\" && PX4_GZ_WORLD=fractal_aruco_landing PX4_GZ_NO_FOLLOW=1 make px4_sitl gz_x500_gimbal"
open_terminal "T1 - PX4 SITL (x500_gimbal)" "$CMD_T1"
countdown "$DELAY_PX4" "mo Terminal 2 (MAVROS)"

# Terminal 2: MAVROS
CMD_T2="source /opt/ros/humble/setup.bash && ros2 launch mavros px4.launch fcu_url:=udp://:14540@127.0.0.1:14580"
open_terminal "T2 - MAVROS" "$CMD_T2"
countdown "$DELAY_MAVROS" "kiem tra MAVROS"

if [[ "$SKIP_WAIT_MAVROS" -eq 0 ]]; then
  wait_for_mavros_connection
else
  log_info "Bo qua buoc poll /mavros/state (--no-wait-mavros)."
fi

# Terminal 3: Camera bridge, tracker and lander
CMD_T3="source /opt/ros/humble/setup.bash && source \"${PRECLAND_WS}/install/setup.bash\" && ros2 launch precision_landing sitl_precland.launch.py"
open_terminal "T3 - SITL Precland (Bridge + Tracker + Lander)" "$CMD_T3"
countdown "$DELAY_PRECLAND" "mo Terminal 4 (rqt_image_view)"

# Terminal 4: rqt_image_view HUD
CMD_T4="source /opt/ros/humble/setup.bash && echo \">>> Chon topic /landing/annotated_image tren thanh cong cu <<<\" && ros2 run rqt_image_view rqt_image_view"
open_terminal "T4 - rqt_image_view HUD" "$CMD_T4"

if [[ "$SKIP_MISSION" -eq 0 ]]; then
  countdown "$DELAY_RQT" "mo Terminal 5 (ros2_telemetry plan_upload)"

  # Terminal 5: Mission upload server (ros2_telemetry)
  CMD_T5="source /opt/ros/humble/setup.bash && source \"${TELEMETRY_WS}/install/setup.bash\" && ros2 launch \"${TELEMETRY_WS}/install/ros2_telemetry/share/ros2_telemetry/launch/plan_upload.launch.py\" drone_id:=${DRONE_ID}"
  open_terminal "T5 - ros2_telemetry plan_upload (${DRONE_ID})" "$CMD_T5"
  countdown "$DELAY_TELEMETRY" "mo Terminal 6 (service call mission_upload)"
  wait_for_home_position
  clear_old_mission

  # Terminal 6: Service call mission push (explicit command: 21, param2: 2.0 for precision landing)
  CMD_T6="source /opt/ros/humble/setup.bash && source \"${TELEMETRY_WS}/install/setup.bash\" && ros2 service call /mavros/mission/push mavros_msgs/srv/WaypointPush \"{start_index: 0, waypoints: [
  {frame: 6, command: 22, is_current: true,  autocontinue: true, param1: 0.0, param2: 0.0, param3: 0.0, param4: .nan, x_lat: 47.397929,  y_long: 8.546217, z_alt: 15.0},
  {frame: 6, command: 16, is_current: false, autocontinue: true, param1: 5.0, param2: 0.0, param3: 0.0, param4: .nan, x_lat: 47.39797,   y_long: 8.546322, z_alt: 15.0},
  {frame: 6, command: 16, is_current: false, autocontinue: true, param1: 5.0, param2: 0.0, param3: 0.0, param4: .nan, x_lat: 47.3979298, y_long: 8.546217, z_alt: 15.0},
  {frame: 6, command: 21, is_current: false, autocontinue: true, param1: 0.0, param2: 2.0, param3: 0.0, param4: .nan, x_lat: 47.3979298, y_long: 8.546217, z_alt: 0.0}
]}\""
  open_terminal "T6 - Service Call /mavros/mission/push (Precision Land)" "$CMD_T6"
  ensure_armed_in_mission
else
  log_info "Bo qua Terminal 5 & 6 (--no-mission)."
fi

echo -e "${BOLD}${GREEN}=== HOAN TAT MO TOAN BO CAC BUOC TEST SITL ===${NC}"
if [[ "$DRY_RUN" -eq 0 && "$NO_KEEP_ALIVE" -eq 0 ]]; then
  echo -e "${YELLOW}Giu cua so nay mo. Nhan Ctrl+C tai day de tat TOAN BO (QGC + Terminals + SITL).${NC}"
  while true; do
    interruptible_sleep 60
  done
elif [[ "$DRY_RUN" -eq 1 && "$NO_KEEP_ALIVE" -eq 0 ]]; then
  echo -e "${CYAN}[DRY-RUN]${NC} Giu script chay de cho Ctrl+C tat toan bo (bo qua voi --no-keep-alive)."
fi
