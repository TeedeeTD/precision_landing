#!/usr/bin/env python3
"""SITL control CEP & 3-panel landing funnel test (e_x vs h, e_y vs h, e_xy vs h)."""

import argparse, csv, math, os, sys, threading, time
from datetime import datetime
import numpy as np, rclpy, yaml
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import HomePosition, State, Waypoint, WaypointList
from mavros_msgs.srv import CommandBool, SetMode, WaypointClear, WaypointPush, WaypointSetCurrent
from std_msgs.msg import String

WORLD_LAT, WORLD_LON = 47.397971057728974, 8.546163739800146
PAD_X_DEFAULT, PAD_Y_DEFAULT, PAD_Z_DEFAULT = 4.0, -3.5, 0.172
TAKEOFF_ALT, TRIAL_TIMEOUT = 15.0, 180.0
DESCENT_STATES = ("DESCEND_ABOVE_TARGET", "FINAL_APPROACH")


def load_funnel_params(yaml_path):
    cfg = {
        "align_r_min": 0.25, "align_r_max": 4.0, "align_r_gain": 0.20, "align_r_bias": 0.15,
        "desc_r_min": 0.15, "desc_r_max": 2.0, "desc_r_gain": 0.15, "desc_r_bias": 0.12,
        "hacc_rad": 0.20,
    }
    if os.path.exists(yaml_path):
        with open(yaml_path) as f:
            params = (yaml.safe_load(f) or {}).get("/**", {}).get("ros__parameters", {})
        for k in cfg:
            if k in params:
                cfg[k] = float(params[k])
    return cfg


def funnel_radius(h, bias, gain, r_min, r_max):
    return min(r_max, max(r_min, bias + gain * max(0.0, h)))


def offset_latlon(lat, lon, east_m, north_m):
    return (lat + north_m / 111320.0,
            lon + east_m / (111320.0 * max(1e-6, math.cos(math.radians(lat)))))


def call_srv(cli, req, timeout=5.0):
    if not cli.wait_for_service(timeout_sec=timeout):
        return None
    fut = cli.call_async(req)
    deadline = time.monotonic() + timeout
    while not fut.done() and time.monotonic() < deadline:
        time.sleep(0.05)
    return fut.result() if fut.done() else None


def save_funnel_plot(descent_pts, bin_rows, fp, out_path):
    """Save 1x3 funnel plot: (e_x vs h), (e_y vs h), (e_xy vs h)."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    h_max = max([11.5] + [pt[1] for pt in descent_pts])
    hs = np.linspace(0.0, h_max, 200)
    desc_c = np.array([funnel_radius(h, fp["desc_r_bias"], fp["desc_r_gain"], fp["desc_r_min"], fp["desc_r_max"]) for h in hs])
    align_c = np.array([funnel_radius(h, fp["align_r_bias"], fp["align_r_gain"], fp["align_r_min"], fp["align_r_max"]) for h in hs])
    hacc = fp["hacc_rad"]
    trials = sorted({pt[0] for pt in descent_pts})
    colors = plt.rcParams["axes.prop_cycle"].by_key()["color"]

    fig, axes = plt.subplots(1, 3, figsize=(16, 5.5), sharey=True)
    # Panels 1 & 2: signed e_x, e_y with symmetric V-funnel
    for ax, idx, label in [(axes[0], 2, "e_x"), (axes[1], 3, "e_y")]:
        ax.plot(desc_c, hs, "r-", lw=2, label="±desc_r(h)")
        ax.plot(-desc_c, hs, "r-", lw=2)
        ax.plot(align_c, hs, "g--", lw=1, label="±align_r(h)")
        ax.plot(-align_c, hs, "g--", lw=1)
        ax.axvline(hacc, color="#ff8f00", ls=":", lw=1.3, label=f"±hacc={hacc:.2f}m")
        ax.axvline(-hacc, color="#ff8f00", ls=":", lw=1.3)
        ax.axvline(0.0, color="gray", lw=0.6)
        max_abs = max([abs(pt[idx]) for pt in descent_pts] + [float(desc_c[-1]), hacc * 2.0])
        for ti, tr in enumerate(trials):
            pts = [pt for pt in descent_pts if pt[0] == tr]
            ax.plot([pt[idx] for pt in pts], [pt[1] for pt in pts], lw=1.4,
                    color=colors[ti % len(colors)], label=f"T{tr}")
        ax.set(xlabel=f"{label} (m)", title=f"{label} vs h", xlim=(-max_abs * 1.15, max_abs * 1.15), ylim=(0.0, h_max))
        ax.grid(True, alpha=0.3)
        ax.legend(loc="upper right", fontsize=7)

    # Panel 3: radial e_xy >= 0 with +funnel and CEP50/CEP95 curves
    ax3 = axes[2]
    ax3.plot(desc_c, hs, "r-", lw=2, label="+desc_r(h)")
    ax3.plot(align_c, hs, "g--", lw=1, label="+align_r(h)")
    ax3.axvline(hacc, color="#ff8f00", ls=":", lw=1.3, label=f"+hacc={hacc:.2f}m")
    for ti, tr in enumerate(trials):
        pts = [pt for pt in descent_pts if pt[0] == tr]
        ax3.plot([pt[4] for pt in pts], [pt[1] for pt in pts], lw=1.4,
                 color=colors[ti % len(colors)], alpha=0.85, label=f"T{tr}")
    vb = [b for b in bin_rows if b["n"] > 0]
    if vb:
        ax3.plot([b["cep50_m"] for b in vb], [b["alt_mid_m"] for b in vb], "ko-", lw=1.8, ms=4, label="CEP50")
        ax3.plot([b["cep95_m"] for b in vb], [b["alt_mid_m"] for b in vb], "m^-", lw=1.5, ms=4, label="CEP95")
    max_r = max([pt[4] for pt in descent_pts] + [float(desc_c[-1]), hacc * 2.5])
    ax3.set(xlabel="e_xy (m)", title="e_xy vs h (CEP50/95)", xlim=(0.0, max_r * 1.15), ylim=(0.0, h_max))
    ax3.grid(True, alpha=0.3)
    ax3.legend(loc="upper right", fontsize=7)
    axes[0].set_ylabel("Altitude above pad h (m)")
    fig.suptitle("Control Error & Landing Funnel (DESCEND_ABOVE_TARGET / FINAL_APPROACH)")
    fig.tight_layout()
    fig.savefig(out_path, dpi=150)
    plt.close(fig)


class ControlCepNode(Node):
    def __init__(self):
        super().__init__("sitl_control_cep_test")
        self._lock = threading.Lock()
        self.connected, self.armed, self.mode = False, False, ""
        self.pos, self.lander_state, self.current_seq, self.has_home = None, "UNKNOWN", 0, False

        state_qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                               durability=DurabilityPolicy.TRANSIENT_LOCAL,
                               history=HistoryPolicy.KEEP_LAST, depth=1)
        pose_qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                              durability=DurabilityPolicy.VOLATILE,
                              history=HistoryPolicy.KEEP_LAST, depth=1)

        self.create_subscription(State, "/mavros/state", self._on_state, state_qos)
        self.create_subscription(WaypointList, "/mavros/mission/waypoints", self._on_wp, state_qos)
        self.create_subscription(PoseStamped, "/mavros/local_position/pose", self._on_pose, pose_qos)
        self.create_subscription(String, "/lander/state", self._on_lander, 10)
        self.create_subscription(HomePosition, "/mavros/home_position/home", self._on_home, 10)
        self.wp_clear_cli = self.create_client(WaypointClear, "/mavros/mission/clear")
        self.wp_push_cli = self.create_client(WaypointPush, "/mavros/mission/push")
        self.wp_cur_cli = self.create_client(WaypointSetCurrent, "/mavros/mission/set_current")
        self.set_mode_cli = self.create_client(SetMode, "/mavros/set_mode")
        self.arm_cli = self.create_client(CommandBool, "/mavros/cmd/arming")

    def _on_state(self, m):
        with self._lock:
            self.connected, self.armed, self.mode = m.connected, m.armed, m.mode

    def _on_wp(self, m):
        with self._lock:
            self.current_seq = int(m.current_seq)

    def _on_pose(self, m):
        p = m.pose.position
        with self._lock:
            self.pos = (float(p.x), float(p.y), float(p.z))

    def _on_lander(self, m):
        with self._lock:
            self.lander_state = m.data

    def _on_home(self, _):
        with self._lock:
            self.has_home = True

    def start_mission(self, pad_x, pad_y, off_x, off_y):
        clr = call_srv(self.wp_clear_cli, WaypointClear.Request())
        if not clr or not clr.success:
            self.get_logger().warn("wp_clear failed or timed out — continuing with overwrite push")
        time.sleep(0.5)
        pad_lat, pad_lon = offset_latlon(WORLD_LAT, WORLD_LON, pad_x, pad_y)
        alat, alon = offset_latlon(pad_lat, pad_lon, off_x, off_y)
        def mk(cmd, p1, p2, lat, lon, alt, cur=False):
            return Waypoint(frame=Waypoint.FRAME_GLOBAL_RELATIVE_ALT_INT, command=cmd,
                            is_current=cur, autocontinue=True, param1=p1, param2=p2,
                            param4=float("nan"), x_lat=lat, y_long=lon, z_alt=alt)
        req = WaypointPush.Request(start_index=0, waypoints=[
            mk(22, 0.0, 0.0, pad_lat, pad_lon, TAKEOFF_ALT, cur=True),
            mk(16, 3.0, 0.0, alat, alon, TAKEOFF_ALT),
            mk(21, 0.0, 2.0, pad_lat, pad_lon, 0.0),  # param2=2: PRECISION_LAND_MODE_REQUIRED
        ])
        res = call_srv(self.wp_push_cli, req, timeout=8.0)
        if not res or not res.success:
            return False
        call_srv(self.wp_cur_cli, WaypointSetCurrent.Request(wp_seq=0), timeout=4.0)
        time.sleep(0.3)
        deadline = time.monotonic() + 25.0
        while time.monotonic() < deadline:
            with self._lock:
                seq, mode, armed = self.current_seq, self.mode, self.armed
            if seq != 0:
                call_srv(self.wp_cur_cli, WaypointSetCurrent.Request(wp_seq=0), timeout=4.0)
                time.sleep(0.3)
            if mode != "AUTO.MISSION":
                call_srv(self.set_mode_cli, SetMode.Request(custom_mode="AUTO.MISSION"), timeout=4.0)
                time.sleep(0.5)
            if not armed:
                ares = call_srv(self.arm_cli, CommandBool.Request(value=True), timeout=4.0)
                if ares and ares.success:
                    time.sleep(2.0)
                    with self._lock:
                        if self.armed:
                            return True
            else:
                return True
            time.sleep(1.0)
        return False


def main():
    default_out = os.path.join(
        "/home/teedee/precision_landing_ws/script_test/SITL/results",
        f"control_cep_{datetime.now().strftime('%Y%m%d_%H%M%S')}",
    )
    p = argparse.ArgumentParser(description="SITL Control CEP vs Landing Funnel test (3-panel plot).")
    p.add_argument("--trials", type=int, default=3)
    p.add_argument("--pad-x", type=float, default=PAD_X_DEFAULT)
    p.add_argument("--pad-y", type=float, default=PAD_Y_DEFAULT)
    p.add_argument("--pad-z", type=float, default=PAD_Z_DEFAULT)
    p.add_argument("--approach-offset-x", type=float, default=0.0)
    p.add_argument("--approach-offset-y", type=float, default=0.0)
    p.add_argument("--params-file", type=str,
                   default="/home/teedee/precision_landing_ws/src/precision_landing/config/offboard_precland_params.yaml")
    p.add_argument("--out-dir", type=str, default=default_out)
    p.add_argument("--monitor-only", action="store_true")
    args = p.parse_args()

    os.makedirs(args.out_dir, exist_ok=True)
    fp = load_funnel_params(args.params_file)
    rclpy.init()
    node = ControlCepNode()
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    spin_thread = threading.Thread(target=ex.spin, daemon=True)
    spin_thread.start()

    descent_pts, trial_rows = [], []
    try:
        deadline = time.monotonic() + 35.0
        while time.monotonic() < deadline:
            with node._lock:
                if node.connected and node.pos is not None and (args.monitor_only or node.has_home):
                    break
            time.sleep(0.25)
        else:
            raise RuntimeError("Timeout waiting for MAVROS / pose / home_position")

        n_trials = 1 if args.monitor_only else max(1, args.trials)
        for trial in range(1, n_trials + 1):
            if not args.monitor_only and not node.start_mission(args.pad_x, args.pad_y, args.approach_offset_x, args.approach_offset_y):
                node.get_logger().error(f"[Trial {trial}] Failed to start mission")
                continue
            t0, airborne, landed, last_state, fb_cnt = time.monotonic(), False, False, "", 0
            last_pos = (args.pad_x, args.pad_y, args.pad_z)
            while time.monotonic() - t0 < TRIAL_TIMEOUT:
                with node._lock:
                    pos, armed, ls = node.pos, node.armed, node.lander_state
                if pos is not None:
                    last_pos = pos
                    h = pos[2] - args.pad_z
                    ex_m, ey_m = pos[0] - args.pad_x, pos[1] - args.pad_y
                    r_m = math.hypot(ex_m, ey_m)
                    if h > 1.5 and armed:
                        airborne = True
                    if ls != last_state:
                        node.get_logger().info(f"[T{trial}] FSM {last_state or 'INIT'} -> {ls} h={h:.2f}m r={r_m:.3f}m")
                        fb_cnt += int(ls == "FALLBACK")
                        last_state = ls
                    if ls in DESCENT_STATES:
                        descent_pts.append((trial, h, ex_m, ey_m, r_m))
                    if airborne and not armed:
                        landed = True
                        break
                time.sleep(0.05)

            td_x, td_y = last_pos[0] - args.pad_x, last_pos[1] - args.pad_y
            td_r = math.hypot(td_x, td_y)
            trial_rows.append({
                "trial": trial, "err_x_m": round(td_x, 4), "err_y_m": round(td_y, 4),
                "err_r_m": round(td_r, 4), "timed_out": int(not landed),
                "pass_hacc": "TIMEOUT" if not landed else ("PASS" if td_r <= fp["hacc_rad"] else "FAIL"),
                "fallback_cnt": fb_cnt,
            })
            if trial < n_trials and not args.monitor_only:
                time.sleep(3.0)

        bin_rows, all_pass = [], True
        print(f"\n{'Bin':>7} | {'N':>5} | {'CEP50':>6} | {'CEP95':>6} | {'Max':>6} | {'desc_r':>6} | {'In%':>5} | Status")
        print("-" * 68)
        for lo in range(0, 11):
            bpts = [(pt[1], pt[4]) for pt in descent_pts if lo <= pt[1] < lo + 1]
            mid = lo + 0.5
            dr = funnel_radius(mid, fp["desc_r_bias"], fp["desc_r_gain"], fp["desc_r_min"], fp["desc_r_max"])
            if not bpts:
                bin_rows.append({"alt_bin": f"{lo}-{lo+1}m", "alt_mid_m": mid, "n": 0, "cep50_m": 0.0,
                                 "cep95_m": 0.0, "max_m": 0.0, "desc_r_m": round(dr, 4), "in_funnel_pct": 0.0, "status": "NO_DATA"})
                continue
            arr = np.array([r for _, r in bpts], dtype=float)
            c50, c95, mx = float(np.percentile(arr, 50)), float(np.percentile(arr, 95)), float(np.max(arr))
            in_pct = 100.0 * float(np.mean([
                r <= funnel_radius(h, fp["desc_r_bias"], fp["desc_r_gain"], fp["desc_r_min"], fp["desc_r_max"])
                for h, r in bpts
            ]))
            ok = (c50 <= dr) and (c95 <= dr)
            all_pass &= ok
            st = "PASS" if ok else "FAIL"
            print(f"{f'{lo}-{lo+1}m':>7} | {len(bpts):5d} | {c50:6.3f} | {c95:6.3f} | {mx:6.3f} | {dr:6.3f} | {in_pct:5.1f} | {st}")
            bin_rows.append({"alt_bin": f"{lo}-{lo+1}m", "alt_mid_m": mid, "n": len(bpts), "cep50_m": round(c50, 4),
                             "cep95_m": round(c95, 4), "max_m": round(mx, 4), "desc_r_m": round(dr, 4),
                             "in_funnel_pct": round(in_pct, 2), "status": st})

        for fname, data in [("cep_by_altitude.csv", bin_rows), ("trials_summary.csv", trial_rows)]:
            if data:
                with open(os.path.join(args.out_dir, fname), "w", newline="") as f:
                    w = csv.DictWriter(f, fieldnames=list(data[0].keys()))
                    w.writeheader()
                    w.writerows(data)
        save_funnel_plot(descent_pts, bin_rows, fp, os.path.join(args.out_dir, "control_cep_funnel.png"))

        completed = [t for t in trial_rows if not t["timed_out"]]
        all_landed = bool(trial_rows) and len(completed) == len(trial_rows)
        if completed:
            arr = np.array([t["err_r_m"] for t in completed], dtype=float)
            c50, c95, mx = float(np.percentile(arr, 50)), float(np.percentile(arr, 95)), float(np.max(arr))
            td_ok = c95 <= fp["hacc_rad"]
            print(f"\nTOUCHDOWN ({len(completed)}/{len(trial_rows)} landed): CEP50={c50:.3f}m CEP95={c95:.3f}m MAX={mx:.3f}m hacc={fp['hacc_rad']:.2f}m -> {'PASS' if td_ok else 'FAIL'}")
            print(f"OVERALL: {'PASS' if (all_landed and bool(descent_pts) and all_pass and td_ok) else 'FAIL'} -> {args.out_dir}")
        elif trial_rows:
            print(f"\nTOUCHDOWN: 0/{len(trial_rows)} landed (all timed out) -> FAIL")
            print(f"OVERALL: FAIL -> {args.out_dir}")
        return 0
    except KeyboardInterrupt:
        return 130
    finally:
        ex.shutdown()
        spin_thread.join(timeout=2.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
