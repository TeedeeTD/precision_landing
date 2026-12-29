#!/usr/bin/env python3
"""SITL step-descent ArUco Fractal marker detection test (11.0m -> 0.5m, 3s hold)."""

import argparse, csv, math, os, sys, threading, time
from datetime import datetime
import cv2, numpy as np, rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from dib_msgs.msg import LandingTarget6D
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import State
from mavros_msgs.srv import CommandBool, CommandLong, SetMode
from sensor_msgs.msg import Image
from std_msgs.msg import Float32

SETTLE_SEC, SETTLE_TOL, MOVE_TIMEOUT = 0.5, 0.15, 15.0


def image_msg_to_bgr(msg):
    """Convert rgb8/bgr8/mono8 sensor_msgs/Image to BGR ndarray (handles padded step)."""
    raw = np.frombuffer(msg.data, dtype=np.uint8)
    if msg.encoding == "mono8":
        return cv2.cvtColor(raw.reshape((msg.height, msg.step))[:, :msg.width].copy(), cv2.COLOR_GRAY2BGR)
    if msg.encoding in ("bgr8", "rgb8"):
        img = raw.reshape((msg.height, msg.step))[:, :msg.width * 3].reshape((msg.height, msg.width, 3))
        return cv2.cvtColor(img, cv2.COLOR_RGB2BGR) if msg.encoding == "rgb8" else img.copy()
    raise ValueError(f"Unsupported image encoding: {msg.encoding}")


def generate_altitudes(start_alt, end_alt, step):
    alts, cur = [], start_alt
    while cur >= end_alt - 1e-6:
        alts.append(round(cur, 3))
        cur -= step
    return alts


def call_srv(cli, req, timeout=4.0):
    if not cli.wait_for_service(timeout_sec=timeout):
        return None
    fut = cli.call_async(req)
    deadline = time.monotonic() + timeout
    while not fut.done() and time.monotonic() < deadline:
        time.sleep(0.05)
    return fut.result() if fut.done() else None


def calc_proc_stats(samples):
    if not samples:
        return 0, float("nan"), float("nan"), float("nan"), float("nan")
    arr = np.asarray(samples, dtype=float)
    return (
        len(samples),
        float(np.min(arr)),
        float(np.mean(arr)),
        float(np.percentile(arr, 90)),
        float(np.max(arr)),
    )


def save_plot(rows, all_proc_ms, proc_source, out_path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    alts = [r["target_alt_m"] for r in rows]
    rates = [r["rate_pct"] for r in rows]
    to_arr = lambda key: np.array([float(r[key]) if r[key] != "" else np.nan for r in rows], dtype=float)
    p_min = to_arr("proc_min_ms")
    p_avg = to_arr("proc_mean_ms")
    p_p90 = to_arr("proc_p90_ms")
    p_max = to_arr("proc_max_ms")

    td, ta = sum(r["detected"] for r in rows), sum(r["total"] for r in rows)
    overall_rate = (100.0 * td / ta) if ta else 0.0
    gn, gmin, gavg, gp90, gmax = calc_proc_stats(all_proc_ms)
    gfps = (1000.0 / gavg) if (gn and gavg > 0) else 0.0

    fig, (ax1, ax2) = plt.subplots(
        2, 1, figsize=(11.5, 8.2), sharex=True, gridspec_kw={"height_ratios": [1.0, 1.25], "hspace": 0.18}
    )

    # Panel 1: Detection rate vs altitude
    ax1.plot(alts, rates, "o-", lw=2.0, ms=5.5, color="#1565c0", label="Detection rate (%)")
    ax1.axhline(90.0, color="#2e7d32", ls="--", lw=1.1, label="90%")
    ax1.axhline(50.0, color="#c62828", ls=":", lw=1.1, label="50%")
    ax1.set(ylabel="Detection Rate (%)", ylim=(-5, 106), title="Detection Rate vs Altitude")
    ax1.grid(True, alpha=0.3)
    ax1.legend(loc="lower right", fontsize=9)

    # Panel 2: Per-frame processing time vs altitude (min / avg / p90 / max)
    valid = np.isfinite(p_avg)
    if np.any(valid):
        va = np.asarray(alts, dtype=float)[valid]
        ax2.fill_between(va, p_min[valid], p_max[valid], color="#90caf9", alpha=0.22, label="Min–Max range")
        ax2.plot(va, p_max[valid], "^--", lw=1.4, ms=4.5, color="#c62828", label="Max (ms)")
        ax2.plot(va, p_p90[valid], "s-", lw=2.0, ms=5.0, color="#ef6c00", label="P90 (ms)")
        ax2.plot(va, p_avg[valid], "o-", lw=1.9, ms=4.8, color="#1565c0", label="Avg (ms)")
        ax2.plot(va, p_min[valid], "v--", lw=1.4, ms=4.5, color="#2e7d32", label="Min (ms)")
        y_hi = max(float(np.nanmax(p_max)), 36.0) * 1.18
        ax2.set_ylim(0.0, y_hi)
        box_txt = (
            f"Overall ({gn} frames, {proc_source})\n"
            f"Min : {gmin:.2f} ms\n"
            f"Avg : {gavg:.2f} ms ({gfps:.1f} FPS)\n"
            f"P90 : {gp90:.2f} ms\n"
            f"Max : {gmax:.2f} ms"
        )
        ax2.text(
            0.015, 0.96, box_txt, transform=ax2.transAxes,
            va="top", ha="left", fontsize=8.8, family="monospace",
            bbox={"boxstyle": "round,pad=0.45", "facecolor": "#ffffff", "edgecolor": "#90a4ae", "alpha": 0.93},
        )
    ax2.axhline(33.33, color="#6a1b9a", ls="--", lw=1.1, alpha=0.85, label="33.3 ms (30 FPS)")
    ax2.set(xlabel="Altitude above pad (m)", ylabel="Processing Time (ms / frame)",
            title="Per-Frame Processing Time vs Altitude (Min / Avg / P90 / Max)")
    ax2.set_xticks(alts)
    ax2.set_xticklabels([f"{a:.1f}" for a in alts], fontsize=8.5)
    ax2.invert_xaxis()
    ax2.grid(True, alpha=0.3)
    ax2.legend(loc="upper center", bbox_to_anchor=(0.56, 0.98), ncol=3, fontsize=8.4, framealpha=0.92)

    if gn:
        sup = (
            f"ArUco Fractal Detection Benchmark — Rate: {overall_rate:.1f}% ({td}/{ta})  |  "
            f"Proc Time: Min={gmin:.2f} / Avg={gavg:.2f} / P90={gp90:.2f} / Max={gmax:.2f} ms"
        )
    else:
        sup = f"ArUco Fractal Detection Benchmark — Rate: {overall_rate:.1f}% ({td}/{ta})  |  Proc Time: NO DATA"
    fig.suptitle(sup, fontsize=10.6, fontweight="bold", y=0.968)
    fig.subplots_adjust(left=0.07, right=0.97, top=0.90, bottom=0.08)
    fig.savefig(out_path, dpi=160)
    plt.close(fig)


class DetectTestNode(Node):
    def __init__(self, record_path="", pad_pos=(4.0, -3.5, 0.172)):
        super().__init__("sitl_detect_benchmark")
        self._lock = threading.Lock()
        self.connected, self.armed, self.mode = False, False, ""
        self.pos, self.home_xy = None, None
        self.sp, self.publish_sp = (0.0, 0.0, 2.0), False
        self.measuring, self.total, self.detected, self.snap = False, 0, 0, None
        self.proc_ms, self.fallback_ms, self.has_proc_topic, self.img_rx_times = [], [], False, {}
        self.record_path, self.recording, self.video_writer, self.video_frames = record_path, False, None, 0
        self.pad_pos, self.cur_target_alt, self.in_hold, self.frame_logs = pad_pos, None, False, []
        self.gimbal_configured = False

        state_qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                               durability=DurabilityPolicy.TRANSIENT_LOCAL,
                               history=HistoryPolicy.KEEP_LAST, depth=1)
        pose_qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                              durability=DurabilityPolicy.VOLATILE,
                              history=HistoryPolicy.KEEP_LAST, depth=1)

        self.create_subscription(State, "/mavros/state", self._on_state, state_qos)
        self.create_subscription(PoseStamped, "/mavros/local_position/pose", self._on_pose, pose_qos)
        self.create_subscription(Image, "/gimbal_camera", self._on_image, 10)
        self.create_subscription(LandingTarget6D, "/landing/target_camera", self._on_target, 10)
        self.create_subscription(Float32, "/landing/proc_time_ms", self._on_proc_time, 10)
        self.sp_pub = self.create_publisher(PoseStamped, "/mavros/setpoint_position/local", 10)
        self.set_mode_cli = self.create_client(SetMode, "/mavros/set_mode")
        self.arm_cli = self.create_client(CommandBool, "/mavros/cmd/arming")
        self.cmd_cli = self.create_client(CommandLong, "/mavros/cmd/command")
        self.create_timer(0.05, self._sp_tick)

    def _on_state(self, msg):
        with self._lock:
            self.connected, self.armed, self.mode = msg.connected, msg.armed, msg.mode

    def _on_pose(self, msg):
        p = msg.pose.position
        with self._lock:
            self.pos = (float(p.x), float(p.y), float(p.z))
            if self.home_xy is None:
                self.home_xy = (float(p.x), float(p.y))

    def _on_image(self, msg):
        stamp_ns = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        rx_t = time.perf_counter()
        with self._lock:
            self.img_rx_times[stamp_ns] = rx_t
            if len(self.img_rx_times) > 120:
                oldest = next(iter(self.img_rx_times))
                self.img_rx_times.pop(oldest, None)
            want_snap = self.measuring and self.snap is None
            want_rec = self.recording and bool(self.record_path)
            if want_snap:
                self.snap = msg
        if not want_rec:
            return
        frame = image_msg_to_bgr(msg)
        with self._lock:
            if not self.recording:
                return
            if self.video_writer is None:
                h, w = frame.shape[:2]
                vw = cv2.VideoWriter(self.record_path, cv2.VideoWriter_fourcc(*"mp4v"), 30.0, (w, h))
                if not vw.isOpened():
                    raise RuntimeError(f"Failed to open VideoWriter: {self.record_path}")
                self.video_writer = vw
            self.video_writer.write(frame)
            idx = self.video_frames
            self.video_frames += 1
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            t_alt = "" if self.cur_target_alt is None else self.cur_target_alt
            hold = int(self.in_hold)
            if self.pos is not None:
                px, py, pz = self.pos
                dx, dy = px - self.pad_pos[0], py - self.pad_pos[1]
                self.frame_logs.append([
                    idx, round(stamp, 6), t_alt, hold,
                    round(px, 4), round(py, 4), round(pz, 4), round(pz - self.pad_pos[2], 4),
                    round(dx, 4), round(dy, 4), round(math.hypot(dx, dy), 4),
                ])
            else:
                self.frame_logs.append([idx, round(stamp, 6), t_alt, hold, "", "", "", "", "", "", ""])

    def _on_target(self, msg):
        stamp_ns = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        rx_t = time.perf_counter()
        with self._lock:
            if not self.measuring:
                return
            self.total += 1
            if msg.tag_id >= 0:
                self.detected += 1
            if not self.has_proc_topic:
                t0 = self.img_rx_times.pop(stamp_ns, None)
                if t0 is not None and rx_t >= t0:
                    self.fallback_ms.append((rx_t - t0) * 1000.0)

    def _on_proc_time(self, msg):
        val = float(msg.data)
        with self._lock:
            self.has_proc_topic = True
            if self.measuring and math.isfinite(val) and val >= 0.0:
                self.proc_ms.append(val)

    def _sp_tick(self):
        with self._lock:
            if not self.publish_sp:
                return
            x, y, z = self.sp
        m = PoseStamped()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = "map"
        m.pose.position.x, m.pose.position.y, m.pose.position.z = x, y, z
        m.pose.orientation.w = 1.0
        self.sp_pub.publish(m)

    def send_gimbal(self):
        if not self.cmd_cli.service_is_ready():
            return
        if not self.gimbal_configured:
            res = call_srv(self.cmd_cli, CommandLong.Request(command=1001, param1=1.0, param2=191.0), timeout=3.0)
            if res is not None and res.success:
                self.gimbal_configured = True
                time.sleep(0.2)
            else:
                return
        self.cmd_cli.call_async(CommandLong.Request(
            command=1000, param1=-90.0, param2=0.0, param3=float("nan"), param4=float("nan"), param5=0.0))
        self.cmd_cli.call_async(CommandLong.Request(command=205, param1=-90.0, param7=2.0))

    def go_to(self, tx, ty, tz, tol=SETTLE_TOL, timeout=MOVE_TIMEOUT):
        with self._lock:
            self.sp, self.publish_sp = (tx, ty, tz), True
        deadline, last_gimbal = time.monotonic() + timeout, time.monotonic()
        while time.monotonic() < deadline:
            with self._lock:
                cur = self.pos
            if cur and math.sqrt((cur[0] - tx) ** 2 + (cur[1] - ty) ** 2 + (cur[2] - tz) ** 2) <= tol:
                return cur
            if time.monotonic() - last_gimbal >= 2.0:
                self.send_gimbal()
                last_gimbal = time.monotonic()
            time.sleep(0.1)
        with self._lock:
            return self.pos or (tx, ty, tz)

    def start_offboard_arm(self, timeout=25.0):
        deadline = time.monotonic() + 30.0
        while time.monotonic() < deadline:
            with self._lock:
                if self.connected and self.pos is not None:
                    break
            time.sleep(0.2)
        else:
            raise RuntimeError("Timeout waiting for MAVROS / local_position/pose")
        self.cmd_cli.wait_for_service(timeout_sec=5.0)
        self.send_gimbal()
        with self._lock:
            cur = self.pos
            home_xy = self.home_xy
            self.sp, self.publish_sp = (cur[0], cur[1], cur[2] + 0.5), True
        time.sleep(2.0)  # stream initial setpoints before OFFBOARD
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            with self._lock:
                mode, armed = self.mode, self.armed
            if mode != "OFFBOARD":
                call_srv(self.set_mode_cli, SetMode.Request(custom_mode="OFFBOARD"))
            elif not armed:
                call_srv(self.arm_cli, CommandBool.Request(value=True))
            else:
                self.send_gimbal()
                return home_xy
            time.sleep(0.5)
        raise RuntimeError("Failed to enter OFFBOARD and ARM")


def main():
    default_out = os.path.join(
        os.path.dirname(os.path.abspath(__file__)),
        "results",
        f"detect_{datetime.now().strftime('%Y%m%d_%H%M%S')}",
    )
    p = argparse.ArgumentParser(description="SITL ArUco Fractal detection test (11.0m -> 0.5m, 3s hold).")
    p.add_argument("--pad-x", type=float, default=4.0)
    p.add_argument("--pad-y", type=float, default=-3.5)
    p.add_argument("--pad-z", type=float, default=0.172)
    p.add_argument("--start-alt", type=float, default=11.0)
    p.add_argument("--end-alt", type=float, default=0.5)
    p.add_argument("--step", type=float, default=0.5)
    p.add_argument("--hold-sec", type=float, default=3.0)
    p.add_argument("--out-dir", type=str, default=default_out)
    p.add_argument("--record-video", type=str, default="")
    p.add_argument("--record-only", action="store_true")
    args = p.parse_args()

    img_dir = os.path.join(args.out_dir, "images")
    if not args.record_only:
        os.makedirs(img_dir, exist_ok=True)
    if args.record_video:
        os.makedirs(os.path.dirname(os.path.abspath(args.record_video)), exist_ok=True)
    rclpy.init()
    node = DetectTestNode(record_path=args.record_video, pad_pos=(args.pad_x, args.pad_y, args.pad_z))
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    spin_thread = threading.Thread(target=ex.spin, daemon=True)
    spin_thread.start()
    rows, all_proc_ms = [], []
    used_proc_topic = False

    try:
        hx, hy = node.start_offboard_arm()
        tz = args.pad_z + args.start_alt + 1.0
        node.go_to(hx, hy, tz, tol=0.3, timeout=25.0)
        node.go_to(args.pad_x, args.pad_y, tz, tol=0.25, timeout=25.0)
        if args.record_video:
            node.send_gimbal()
            time.sleep(0.5)
            with node._lock:
                node.recording = True

        print(f"\n{'Alt(m)':>6} | {'Act(m)':>6} | {'XYErr':>6} | {'Det/Tot':>9} | {'Rate%':>6} | {'Min':>6} | {'Avg':>6} | {'P90':>6} | {'Max':>6} | Snapshot")
        print("-" * 98)
        for alt in generate_altitudes(args.start_alt, args.end_alt, args.step):
            with node._lock:
                node.cur_target_alt = alt
                node.in_hold = False
            node.go_to(args.pad_x, args.pad_y, args.pad_z + alt)
            time.sleep(SETTLE_SEC)
            node.send_gimbal()
            with node._lock:
                node.total = node.detected = 0
                node.proc_ms = []
                node.fallback_ms = []
                node.snap = None
                node.in_hold = True
                node.measuring = not args.record_only
            time.sleep(args.hold_sec)
            with node._lock:
                node.in_hold = False
                node.measuring = False
                det, tot, snap, cur = node.detected, node.total, node.snap, node.pos
                p_list = list(node.proc_ms)
                fb_list = list(node.fallback_ms)
                used_proc_topic = used_proc_topic or bool(p_list)

            actual = (cur[2] - args.pad_z) if cur else alt
            xy_err = math.hypot(cur[0] - args.pad_x, cur[1] - args.pad_y) if cur else float("nan")
            if args.record_only:
                print(f"{alt:6.1f} | {actual:6.2f} | {xy_err:6.3f} | {'-':>9s} | {'-':>6s} | {'-':>6s} | {'-':>6s} | {'-':>6s} | {'-':>6s} | recording ({node.video_frames}f)", flush=True)
                continue
            rate = (100.0 * det / tot) if tot else 0.0
            samples = p_list if p_list else fb_list
            all_proc_ms.extend(samples)
            pn, pmin, pavg, pp90, pmax = calc_proc_stats(samples)
            snap_name = f"alt_{alt:04.1f}m.png"
            if snap is not None:
                cv2.imwrite(os.path.join(img_dir, snap_name), image_msg_to_bgr(snap))
            else:
                snap_name = "MISSING"
            fmt = lambda v: f"{v:6.2f}" if math.isfinite(v) else f"{'-':>6s}"
            print(f"{alt:6.1f} | {actual:6.2f} | {xy_err:6.3f} | {det:4d}/{tot:<4d} | {rate:6.1f} | {fmt(pmin)} | {fmt(pavg)} | {fmt(pp90)} | {fmt(pmax)} | {snap_name}", flush=True)
            rows.append({
                "target_alt_m": alt, "actual_alt_m": round(actual, 4),
                "xy_err_m": round(xy_err, 4), "detected": det, "total": tot,
                "rate_pct": round(rate, 2),
                "proc_n": pn,
                "proc_min_ms": round(pmin, 3) if math.isfinite(pmin) else "",
                "proc_mean_ms": round(pavg, 3) if math.isfinite(pavg) else "",
                "proc_p90_ms": round(pp90, 3) if math.isfinite(pp90) else "",
                "proc_max_ms": round(pmax, 3) if math.isfinite(pmax) else "",
                "snapshot": snap_name,
            })

        with node._lock:
            node.recording = False
        csv_path = os.path.splitext(args.record_video)[0] + ".csv" if args.record_video else ""
        if args.record_only:
            print(f"\nRECORDED: {node.video_frames} frames -> {args.record_video} (+ {csv_path})")
        elif rows:
            proc_source = "detect_node compute" if used_proc_topic else "e2e stamp fallback"
            with open(os.path.join(args.out_dir, "detect_report.csv"), "w", newline="") as f:
                w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
                w.writeheader()
                w.writerows(rows)
            save_plot(rows, all_proc_ms, proc_source, os.path.join(args.out_dir, "detect_rate_plot.png"))
            td, ta = sum(r["detected"] for r in rows), sum(r["total"] for r in rows)
            gn, gmin, gavg, gp90, gmax = calc_proc_stats(all_proc_ms)
            print(f"\nOVERALL DETECT: {td}/{ta} ({(100.0 * td / ta) if ta else 0.0:.1f}%)")
            if gn:
                print(f"OVERALL PROC TIME ({gn} frames, {proc_source}): min={gmin:.2f}ms avg={gavg:.2f}ms p90={gp90:.2f}ms max={gmax:.2f}ms")
            print(f"OUTPUT: {args.out_dir}")
        call_srv(node.set_mode_cli, SetMode.Request(custom_mode="AUTO.LAND"))
        return 0
    except KeyboardInterrupt:
        call_srv(node.set_mode_cli, SetMode.Request(custom_mode="AUTO.LAND"))
        return 130
    finally:
        with node._lock:
            node.recording = False
        ex.shutdown()
        spin_thread.join(timeout=2.0)
        if node.video_writer is not None:
            node.video_writer.release()
            node.video_writer = None
        if args.record_video and node.frame_logs:
            csv_path = os.path.splitext(args.record_video)[0] + ".csv"
            with open(csv_path, "w", newline="") as f:
                w = csv.writer(f)
                w.writerow([
                    "frame_idx", "stamp_sec", "target_alt_m", "in_hold",
                    "drone_x_m", "drone_y_m", "drone_z_m", "alt_above_pad_m",
                    "dx_pad_m", "dy_pad_m", "xy_err_m",
                ])
                w.writerows(node.frame_logs)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
