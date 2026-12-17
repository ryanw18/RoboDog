#!/usr/bin/env python3
"""Record and plot moving-obstacle navigation trials for report figures.

Subcommands:
  record  Subscribe to ROS 2 navigation topics and save a JSON log.
  plot    Print quantitative summary metrics and render a 2-panel PNG figure
          (2D trajectory + time-stamped footprint snapshots, and synchronized
          velocity / obstacle-clearance / collision-monitor time series).

Example:
  python3 eval_moving_obstacles.py record \
      --map ros2_ws/src/house_simulation/maps/mo1_office_strip.yaml \
      --out eval_overtake.json

  python3 eval_moving_obstacles.py plot eval_overtake.json \
      --map ros2_ws/src/house_simulation/maps/mo1_office_strip.yaml \
      --out eval_overtake.png --snapshot-dt 8.0
"""

import argparse
import json
import math
from pathlib import Path
import time

import numpy as np
import yaml

# RoboDog + handle + user footprint polygon in base_footprint frame (m),
# matching ros2_ws/src/house_simulation/config/nav2_params.yaml.
ROBODOG_FOOTPRINT = np.array([
    [0.09, 0.155],
    [-0.25, 0.155],
    [-0.78, 0.207],
    [-0.96, 0.12],
    [-1.017, 0.0],
    [-0.96, -0.12],
    [-0.78, -0.207],
    [-0.25, -0.155],
    [0.09, -0.155],
])

STATE_LABELS = {0: "DO_NOTHING", 1: "STOP", 2: "SLOWDOWN", 3: "APPROACH"}


def load_map(yaml_path: Path):
    """Load a ROS 2 2D occupancy map (.yaml + .pgm) for wall masking & plotting."""
    meta = yaml.safe_load(yaml_path.read_text())
    pgm_path = (yaml_path.parent / meta["image"]).resolve()
    raw = pgm_path.read_bytes()

    # Parse binary PGM (P5) header, skipping comments.
    idx = 0
    tokens = []
    while len(tokens) < 4:
        while idx < len(raw) and chr(raw[idx]).isspace():
            idx += 1
        if raw[idx:idx + 1] == b"#":
            idx = raw.index(b"\n", idx) + 1
            continue
        start = idx
        while idx < len(raw) and not chr(raw[idx]).isspace():
            idx += 1
        tokens.append(raw[start:idx].decode("ascii"))
    idx += 1  # single whitespace byte after maxval
    width, height, maxval = int(tokens[1]), int(tokens[2]), int(tokens[3])
    dtype = np.uint8 if maxval < 256 else np.uint16
    img = np.frombuffer(raw, dtype=dtype, count=width * height, offset=idx).reshape(
        (height, width)
    )
    # In trinary maps, dark pixels (low value) are occupied walls.
    occupied = img < int(maxval * (1.0 - float(meta.get("occupied_thresh", 0.65))))
    return {
        "occupied": occupied,
        "resolution": float(meta["resolution"]),
        "origin": [float(v) for v in meta["origin"]],
        "width": width,
        "height": height,
    }


def is_near_static_wall(map_data, x: float, y: float, margin_cells: int = 4) -> bool:
    """Return True if (x, y) in map frame falls near an occupied static map cell."""
    res = map_data["resolution"]
    ox, oy, _ = map_data["origin"]
    h, w = map_data["height"], map_data["width"]
    col = int((x - ox) / res)
    # PGM row 0 is the top (max y) of the map.
    row = h - 1 - int((y - oy) / res)
    if row < 0 or row >= h or col < 0 or col >= w:
        return True
    r0, r1 = max(0, row - margin_cells), min(h, row + margin_cells + 1)
    c0, c1 = max(0, col - margin_cells), min(w, col + margin_cells + 1)
    return bool(np.any(map_data["occupied"][r0:r1, c0:c1]))


def yaw_from_quat(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def run_record(args):
    """Record ROS 2 navigation topics into a JSON log file."""
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
    from nav_msgs.msg import Odometry, Path as NavPath
    from nav2_msgs.msg import CollisionMonitorState
    from sensor_msgs.msg import LaserScan

    map_data = load_map(Path(args.map)) if args.map else None

    class EvalRecorder(Node):
        def __init__(self):
            super().__init__("eval_moving_obstacles_recorder")
            self.t0 = None
            self.pose = None
            self.odom_vel = (0.0, 0.0)
            self.cmd_vel = (0.0, 0.0)
            self.cm_state = 0
            self.plan = []
            self.samples = []

            amcl_qos = QoSProfile(
                depth=10,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
            )
            self.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", self._on_amcl, amcl_qos)
            self.create_subscription(Odometry, "/odom", self._on_odom, 20)
            self.create_subscription(Twist, "/cmd_vel", self._on_cmd, 20)
            self.create_subscription(CollisionMonitorState, "/collision_monitor_state", self._on_cm, 20)
            self.create_subscription(NavPath, "/plan", self._on_plan, 10)
            self.create_subscription(LaserScan, "/scan", self._on_scan, 10)

        def _on_amcl(self, msg):
            p = msg.pose.pose.position
            self.pose = (float(p.x), float(p.y), yaw_from_quat(msg.pose.pose.orientation))

        def _on_odom(self, msg):
            self.odom_vel = (float(msg.twist.twist.linear.x), float(msg.twist.twist.angular.z))

        def _on_cmd(self, msg):
            self.cmd_vel = (float(msg.linear.x), float(msg.angular.z))

        def _on_cm(self, msg):
            self.cm_state = int(msg.action_type)

        def _on_plan(self, msg):
            if not self.plan and msg.poses:
                self.plan = [[float(ps.pose.position.x), float(ps.pose.position.y)] for ps in msg.poses]

        def _on_scan(self, msg):
            if self.pose is None:
                return
            now = time.monotonic()
            if self.t0 is None:
                self.t0 = now
            t = now - self.t0

            rx, ry, ryaw = self.pose
            dyn_pts = []
            d_min = None
            for i, r in enumerate(msg.ranges):
                if not math.isfinite(r) or r < msg.range_min or r >= msg.range_max - 0.05:
                    continue
                ang = ryaw + msg.angle_min + i * msg.angle_increment
                # LaserScan is ~0.07 m ahead of base_footprint; approximate in map frame.
                wx = rx + (r + 0.07) * math.cos(ang)
                wy = ry + (r + 0.07) * math.sin(ang)
                if map_data is not None and is_near_static_wall(map_data, wx, wy):
                    continue
                dyn_pts.append((wx, wy))
                if d_min is None or r < d_min:
                    d_min = float(r)

            obs_centroid = None
            if dyn_pts:
                arr = np.array(dyn_pts)
                obs_centroid = [float(np.mean(arr[:, 0])), float(np.mean(arr[:, 1]))]

            self.samples.append({
                "t": round(t, 3),
                "x": round(rx, 4),
                "y": round(ry, 4),
                "yaw": round(ryaw, 4),
                "v": round(self.odom_vel[0], 4),
                "w": round(self.odom_vel[1], 4),
                "v_cmd": round(self.cmd_vel[0], 4),
                "w_cmd": round(self.cmd_vel[1], 4),
                "cm_state": self.cm_state,
                "d_min": round(d_min, 4) if d_min is not None else None,
                "obs_xy": obs_centroid,
            })

    rclpy.init()
    node = EvalRecorder()
    print(f"Recording to {args.out} (Ctrl+C to stop)...")
    start = time.monotonic()
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
            if args.duration and (time.monotonic() - start) >= args.duration:
                break
    except KeyboardInterrupt:
        pass
    finally:
        payload = {"plan": node.plan, "samples": node.samples}
        Path(args.out).write_text(json.dumps(payload, indent=2))
        print(f"Saved {len(node.samples)} samples to {args.out}")
        node.destroy_node()
        rclpy.shutdown()


def compute_metrics(samples):
    """Compute summary navigation and safety metrics from recorded samples."""
    if len(samples) < 2:
        return {}
    t_total = samples[-1]["t"] - samples[0]["t"]
    xs = np.array([s["x"] for s in samples])
    ys = np.array([s["y"] for s in samples])
    path_len = float(np.sum(np.hypot(np.diff(xs), np.diff(ys))))

    vs = np.array([abs(s["v"]) for s in samples])
    ws = np.array([abs(s["w"]) for s in samples])
    d_mins = [s["d_min"] for s in samples if s["d_min"] is not None]

    stop_count = 0
    prev_state = 0
    slow_time = 0.0
    stop_time = 0.0
    for i, s in enumerate(samples):
        st = s["cm_state"]
        if st == 1 and prev_state != 1:
            stop_count += 1
        if i > 0:
            dt = s["t"] - samples[i - 1]["t"]
            if st == 1:
                stop_time += dt
            elif st == 2:
                slow_time += dt
        prev_state = st

    return {
        "duration_s": round(t_total, 2),
        "path_length_m": round(path_len, 2),
        "min_clearance_m": round(min(d_mins), 3) if d_mins else None,
        "stop_activations": stop_count,
        "stop_time_s": round(stop_time, 2),
        "slowdown_time_s": round(slow_time, 2),
        "peak_v_mps": round(float(np.max(vs)), 3),
        "peak_w_rps": round(float(np.max(ws)), 3),
    }


def run_plot(args):
    """Print metrics and render a 2-panel report figure."""
    import matplotlib.pyplot as plt
    from matplotlib.patches import Polygon

    data = json.loads(Path(args.log).read_text())
    samples = data["samples"]
    plan = data.get("plan", [])
    metrics = compute_metrics(samples)
    print("=== Summary Metrics ===")
    for k, v in metrics.items():
        print(f"  {k}: {v}")

    fig, (ax_map, ax_ts) = plt.subplots(
        2, 1, figsize=(10, 8), gridspec_kw={"height_ratios": [1.3, 1.0]}
    )

    # Top panel: 2D map, plan, trajectory, and time-stamped footprint snapshots.
    if args.map:
        m = load_map(Path(args.map))
        ox, oy, _ = m["origin"]
        extent = [ox, ox + m["width"] * m["resolution"], oy, oy + m["height"] * m["resolution"]]
        ax_map.imshow(m["occupied"], cmap="gray_r", origin="upper", extent=extent, alpha=0.35)

    if plan:
        pa = np.array(plan)
        ax_map.plot(pa[:, 0], pa[:, 1], "--", color="gray", lw=1.2, label="Initial Global Plan")

    xs = np.array([s["x"] for s in samples])
    ys = np.array([s["y"] for s in samples])
    ax_map.plot(xs, ys, "-", color="#1f77b4", lw=2.0, label="Executed Path")

    next_snap = samples[0]["t"]
    cmap = plt.get_cmap("viridis")
    t_span = max(1e-3, samples[-1]["t"] - samples[0]["t"])
    for s in samples:
        if s["t"] + 1e-6 < next_snap and s is not samples[-1]:
            continue
        frac = (s["t"] - samples[0]["t"]) / t_span
        col = cmap(frac)
        c, sn = math.cos(s["yaw"]), math.sin(s["yaw"])
        rot = np.array([[c, -sn], [sn, c]])
        fp = ROBODOG_FOOTPRINT @ rot.T + np.array([s["x"], s["y"]])
        ax_map.add_patch(Polygon(fp, closed=True, facecolor=col, edgecolor="k", alpha=0.55, lw=0.8))
        ax_map.text(s["x"], s["y"] + 0.35, f"{s['t']:.0f}s", fontsize=7, ha="center")
        if s["obs_xy"] is not None:
            ox_p, oy_p = s["obs_xy"]
            ax_map.plot(ox_p, oy_p, "o", color=col, markeredgecolor="r", markersize=7)
        next_snap += args.snapshot_dt

    ax_map.set_aspect("equal")
    ax_map.set_xlabel("X (m)")
    ax_map.set_ylabel("Y (m)")
    ax_map.set_title("2D Trajectory & Time-Stamped Footprint / Obstacle Snapshots")
    ax_map.legend(loc="upper right", fontsize=8)
    ax_map.grid(True, alpha=0.25)

    # Bottom panel: v(t), w(t), d_min(t), and collision_monitor state bands.
    ts = np.array([s["t"] for s in samples])
    vs = np.array([s["v"] for s in samples])
    ws = np.array([s["w"] for s in samples])
    d_mins = np.array([s["d_min"] if s["d_min"] is not None else np.nan for s in samples])

    ax_ts.plot(ts, vs, color="#1f77b4", lw=1.6, label="Linear vel v (m/s)")
    ax_ts.plot(ts, ws, color="#ff7f0e", lw=1.3, alpha=0.85, label="Angular vel w (rad/s)")
    ax_ts.set_xlabel("Time (s)")
    ax_ts.set_ylabel("Velocity (m/s, rad/s)")
    ax_ts.set_ylim(-0.5, 0.5)
    ax_ts.grid(True, alpha=0.25)

    ax_d = ax_ts.twinx()
    ax_d.plot(ts, d_mins, color="#2ca02c", lw=1.4, linestyle="-.", label="Nearest dynamic obstacle (m)")
    ax_d.set_ylabel("Clearance d_min (m)", color="#2ca02c")
    ax_d.set_ylim(0.0, 3.6)

    for i in range(1, len(samples)):
        st = samples[i]["cm_state"]
        if st == 1:
            ax_ts.axvspan(ts[i - 1], ts[i], color="red", alpha=0.18)
        elif st == 2:
            ax_ts.axvspan(ts[i - 1], ts[i], color="gold", alpha=0.18)

    h1, l1 = ax_ts.get_legend_handles_labels()
    h2, l2 = ax_d.get_legend_handles_labels()
    ax_ts.legend(h1 + h2, l1 + l2, loc="upper right", fontsize=8)
    ax_ts.set_title("Velocity, Clearance, and Collision Monitor State (Red=STOP, Yellow=SLOWDOWN)")

    plt.tight_layout()
    out_path = Path(args.out)
    plt.savefig(out_path, dpi=200)
    print(f"Saved figure to {out_path}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="cmd", required=True)

    p_rec = sub.add_parser("record", help="Record ROS 2 navigation topics to JSON.")
    p_rec.add_argument("--map", required=True, help="Path to map YAML (used to mask static walls).")
    p_rec.add_argument("--out", required=True, help="Output JSON path.")
    p_rec.add_argument("--duration", type=float, default=0.0, help="Optional max duration (s).")

    p_plt = sub.add_parser("plot", help="Print metrics and render PNG plot from a JSON log.")
    p_plt.add_argument("log", help="Input JSON path from 'record'.")
    p_plt.add_argument("--map", default="", help="Optional map YAML for background walls.")
    p_plt.add_argument("--out", default="eval_plot.png", help="Output PNG path.")
    p_plt.add_argument("--snapshot-dt", type=float, default=8.0, help="Snapshot interval (s).")

    args = parser.parse_args()
    if args.cmd == "record":
        run_record(args)
    else:
        run_plot(args)


if __name__ == "__main__":
    main()
