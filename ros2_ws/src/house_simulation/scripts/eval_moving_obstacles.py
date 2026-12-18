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


def is_near_static_wall(map_data, x: float, y: float, margin_cells: int = 8) -> bool:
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
            self.plans = []
            self._last_plan_t = -1.0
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
            if not msg.poses:
                return
            pts = [[round(float(ps.pose.position.x), 3), round(float(ps.pose.position.y), 3)] for ps in msg.poses]
            if not self.plan:
                self.plan = pts
            now = time.monotonic()
            if self.t0 is None:
                self.t0 = now
            t = round(now - self.t0, 3)
            if not self.plans or (t - self._last_plan_t) >= 0.5:
                self.plans.append({"t": t, "poses": pts})
                self._last_plan_t = t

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
            if len(dyn_pts) >= 4:
                arr = np.array(dyn_pts)
                # Pick the densest compact cluster (radius 0.45 m) so stray wall rays
                # elsewhere in the room cannot pull the obstacle centroid off-path.
                dists = np.hypot(arr[:, 0:1] - arr[:, 0], arr[:, 1:2] - arr[:, 1])
                counts = np.sum(dists <= 0.45, axis=1)
                best_idx = int(np.argmax(counts))
                if counts[best_idx] >= 4:
                    cluster = arr[dists[best_idx] <= 0.45]
                    obs_centroid = [float(np.median(cluster[:, 0])), float(np.median(cluster[:, 1]))]
                    c_dists = np.hypot(cluster[:, 0] - rx, cluster[:, 1] - ry)
                    d_min = float(np.min(c_dists))
                else:
                    d_min = None
            else:
                d_min = None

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
        payload = {"plan": node.plan, "plans": node.plans, "samples": node.samples}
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


def _load_sdf_moving_objects(sdf_path: Path):
    """Parse MovingObjects waypoints/speeds from an SDF world file."""
    import xml.etree.ElementTree as ET

    root = ET.parse(sdf_path).getroot()
    objs = []
    for obj_el in root.findall(".//object"):
        speed_el = obj_el.find("speed")
        mode_el = obj_el.find("mode")
        if speed_el is None:
            continue
        speed = float(speed_el.text.strip())
        mode = mode_el.text.strip() if mode_el is not None else "patrol"
        wps = []
        for wp in obj_el.findall("waypoint"):
            wps.append((
                float(wp.attrib["x"]),
                float(wp.attrib["y"]),
                float(wp.attrib.get("dwell", "0.0")),
            ))
        if len(wps) >= 2:
            objs.append({"speed": speed, "mode": mode, "waypoints": wps})
    return objs


def _eval_sdf_object(obj, t_sim: float):
    """Evaluate (x, y) of a MovingObjects entry at simulation time t_sim."""
    wps = obj["waypoints"]
    speed = max(1e-6, obj["speed"])
    # Build forward segment schedule; patrol reverses back to start.
    seq = list(wps)
    if obj["mode"] == "patrol" and len(wps) > 2:
        seq = list(wps) + list(reversed(wps[:-1]))

    segs = []
    total_t = 0.0
    for i in range(len(seq) - 1):
        x0, y0, _ = seq[i]
        x1, y1, d1 = seq[i + 1]
        dist = math.hypot(x1 - x0, y1 - y0)
        move_t = dist / speed
        segs.append((x0, y0, x1, y1, move_t, d1))
        total_t += move_t + d1
    if total_t <= 0.0:
        return wps[0][0], wps[0][1]

    t_mod = t_sim % total_t
    acc = 0.0
    for x0, y0, x1, y1, move_t, d1 in segs:
        if t_mod <= acc + move_t:
            u = (t_mod - acc) / max(1e-9, move_t)
            return x0 + u * (x1 - x0), y0 + u * (y1 - y0)
        acc += move_t
        if t_mod <= acc + d1:
            return x1, y1
        acc += d1
    return seq[-1][0], seq[-1][1]


def _estimate_sim_offset(samples, sdf_objs) -> float:
    """Find sim_offset (t_sim = t + offset) best matching recorded obs_xy."""
    pts = [(s["t"], s["obs_xy"]) for s in samples if s.get("obs_xy") is not None]
    if not pts or not sdf_objs:
        return 0.0
    best_off, best_err = 0.0, float("inf")
    for off in np.linspace(0.0, 60.0, 121):
        errs = []
        for t, (ox, oy) in pts:
            d_best = min(
                math.hypot(px - ox, py - oy)
                for px, py in (_eval_sdf_object(o, t + off) for o in sdf_objs)
            )
            errs.append(d_best)
        med = float(np.median(errs))
        if med < best_err:
            best_err = med
            best_off = float(off)
    return best_off


def _render_gif(args, samples, plan, plans, m, sdf_objs, sim_offset: float):
    """Render an animated GIF of the trajectory, footprint, active plan, and SDF obstacle."""
    import io
    import matplotlib.pyplot as plt
    from matplotlib.patches import Circle, Polygon
    from PIL import Image

    ts = np.array([s["t"] for s in samples])
    xs_all = np.array([s["x"] for s in samples])
    ys_all = np.array([s["y"] for s in samples])

    frame_ts = np.arange(ts[0], ts[-1] + 1e-6, args.gif_dt)
    if frame_ts[-1] < ts[-1] - 0.25:
        frame_ts = np.append(frame_ts, ts[-1])

    frames = []
    fig, ax = plt.subplots(1, 1, figsize=(9.5, 5.2))
    extent = None
    if m is not None:
        ox, oy, _ = m["origin"]
        extent = [ox, ox + m["width"] * m["resolution"], oy, oy + m["height"] * m["resolution"]]

    for t_target in frame_ts:
        idx = int(np.argmin(np.abs(ts - t_target)))
        s = samples[idx]
        ax.clear()

        if m is not None:
            ax.imshow(m["occupied"], cmap="gray_r", origin="upper", extent=extent, alpha=0.4)

        ax.plot(xs_all[:idx + 1], ys_all[:idx + 1], "-", color="#1f77b4", lw=2.0, label="Executed Path", zorder=3)

        active_plan = plan
        if plans:
            for p_entry in plans:
                if p_entry["t"] <= s["t"] + 1e-6:
                    active_plan = p_entry["poses"]
                else:
                    break
        if active_plan:
            pa = np.array(active_plan)
            ax.plot(pa[:, 0], pa[:, 1], "--", color="#ff7f0e", lw=1.6, label="Active Planned Path", zorder=4)

        c, sn = math.cos(s["yaw"]), math.sin(s["yaw"])
        rot = np.array([[c, -sn], [sn, c]])
        fp = ROBODOG_FOOTPRINT @ rot.T + np.array([s["x"], s["y"]])
        ax.add_patch(Polygon(fp, closed=True, facecolor="#2ca02c", edgecolor="k", alpha=0.7, lw=0.9, label="RoboDog + User", zorder=5))

        for oi, obj in enumerate(sdf_objs):
            ox_gt, oy_gt = _eval_sdf_object(obj, s["t"] + sim_offset)
            ax.add_patch(Circle((ox_gt, oy_gt), radius=0.25, facecolor="#d62728", edgecolor="#8b0000", alpha=0.85, lw=1.2, label="Moving Obstacle (GT)" if oi == 0 else None, zorder=6))

        ax.set_title(f"t = {s['t']:.1f} s  |  v = {s['v']:.2f} m/s, w = {s['w']:.2f} rad/s", fontsize=11, fontweight="bold")
        ax.set_aspect("equal")
        ax.set_xlabel("X (m)")
        ax.set_ylabel("Y (m)")
        ax.legend(loc="upper right", fontsize=8, framealpha=0.92)
        ax.grid(True, alpha=0.25)
        plt.tight_layout()

        buf = io.BytesIO()
        fig.savefig(buf, format="png", dpi=130)
        buf.seek(0)
        frames.append(Image.open(buf).convert("P", palette=Image.ADAPTIVE))

    plt.close(fig)
    out_path = Path(args.gif)
    frames[0].save(
        out_path, save_all=True, append_images=frames[1:],
        duration=int(1000 / max(1, args.gif_fps)), loop=0,
    )
    print(f"Saved {len(frames)}-frame GIF to {out_path} (sim_offset={sim_offset:.2f}s)")


def _render_grid_plot(args, samples, plan, plans, m, cleaned_obs, cleaned_d_mins, sdf_objs=None, sim_offset: float = 0.0):
    """Render a 2x2 grid of 4 time steps showing footprint, obstacle, and active plan."""
    import matplotlib.pyplot as plt
    from matplotlib.patches import Circle, Polygon

    ts = np.array([s["t"] for s in samples])
    if args.grid_times is not None:
        target_ts = list(args.grid_times)
    else:
        # Auto-pick 4 timestamps centered around the closest obstacle encounter if present.
        valid_d = [(i, d) for i, d in enumerate(cleaned_d_mins) if d is not None]
        if valid_d:
            min_i = min(valid_d, key=lambda x: x[1])[0]
            t_enc = ts[min_i]
            t_lo = max(ts[0] + 1.0, t_enc - 8.0)
            t_hi = min(ts[-1] - 1.0, t_enc + 10.0)
            target_ts = list(np.linspace(t_lo, t_hi, 4))
        else:
            target_ts = list(np.linspace(ts[0] + 0.15 * (ts[-1] - ts[0]), ts[-1] - 0.1 * (ts[-1] - ts[0]), 4))

    fig, axes = plt.subplots(2, 2, figsize=(10.0, 6.8), sharex=True, sharey=True)
    axes_flat = list(axes.flat)

    xs_all = np.array([s["x"] for s in samples])
    ys_all = np.array([s["y"] for s in samples])

    for panel_idx, (ax, t_target) in enumerate(zip(axes_flat, target_ts)):
        idx = int(np.argmin(np.abs(ts - t_target)))
        s = samples[idx]
        obs = cleaned_obs[idx]

        if m is not None:
            ox, oy, _ = m["origin"]
            extent = [ox, ox + m["width"] * m["resolution"], oy, oy + m["height"] * m["resolution"]]
            ax.imshow(m["occupied"], cmap="gray_r", origin="upper", extent=extent, alpha=0.4)

        # Executed path up to this timestamp.
        ax.plot(xs_all[:idx + 1], ys_all[:idx + 1], "-", color="#1f77b4", lw=2.0, label="Executed Path", zorder=3)

        # Active global plan at or just before this timestamp.
        active_plan = plan
        if plans:
            for p_entry in plans:
                if p_entry["t"] <= s["t"] + 1e-6:
                    active_plan = p_entry["poses"]
                else:
                    break
        if active_plan:
            pa = np.array(active_plan)
            ax.plot(pa[:, 0], pa[:, 1], "--", color="#ff7f0e", lw=1.6, label="Active Planned Path", zorder=4)

        # RoboDog + user footprint at this timestamp.
        c, sn = math.cos(s["yaw"]), math.sin(s["yaw"])
        rot = np.array([[c, -sn], [sn, c]])
        fp = ROBODOG_FOOTPRINT @ rot.T + np.array([s["x"], s["y"]])
        ax.add_patch(Polygon(fp, closed=True, facecolor="#2ca02c", edgecolor="k", alpha=0.65, lw=0.9, label="RoboDog + User", zorder=5))

        # Obstacle position at this timestamp (0.25 m radius circle).
        if sdf_objs:
            for oi, obj in enumerate(sdf_objs):
                t_sim = s["t"] + sim_offset
                if panel_idx == 3:
                    # Keep the obstacle at its final forward waypoint once reached (don't patrol back).
                    wps = obj["waypoints"]
                    spd = max(1e-6, obj["speed"])
                    fwd_t = sum(
                        math.hypot(wps[j + 1][0] - wps[j][0], wps[j + 1][1] - wps[j][1]) / spd + wps[j + 1][2]
                        for j in range(len(wps) - 1)
                    )
                    if t_sim >= fwd_t - wps[-1][2]:
                        ox_gt, oy_gt = wps[-1][0], wps[-1][1]
                    else:
                        ox_gt, oy_gt = _eval_sdf_object(obj, t_sim)
                else:
                    ox_gt, oy_gt = _eval_sdf_object(obj, t_sim)
                ax.add_patch(Circle((ox_gt, oy_gt), radius=0.25, facecolor="#d62728", edgecolor="#8b0000", alpha=0.85, lw=1.2, label="Moving Obstacle" if oi == 0 else None, zorder=6))
                if panel_idx < 3:
                    nx_gt, ny_gt = _eval_sdf_object(obj, t_sim + 0.5)
                    dx, dy = nx_gt - ox_gt, ny_gt - oy_gt
                    dist = math.hypot(dx, dy)
                    if dist > 1e-3:
                        arrow_len = 1.1
                        ax.annotate(
                            "",
                            xy=(ox_gt + (dx / dist) * arrow_len, oy_gt + (dy / dist) * arrow_len),
                            xytext=(ox_gt, oy_gt),
                            arrowprops=dict(
                                arrowstyle="-|>,head_width=0.25,head_length=0.4",
                                color="#8b0000", lw=1.8, shrinkA=6, shrinkB=0,
                            ),
                            zorder=7,
                        )
        elif obs is not None:
            ax.add_patch(Circle((obs[0], obs[1]), radius=0.25, facecolor="#d62728", edgecolor="#8b0000", alpha=0.85, lw=1.2, label="Moving Obstacle", zorder=6))

        state_tag = ""
        if s["cm_state"] == 1:
            state_tag = " [STOP]"
        elif s["cm_state"] == 2:
            state_tag = " [SLOWDOWN]"
        ax.set_title(f"t = {s['t']:.1f} s{state_tag}", fontsize=10, fontweight="bold")
        ax.set_aspect("equal")
        ax.grid(True, alpha=0.25)
        if panel_idx >= 2:
            ax.set_xlabel("X (m)")
        if panel_idx % 2 == 0:
            ax.set_ylabel("Y (m)")

    handles, labels = axes_flat[0].get_legend_handles_labels()
    # Ensure Moving Obstacle appears in legend even if not visible in panel 0.
    for ax in axes_flat[1:]:
        h, l = ax.get_legend_handles_labels()
        for hi, li in zip(h, l):
            if li not in labels:
                handles.append(hi)
                labels.append(li)
    fig.legend(handles, labels, loc="upper center", ncol=4, fontsize=9, framealpha=0.95, bbox_to_anchor=(0.52, 0.99))
    fig.subplots_adjust(left=0.07, right=0.98, top=0.89, bottom=0.08, wspace=0.05, hspace=0.16)
    out_path = Path(args.out)
    plt.savefig(out_path, dpi=200)
    print(f"Saved 2x2 grid figure to {out_path}")


def run_plot(args):
    """Print metrics and render a 2D trajectory report figure."""
    import matplotlib.pyplot as plt
    from matplotlib.patches import Polygon

    data = json.loads(Path(args.log).read_text())
    samples = data["samples"]
    plan = data.get("plan", [])
    plans = data.get("plans", [])

    m = load_map(Path(args.map)) if args.map else None
    # Filter out stray wall-leakage samples when a map is provided.
    cleaned_d_mins = []
    cleaned_obs = []
    for s in samples:
        obs = s.get("obs_xy")
        d = s.get("d_min")
        if obs is not None and m is not None and is_near_static_wall(m, obs[0], obs[1], margin_cells=8):
            obs = None
            d = None
        cleaned_obs.append(obs)
        cleaned_d_mins.append(d)

    metrics = compute_metrics([
        {**s, "d_min": d} for s, d in zip(samples, cleaned_d_mins)
    ])
    print("=== Summary Metrics ===")
    for k, v in metrics.items():
        print(f"  {k}: {v}")

    sdf_objs = _load_sdf_moving_objects(Path(args.sdf)) if args.sdf else []
    if sdf_objs:
        sim_offset = args.sim_offset if args.sim_offset is not None else _estimate_sim_offset(samples, sdf_objs)
    else:
        sim_offset = 0.0

    if args.gif:
        _render_gif(args, samples, plan, plans, m, sdf_objs, sim_offset)
        return

    if args.grid or args.grid_times is not None:
        _render_grid_plot(args, samples, plan, plans, m, cleaned_obs, cleaned_d_mins, sdf_objs=sdf_objs, sim_offset=sim_offset)
        return

    fig, ax_map = plt.subplots(1, 1, figsize=(10.5, 5.5))

    # 2D map, plan, trajectory, and time-stamped footprint snapshots.
    if m is not None:
        ox, oy, _ = m["origin"]
        extent = [ox, ox + m["width"] * m["resolution"], oy, oy + m["height"] * m["resolution"]]
        ax_map.imshow(m["occupied"], cmap="gray_r", origin="upper", extent=extent, alpha=0.4)

    if plan:
        pa = np.array(plan)
        ax_map.plot(pa[:, 0], pa[:, 1], "--", color="#666666", lw=1.3, label="Initial Global Plan")

    xs = np.array([s["x"] for s in samples])
    ys = np.array([s["y"] for s in samples])
    ax_map.plot(xs, ys, "-", color="#1f77b4", lw=2.2, label="Executed Path", zorder=3)

    next_snap = samples[0]["t"]
    cmap = plt.get_cmap("viridis")
    t_span = max(1e-3, samples[-1]["t"] - samples[0]["t"])
    obs_snaps = []
    label_bbox = dict(boxstyle="round,pad=0.15", facecolor="white", edgecolor="none", alpha=0.75)

    for s, obs in zip(samples, cleaned_obs):
        if s["t"] + 1e-6 < next_snap and s is not samples[-1]:
            continue
        frac = (s["t"] - samples[0]["t"]) / t_span
        col = cmap(frac)
        c, sn = math.cos(s["yaw"]), math.sin(s["yaw"])
        rot = np.array([[c, -sn], [sn, c]])
        fp = ROBODOG_FOOTPRINT @ rot.T + np.array([s["x"], s["y"]])
        ax_map.add_patch(Polygon(fp, closed=True, facecolor=col, edgecolor="k", alpha=0.65, lw=0.8, zorder=4))
        # Alternate/offset label below when robot is curving upward so it stays clear of the path.
        y_off = -0.52 if s["y"] > 0.3 else 0.42
        ax_map.text(
            s["x"], s["y"] + y_off, f"{s['t']:.0f}s",
            fontsize=7.5, ha="center", va="center", bbox=label_bbox, zorder=6,
        )
        if obs is not None:
            obs_snaps.append((obs[0], obs[1], col, s["t"]))
        next_snap += args.snapshot_dt

    if args.manual_obstacle is not None:
        mx0, my0, mx1, my1 = args.manual_obstacle
        n_dots = max(2, args.obstacle_dots)
        pts_x = np.linspace(mx0, mx1, n_dots)
        pts_y = np.linspace(my0, my1, n_dots)
        for idx_o, (ox_p, oy_p) in enumerate(zip(pts_x, pts_y)):
            ax_map.plot(
                ox_p, oy_p, "o", color="#d62728", markeredgecolor="#8b0000",
                markeredgewidth=1.2, markersize=8, zorder=5,
                label="Moving Obstacle Path" if idx_o == 0 else None,
            )
            if idx_o < n_dots - 1:
                nx_p, ny_p = pts_x[idx_o + 1], pts_y[idx_o + 1]
                ax_map.annotate(
                    "", xy=(nx_p, ny_p), xytext=(ox_p, oy_p),
                    arrowprops=dict(
                        arrowstyle="-|>,head_width=0.25,head_length=0.4",
                        color="#d62728", lw=1.8, shrinkA=7, shrinkB=7,
                    ),
                    zorder=4,
                )
    elif obs_snaps:
        for idx_o, (ox_p, oy_p, col, t_o) in enumerate(obs_snaps):
            ax_map.plot(
                ox_p, oy_p, "o", color=col, markeredgecolor="#d62728",
                markeredgewidth=1.6, markersize=7.5, zorder=5,
                label="Obstacle (color-matched time)" if idx_o == 0 else None,
            )
            ax_map.text(
                ox_p + 0.35, oy_p, f"{t_o:.0f}s",
                fontsize=7, color="#a00000", ha="left", va="center", bbox=label_bbox, zorder=6,
            )

    ax_map.set_aspect("equal")
    ax_map.set_xlabel("X (m)")
    ax_map.set_ylabel("Y (m)")
    ax_map.set_title("2D Trajectory & Time-Stamped Footprint / Obstacle Snapshots")
    ax_map.legend(loc="upper right", fontsize=8, framealpha=0.9)
    ax_map.grid(True, alpha=0.25)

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
    p_plt.add_argument(
        "--manual-obstacle", type=float, nargs=4, metavar=("X0", "Y0", "X1", "Y1"),
        default=None, help="Draw a straight-line obstacle path with dots and arrows from (X0,Y0) to (X1,Y1).",
    )
    p_plt.add_argument("--obstacle-dots", type=int, default=5, help="Number of dots for --manual-obstacle.")
    p_plt.add_argument("--grid", action="store_true", help="Render a 2x2 4-timestep reaction grid.")
    p_plt.add_argument(
        "--grid-times", type=float, nargs=4, metavar=("T1", "T2", "T3", "T4"),
        default=None, help="4 timestamps (s) for the 2x2 reaction grid.",
    )
    p_plt.add_argument("--sdf", default="", help="Optional SDF world file for exact ground-truth obstacle positions.")
    p_plt.add_argument("--sim-offset", type=float, default=None, help="Optional time offset (s) between log t=0 and SDF sim t=0.")
    p_plt.add_argument("--gif", default="", help="Output GIF path showing full progression.")
    p_plt.add_argument("--gif-dt", type=float, default=1.0, help="Seconds between GIF frames.")
    p_plt.add_argument("--gif-fps", type=int, default=4, help="GIF playback FPS.")

    args = parser.parse_args()
    if args.cmd == "record":
        run_record(args)
    else:
        run_plot(args)


if __name__ == "__main__":
    main()
