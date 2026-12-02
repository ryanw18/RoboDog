#!/usr/bin/env python3
"""
Usage:
  add_random_obstacles.py worlds/house.sdf worlds/house_obstacles.sdf --count 5 --seed 1
  (--start X Y overrides the robot spawn read from the SDF)

  add_random_obstacles.py ... --no-ensure-path      # allow path-blocking boxes
"""
import argparse
import math
import os
import random
import sys
import xml.etree.ElementTree as ET
from collections import deque

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from generate_map_from_sdf import parse_pose, wall_rectangles

RES = 0.05  # grid cell size [m]


def rect_cells(cx, cy, yaw, sx, sy, ox, oy, w, h):
    """Set of (row, col) cells covered by a rotated rectangle."""
    c, s = math.cos(yaw), math.sin(yaw)
    half = math.hypot(sx, sy) / 2
    cells = set()
    for r in range(max(int((cy - half - oy) / RES), 0), min(int((cy + half - oy) / RES) + 2, h)):
        py = oy + (r + 0.5) * RES - cy
        for col in range(max(int((cx - half - ox) / RES), 0), min(int((cx + half - ox) / RES) + 2, w)):
            px = ox + (col + 0.5) * RES - cx
            if abs(c * px + s * py) <= sx / 2 and abs(-s * px + c * py) <= sy / 2:
                cells.add((r, col))
    return cells


def inflate(cells, radius_m, w, h):
    """Grow blocked cells by the robot radius"""
    n = int(math.ceil(radius_m / RES))
    offsets = [(dr, dc) for dr in range(-n, n + 1) for dc in range(-n, n + 1)
               if dr * dr + dc * dc <= n * n]
    out = set()
    for r, c in cells:
        for dr, dc in offsets:
            if 0 <= r + dr < h and 0 <= c + dc < w:
                out.add((r + dr, c + dc))
    return out


def flood(blocked, start, w, h):
    """All cells reachable from start without crossing a blocked cell."""
    if start in blocked:
        return set()
    seen, q = {start}, deque([start])
    while q:
        r, c = q.popleft()
        for n in ((r + 1, c), (r - 1, c), (r, c + 1), (r, c - 1)):
            if 0 <= n[0] < h and 0 <= n[1] < w and n not in blocked and n not in seen:
                seen.add(n)
                q.append(n)
    return seen


def keeps_path_open(walls_inf, boxes_inf, start, goals, baseline_free, w, h):
    """True if no part of the originally reachable floor got cut off.

    baseline_free = reachable cells with only walls present. After adding boxes
    everything still reachable must be (baseline minus cells the boxes cover),
    and every goal must still be reachable.
    """
    blocked = walls_inf | boxes_inf
    reach = flood(blocked, start, w, h)
    if len(reach) != len(baseline_free - boxes_inf):
        return False
    return all(g in reach for g in goals)


def box_sdf(name, x, y, sx, sy, sz, yaw):
    return f"""
        <model name="{name}">
            <static>true</static>
            <pose>{x:.3f} {y:.3f} {sz / 2:.3f} 0 0 {yaw:.3f}</pose>
            <link name="link">
                <visual name="visual">
                    <geometry><box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box></geometry>
                    <material>
                        <ambient>0.7 0.35 0.1 1</ambient>
                        <diffuse>0.7 0.35 0.1 1</diffuse>
                    </material>
                </visual>
                <collision name="collision">
                    <geometry><box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box></geometry>
                </collision>
            </link>
        </model>
"""


def robot_spawn(sdf_path):
    """(x, y) of the robot's <include> in the world, e.g. the turtlebot3_waffle."""
    world = ET.parse(sdf_path).getroot().find('world')
    for inc in world.findall('include'):
        if 'turtlebot3' in (inc.findtext('uri') or '') or 'turtlebot3' in (inc.findtext('name') or ''):
            pose = parse_pose(inc.find('pose'))
            return pose[0], pose[1]
    raise SystemExit('no robot <include> found in ' + sdf_path + '; pass --start X Y')


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('sdf_in')
    ap.add_argument('sdf_out')
    ap.add_argument('--start', type=float, nargs=2, default=None, metavar=('X', 'Y'))  # default: robot spawn in the SDF
    ap.add_argument('--goal', type=float, nargs=2, action='append', default=[], metavar=('X', 'Y'))
    ap.add_argument('--count', type=int, default=6)
    ap.add_argument('--seed', type=int, default=None)
    ap.add_argument('--min-size', type=float, default=0.3)
    ap.add_argument('--max-size', type=float, default=0.8)
    ap.add_argument('--height', type=float, default=0.5)
    ap.add_argument('--robot-radius', type=float, default=0.25)
    ap.add_argument('--clear-radius', type=float, default=1.0) # keep boxes this far from start and goals [m]
    ap.add_argument('--ensure-path', action=argparse.BooleanOptionalAction, default=True) # reject boxes that block the route
    args = ap.parse_args()
    if args.start is None:
        args.start = robot_spawn(args.sdf_in)

    rng = random.Random(args.seed)
    rects = list(wall_rectangles(args.sdf_in, {'ground_plane'}))

    pts = [(cx, cy) for cx, cy, *_ in rects]
    reach = max(max(sx, sy) for *_, sx, sy in rects)
    ox = min(p[0] for p in pts) - reach
    oy = min(p[1] for p in pts) - reach
    w = int((max(p[0] for p in pts) + reach - ox) / RES) + 1
    h = int((max(p[1] for p in pts) + reach - oy) / RES) + 1

    def to_cell(x, y):
        return int((y - oy) / RES), int((x - ox) / RES)

    walls = set()
    for r in rects:
        walls |= rect_cells(*r, ox, oy, w, h)
    walls_inf = inflate(walls, args.robot_radius, w, h)

    start = to_cell(*args.start)
    goals = [to_cell(*g) for g in args.goal]
    baseline = flood(walls_inf, start, w, h)
    if not baseline:
        raise SystemExit('start point is inside/too close to a wall')
    candidates = sorted(baseline)

    keep_out = [to_cell(*p) for p in [args.start] + args.goal]
    clear_cells = args.clear_radius / RES

    boxes_raw, boxes_inf, models = set(), set(), []
    attempts = 0
    while len(models) < args.count and attempts < args.count * 200:
        attempts += 1
        r, c = rng.choice(candidates)
        x, y = ox + (c + 0.5) * RES, oy + (r + 0.5) * RES
        sx = rng.uniform(args.min_size, args.max_size)
        sy = rng.uniform(args.min_size, args.max_size)
        yaw = rng.uniform(0, math.pi)

        if any(math.hypot(r - kr, c - kc) < clear_cells for kr, kc in keep_out):
            continue
        cells = rect_cells(x, y, yaw, sx, sy, ox, oy, w, h)
        if not cells or cells & walls_inf or cells & boxes_raw:
            continue

        new_inf = boxes_inf | inflate(cells, args.robot_radius, w, h)
        if args.ensure_path and not keeps_path_open(
                walls_inf, new_inf, start, goals, baseline, w, h):
            continue

        boxes_raw |= cells
        boxes_inf = new_inf
        models.append(box_sdf(f'random_obstacle_{len(models)}', x, y, sx, sy, args.height, yaw))

    text = open(args.sdf_in).read()
    i = text.rindex('</world>')
    with open(args.sdf_out, 'w') as f:
        f.write(text[:i] + ''.join(models) + text[i:])
    print(f'wrote {args.sdf_out}: {len(models)}/{args.count} boxes '
          f'(seed={args.seed}, ensure_path={args.ensure_path})')


if __name__ == '__main__':
    main()
