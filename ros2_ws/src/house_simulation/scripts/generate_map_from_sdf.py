#!/usr/bin/env python3
"""Rasterize the static walls of a Gazebo SDF world into a Nav2 occupancy map.

Every <model> made of <box> collisions (except the ground plane and the robot)
is drawn as occupied. The interior reachable from --seed is flood-filled as
free space and everything else is left unknown, which is what a clean SLAM map
of the empty floor plan would look like. The map frame equals the Gazebo world
frame, so the robot's spawn pose in the SDF is its pose in the map.

Usage:
  generate_map_from_sdf.py worlds/house.sdf maps/house --seed -3.1 3.45
"""
import argparse
import math
import os
import xml.etree.ElementTree as ET
from collections import deque

FREE, OCCUPIED, UNKNOWN = 254, 0, 205


def parse_pose(elem):
    if elem is None or not elem.text:
        return [0.0] * 6
    vals = [float(v) for v in elem.text.split()]
    return vals + [0.0] * (6 - len(vals))


def compose(a, b):
    """2D compose of poses (x, y, yaw); z/roll/pitch are irrelevant for a floor map."""
    ax, ay, ayaw = a[0], a[1], a[5]
    c, s = math.cos(ayaw), math.sin(ayaw)
    return [ax + c * b[0] - s * b[1], ay + s * b[0] + c * b[1], 0, 0, 0, ayaw + b[5]]


def wall_rectangles(sdf_path, skip):
    """Yield (cx, cy, yaw, sx, sy) for every box collision in the world."""
    world = ET.parse(sdf_path).getroot().find('world')
    for model in world.findall('model'):
        if model.get('name') in skip:
            continue
        mpose = parse_pose(model.find('pose'))
        for link in model.findall('link'):
            lpose = compose(mpose, parse_pose(link.find('pose')))
            for col in link.findall('collision'):
                box = col.find('geometry/box/size')
                if box is None:
                    continue
                p = compose(lpose, parse_pose(col.find('pose')))
                sx, sy, _ = (float(v) for v in box.text.split())
                yield p[0], p[1], p[5], sx, sy


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('sdf')
    ap.add_argument('out', help='output path without extension (writes .pgm and .yaml)')
    ap.add_argument('--resolution', type=float, default=0.05)
    ap.add_argument('--margin', type=float, default=1.0, help='border around walls [m]')
    ap.add_argument('--seed', type=float, nargs=2, required=True, metavar=('X', 'Y'),
                    help='a point inside the building (e.g. the robot spawn)')
    ap.add_argument('--skip', nargs='*', default=['ground_plane'])
    args = ap.parse_args()

    rects = list(wall_rectangles(args.sdf, set(args.skip)))
    if not rects:
        raise SystemExit('no box walls found in ' + args.sdf)

    # World-frame corners of every wall, for bounds and point-in-rectangle tests.
    xs, ys = [], []
    for cx, cy, yaw, sx, sy in rects:
        c, s = math.cos(yaw), math.sin(yaw)
        for dx, dy in ((sx / 2, sy / 2), (-sx / 2, sy / 2), (sx / 2, -sy / 2), (-sx / 2, -sy / 2)):
            xs.append(cx + c * dx - s * dy)
            ys.append(cy + s * dx + c * dy)

    res = args.resolution
    ox, oy = min(xs) - args.margin, min(ys) - args.margin
    w = int(math.ceil((max(xs) + args.margin - ox) / res))
    h = int(math.ceil((max(ys) + args.margin - oy) / res))

    # grid[row][col], row 0 = lowest y (flipped when written to the PGM).
    grid = [[UNKNOWN] * w for _ in range(h)]
    for cx, cy, yaw, sx, sy in rects:
        c, s = math.cos(yaw), math.sin(yaw)
        half = math.hypot(sx, sy) / 2
        c0, c1 = int((cx - half - ox) / res), int((cx + half - ox) / res) + 1
        r0, r1 = int((cy - half - oy) / res), int((cy + half - oy) / res) + 1
        for r in range(max(r0, 0), min(r1, h)):
            py = oy + (r + 0.5) * res - cy
            for col in range(max(c0, 0), min(c1, w)):
                px = ox + (col + 0.5) * res - cx
                lx, ly = c * px + s * py, -s * px + c * py
                if abs(lx) <= sx / 2 and abs(ly) <= sy / 2:
                    grid[r][col] = OCCUPIED

    sc, sr = int((args.seed[0] - ox) / res), int((args.seed[1] - oy) / res)
    if not (0 <= sr < h and 0 <= sc < w) or grid[sr][sc] == OCCUPIED:
        raise SystemExit('seed point is outside the map or inside a wall')
    grid[sr][sc] = FREE
    queue = deque([(sr, sc)])
    while queue:
        r, col = queue.popleft()
        for nr, nc in ((r + 1, col), (r - 1, col), (r, col + 1), (r, col - 1)):
            if 0 <= nr < h and 0 <= nc < w and grid[nr][nc] == UNKNOWN:
                grid[nr][nc] = FREE
                queue.append((nr, nc))
    if any(grid[r][c] == FREE for r in (0, h - 1) for c in range(w)) or \
       any(grid[r][c] == FREE for r in range(h) for c in (0, w - 1)):
        raise SystemExit('flood fill reached the map border: the building is not closed')

    os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
    with open(args.out + '.pgm', 'wb') as f:
        f.write(f'P5\n{w} {h}\n255\n'.encode())
        f.write(bytes(v for row in reversed(grid) for v in row))
    with open(args.out + '.yaml', 'w') as f:
        f.write(f'image: {os.path.basename(args.out)}.pgm\n'
                'mode: trinary\n'
                f'resolution: {res}\n'
                f'origin: [{ox:.3f}, {oy:.3f}, 0.0]\n'
                'negate: 0\n'
                'occupied_thresh: 0.65\n'
                'free_thresh: 0.25\n')
    print(f'wrote {args.out}.pgm/.yaml: {w}x{h} cells @ {res} m, '
          f'origin ({ox:.2f}, {oy:.2f}), {len(rects)} walls')


if __name__ == '__main__':
    main()
