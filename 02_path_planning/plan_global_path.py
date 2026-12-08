#!/usr/bin/env python3
"""
Global Path Planner for Track 4 (Sakhir) — Stage 2 (02_path_planning)
Uses A* on the SLAM occupancy grid with a Euclidean Distance Transform (EDT)
wall-clearance cost so the raw path stays safely centered away from barriers.
"""

import argparse
import csv
import heapq
import os
import sys

import cv2
import matplotlib.pyplot as plt
import numpy as np
import yaml
from scipy.ndimage import distance_transform_edt


def load_map(yaml_path: str):
    with open(yaml_path, "r") as f:
        meta = yaml.safe_load(f)
    map_dir = os.path.dirname(os.path.abspath(yaml_path))
    img_path = os.path.join(map_dir, meta["image"])
    img = cv2.imread(img_path, cv2.IMREAD_GRAYSCALE)
    if img is None:
        raise FileNotFoundError(f"Could not read map image: {img_path}")
    resolution = float(meta["resolution"])
    origin = meta["origin"]  # [ox, oy, oyaw]
    return img, resolution, origin


def world_to_grid(wx: float, wy: float, origin, resolution: float, height: int):
    gx = int(round((wx - origin[0]) / resolution))
    gy_from_bottom = int(round((wy - origin[1]) / resolution))
    row = height - 1 - gy_from_bottom
    return row, gx


def grid_to_world(row: int, col: int, origin, resolution: float, height: int):
    wx = origin[0] + (col + 0.5) * resolution
    gy_from_bottom = height - 1 - row
    wy = origin[1] + (gy_from_bottom + 0.5) * resolution
    return wx, wy


def build_costmap(img: np.ndarray, resolution: float, safety_radius_m: float, wall_weight: float):
    # Free space: white pixels (> 240); Occupied/Unknown: <= 240
    free_mask = img > 240
    dist_px = distance_transform_edt(free_mask)
    dist_m = dist_px * resolution

    # Impassable cells within safety_radius_m of walls/unknown
    traversable = dist_m >= safety_radius_m
    # Soft repulsion cost near walls to keep path centered
    penalty = np.where(dist_m > 0.01, wall_weight / (dist_m + 0.15), 1e6)
    return traversable, penalty, dist_m


def astar(traversable: np.ndarray, penalty: np.ndarray, start, goal):
    h, w = traversable.shape
    if not traversable[start]:
        raise ValueError(f"Start cell {start} is not traversable (too close to wall/unknown).")
    if not traversable[goal]:
        raise ValueError(f"Goal cell {goal} is not traversable (too close to wall/unknown).")

    neighbors = [
        (-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
        (-1, -1, 1.4142), (-1, 1, 1.4142), (1, -1, 1.4142), (1, 1, 1.4142),
    ]

    g_score = {start: 0.0}
    came_from = {}
    open_heap = [(np.hypot(goal[0] - start[0], goal[1] - start[1]), 0.0, start)]
    closed = set()

    while open_heap:
        _, g, cur = heapq.heappop(open_heap)
        if cur == goal:
            path = [cur]
            while cur in came_from:
                cur = came_from[cur]
                path.append(cur)
            path.reverse()
            return path

        if cur in closed:
            continue
        closed.add(cur)

        cr, cc = cur
        for dr, dc, step_cost in neighbors:
            nr, nc = cr + dr, cc + dc
            if 0 <= nr < h and 0 <= nc < w and traversable[nr, nc]:
                nxt = (nr, nc)
                if nxt in closed:
                    continue
                tentative_g = g + step_cost + penalty[nr, nc]
                if tentative_g < g_score.get(nxt, float("inf")):
                    g_score[nxt] = tentative_g
                    came_from[nxt] = cur
                    h_cost = np.hypot(goal[0] - nr, goal[1] - nc)
                    heapq.heappush(open_heap, (tentative_g + h_cost, tentative_g, nxt))

    raise RuntimeError("A* failed to find a valid path between start and goal.")


def pick_points_interactively(img: np.ndarray, dist_m: np.ndarray, safety_radius_m: float):
    fig, ax = plt.subplots(figsize=(10, 7))
    ax.imshow(img, cmap="gray", origin="upper")
    ax.contour(dist_m >= safety_radius_m, levels=[0.5], colors="lime", linewidths=0.8)
    ax.set_title("Click 2+ ordered waypoints around the loop (close window when done)")
    pts = plt.ginput(n=-1, timeout=0)
    plt.close(fig)
    if len(pts) < 2:
        raise RuntimeError("Need at least 2 clicked points to plan a path.")
    return [(int(round(y)), int(round(x))) for (x, y) in pts]


def main():
    repo_root = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
    default_map = os.path.join(repo_root, "01_mapping", "maps", "track4_map.yaml")
    default_out = os.path.join(os.path.dirname(__file__), "raw_waypoints.csv")
    default_plot = os.path.join(os.path.dirname(__file__), "raw_path_preview.png")

    parser = argparse.ArgumentParser(description="A* Global Path Planner for Track 4")
    parser.add_argument("--map", default=default_map, help="Path to track4_map.yaml")
    parser.add_argument("--out", default=default_out, help="Output raw waypoints CSV")
    parser.add_argument("--plot", default=default_plot, help="Output preview PNG")
    parser.add_argument("--safety", type=float, default=0.25, help="Min wall clearance (m)")
    parser.add_argument("--wall-weight", type=float, default=1.5, help="Centerline EDT penalty weight")
    parser.add_argument(
        "--anchors",
        nargs="+",
        type=float,
        help="World anchor coordinates x1 y1 x2 y2 ... (closes loop back to x1 y1 if >=3 anchors)",
    )
    parser.add_argument("--open-path", action="store_true", help="Do not close loop back to first anchor")
    args = parser.parse_args()

    img, res, origin = load_map(args.map)
    h, w = img.shape
    traversable, penalty, dist_m = build_costmap(img, res, args.safety, args.wall_weight)

    if args.anchors:
        if len(args.anchors) < 4 or len(args.anchors) % 2 != 0:
            print("Error: --anchors must be pairs of x y (at least 2 points).", file=sys.stderr)
            sys.exit(1)
        grid_anchors = [
            world_to_grid(args.anchors[i], args.anchors[i + 1], origin, res, h)
            for i in range(0, len(args.anchors), 2)
        ]
    else:
        grid_anchors = pick_points_interactively(img, dist_m, args.safety)

    if not args.open_path and len(grid_anchors) >= 3:
        grid_anchors.append(grid_anchors[0])

    full_grid_path = []
    for i in range(len(grid_anchors) - 1):
        seg = astar(traversable, penalty, grid_anchors[i], grid_anchors[i + 1])
        if i > 0:
            seg = seg[1:]
        full_grid_path.extend(seg)

    world_pts = [grid_to_world(r, c, origin, res, h) for (r, c) in full_grid_path]

    os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
    with open(args.out, "w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["index", "x", "y"])
        for idx, (wx, wy) in enumerate(world_pts):
            writer.writerow([idx, f"{wx:.6f}", f"{wy:.6f}"])

    # Save comparison preview over map
    fig, ax = plt.subplots(figsize=(10, 7))
    ax.imshow(img, cmap="gray", origin="upper")
    rows = [p[0] for p in full_grid_path]
    cols = [p[1] for p in full_grid_path]
    ax.plot(cols, rows, color="cyan", linewidth=1.8, label=f"Raw A* Path ({len(world_pts)} pts)")
    ax.scatter([p[1] for p in grid_anchors], [p[0] for p in grid_anchors], c="red", s=35, zorder=5, label="Anchors")
    ax.legend(loc="upper right")
    ax.set_title("Stage 2: Track 4 Raw Global Path (A* + EDT Wall Clearance)")
    plt.tight_layout()
    plt.savefig(args.plot, dpi=150)
    plt.close(fig)

    print(f"Saved {len(world_pts)} raw waypoints to {args.out}")
    print(f"Saved preview image to {args.plot}")


if __name__ == "__main__":
    main()
