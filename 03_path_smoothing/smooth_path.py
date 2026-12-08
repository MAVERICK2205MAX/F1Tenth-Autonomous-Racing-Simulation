#!/usr/bin/env python3
"""
PCHIP Trajectory Smoother for Track 4 — Stage 3 (03_path_smoothing)
Reads raw_waypoints.csv from 02_path_planning, applies periodic
scipy.interpolate.PchipInterpolator along cumulative arc length, validates
wall clearance against the Track 4 occupancy map, and exports
smoothed_waypoints.csv (index,x,y,yaw_rad) plus a raw-vs-smoothed plot.
"""

import argparse
import csv
import os

import cv2
import matplotlib.pyplot as plt
import numpy as np
import yaml
from scipy.interpolate import PchipInterpolator
from scipy.ndimage import distance_transform_edt


def load_raw_csv(csv_path: str) -> np.ndarray:
    pts = []
    with open(csv_path, "r") as f:
        reader = csv.DictReader(f)
        for row in reader:
            pts.append([float(row["x"]), float(row["y"])])
    if len(pts) < 4:
        raise ValueError(f"Need at least 4 waypoints in {csv_path}, got {len(pts)}")
    return np.asarray(pts, dtype=float)


def pchip_smooth_closed(pts: np.ndarray, ds_out: float = 0.12, downsample_step: int = 3):
    # Downsample raw grid-staircase points so PCHIP doesn't hug 45/90-deg grid corners
    sub = pts[::downsample_step].copy()
    if np.linalg.norm(sub[0] - sub[-1]) > 0.25:
        sub = np.vstack([sub, sub[0]])

    # Pad 3 points on each end for smooth periodic wraparound
    pad = 3
    wrapped = np.vstack([sub[-pad - 1 : -1], sub, sub[1 : pad + 1]])
    diffs = np.linalg.norm(np.diff(wrapped, axis=0), axis=1)
    keep = np.hstack([[True], diffs > 1e-4])
    wrapped = wrapped[keep]

    s = np.hstack([[0.0], np.cumsum(np.linalg.norm(np.diff(wrapped, axis=0), axis=1))])
    s_start = s[pad]
    s_end = s[len(wrapped) - pad - 1]

    px = PchipInterpolator(s, wrapped[:, 0])
    py = PchipInterpolator(s, wrapped[:, 1])

    num_out = max(50, int(round((s_end - s_start) / ds_out)))
    s_eval = np.linspace(s_start, s_end, num_out, endpoint=False)

    x_s = px(s_eval)
    y_s = py(s_eval)
    dx = px(s_eval, 1)
    dy = py(s_eval, 1)
    yaw_rad = np.arctan2(dy, dx)

    return np.column_stack([x_s, y_s, yaw_rad])


def check_clearance(traj: np.ndarray, map_yaml: str):
    if not os.path.exists(map_yaml):
        return None, None
    with open(map_yaml, "r") as f:
        meta = yaml.safe_load(f)
    img_path = os.path.join(os.path.dirname(os.path.abspath(map_yaml)), meta["image"])
    img = cv2.imread(img_path, cv2.IMREAD_GRAYSCALE)
    if img is None:
        return None, None
    res = float(meta["resolution"])
    ox, oy = float(meta["origin"][0]), float(meta["origin"][1])
    h, w = img.shape
    dist_m = distance_transform_edt(img > 240) * res

    clearances = []
    for x, y in traj[:, :2]:
        col = int(round((x - ox) / res))
        row = h - 1 - int(round((y - oy) / res))
        if 0 <= row < h and 0 <= col < w:
            clearances.append(dist_m[row, col])
        else:
            clearances.append(0.0)
    return float(np.min(clearances)), (img, res, ox, oy)


def main():
    repo_root = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
    default_in = os.path.join(repo_root, "02_path_planning", "raw_waypoints.csv")
    default_map = os.path.join(repo_root, "01_mapping", "maps", "track4_map.yaml")
    default_out = os.path.join(os.path.dirname(__file__), "smoothed_waypoints.csv")
    default_plot = os.path.join(os.path.dirname(__file__), "raw_vs_smoothed.png")

    parser = argparse.ArgumentParser(description="PCHIP Path Smoother for Track 4")
    parser.add_argument("--in-csv", default=default_in, help="Input raw_waypoints.csv")
    parser.add_argument("--map", default=default_map, help="Track 4 map YAML for clearance check")
    parser.add_argument("--out", default=default_out, help="Output smoothed_waypoints.csv")
    parser.add_argument("--plot", default=default_plot, help="Output comparison PNG")
    parser.add_argument("--ds", type=float, default=0.12, help="Output waypoint spacing (m)")
    parser.add_argument("--downsample", type=int, default=4, help="Raw waypoint stride before PCHIP")
    args = parser.parse_args()

    raw = load_raw_csv(args.in_csv)
    smoothed = pchip_smooth_closed(raw, ds_out=args.ds, downsample_step=args.downsample)

    os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
    with open(args.out, "w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["index", "x", "y", "yaw_rad"])
        for idx, (x, y, yaw) in enumerate(smoothed):
            writer.writerow([idx, f"{x:.6f}", f"{y:.6f}", f"{yaw:.6f}"])

    min_clr, map_data = check_clearance(smoothed, args.map)

    fig, ax = plt.subplots(figsize=(10, 7))
    if map_data is not None:
        img, res, ox, oy = map_data
        h, w = img.shape
        extent = [ox, ox + w * res, oy, oy + h * res]
        ax.imshow(img, cmap="gray", origin="upper", extent=extent)
    ax.plot(raw[:, 0], raw[:, 1], "--", color="cyan", linewidth=1.2, label=f"Raw A* ({len(raw)} pts)")
    ax.plot(smoothed[:, 0], smoothed[:, 1], "-", color="lime", linewidth=2.0, label=f"PCHIP Smoothed ({len(smoothed)} pts)")
    ax.scatter(smoothed[0, 0], smoothed[0, 1], color="red", s=50, zorder=5, label="Start")
    ax.set_aspect("equal")
    ax.legend(loc="upper right")
    title = "Stage 3: Raw vs. PCHIP Smoothed Trajectory (Track 4)"
    if min_clr is not None:
        title += f" | Min Wall Clearance: {min_clr:.2f} m"
    ax.set_title(title)
    plt.tight_layout()
    plt.savefig(args.plot, dpi=150)
    plt.close(fig)

    print(f"Saved {len(smoothed)} smoothed waypoints to {args.out}")
    if min_clr is not None:
        print(f"Minimum wall clearance along smoothed trajectory: {min_clr:.3f} m")
    print(f"Saved comparison plot to {args.plot}")


if __name__ == "__main__":
    main()
