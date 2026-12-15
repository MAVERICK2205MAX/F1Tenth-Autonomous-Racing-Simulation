#!/usr/bin/env python3
"""Verify Ubuntu/ROS 2 Humble/Python dependencies before running Track 4."""

import importlib
import shutil
import os

REQUIRED_PKGS = ["numpy", "scipy", "PIL", "yaml", "matplotlib"]
REQUIRED_PATHS = [
    "/opt/ros/humble/setup.bash",
    os.path.expanduser("~/autodrive_ws/install/setup.bash"),
]

missing_pkgs = []
for pkg in REQUIRED_PKGS:
    try:
        importlib.import_module(pkg)
    except ImportError:
        missing_pkgs.append(pkg)

missing_paths = [p for p in REQUIRED_PATHS if not os.path.exists(p)]

print("Python packages:", "OK" if not missing_pkgs else f"MISSING {missing_pkgs}")
print("ROS 2 paths:", "OK" if not missing_paths else f"MISSING {missing_paths}")
print("ffmpeg:", shutil.which("ffmpeg") or "NOT FOUND (optional)")
