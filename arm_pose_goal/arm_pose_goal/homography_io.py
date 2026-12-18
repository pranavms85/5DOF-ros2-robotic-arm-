"""
arm_pose_goal / homography_io.py

Shared save/load for camera-to-world homography matrices. Supports multiple
named calibrations (e.g. "ground" for click_to_move, "hand_plane" for
hand teleop) stored outside the workspace (~/.arm_pose_goal/) so they
survive colcon rebuilds and don't need re-running every session.

name="ground" keeps the original filename (homography.npy) for backwards
compatibility with calibrations you've already saved.
"""

import os
import numpy as np

HOMOGRAPHY_DIR = os.path.expanduser("~/.arm_pose_goal")


def _path(name="ground"):
    if name == "ground":
        return os.path.join(HOMOGRAPHY_DIR, "homography.npy")
    return os.path.join(HOMOGRAPHY_DIR, f"homography_{name}.npy")


def save_homography(H, name="ground"):
    os.makedirs(HOMOGRAPHY_DIR, exist_ok=True)
    np.save(_path(name), H)


def load_homography(name="ground"):
    path = _path(name)
    if not os.path.exists(path):
        return None
    return np.load(path)


# Kept for backwards compatibility with existing imports.
HOMOGRAPHY_PATH = _path("ground")
