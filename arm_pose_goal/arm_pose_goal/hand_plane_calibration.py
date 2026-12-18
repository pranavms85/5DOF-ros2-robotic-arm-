#!/usr/bin/env python3
"""
arm_pose_goal / hand_plane_calibration.py

Calibrates a vertical plane in front of the camera -- the plane your hand
will move around on for fist-teleop -- at a FIXED distance from the base
(TARGET_Y below). Click 4 points whose real-world (x, z) you know (e.g. tape
markers on a wall/board held at that fixed distance), same idea as your
ground-plane calibration but for the (x, z) axes instead of (x, y).

EDIT TARGET_Y and WORLD_POINTS below to match your physical setup, then run:

    ros2 run arm_pose_goal hand_plane_calibration

Click P1, P2, P3, P4 in that exact order, then press ENTER to save. ESC
cancels without saving.
"""

import cv2
import numpy as np

from arm_pose_goal.homography_io import save_homography, _path

# Fixed distance (meters) from the base to this plane. Your hand's up/down
# and left/right position is tracked; depth (y) is always this constant.
TARGET_Y = 0.20

# Known real-world (x, z) coordinates in meters for the 4 points you'll
# click, IN ORDER -- e.g. tape/markers on a board held at y = TARGET_Y.
WORLD_POINTS = np.array([
    [-0.10, 0.10],   # P1
    [0.10, 0.10],    # P2
    [0.10, 0.30],    # P3
    [-0.10, 0.30],   # P4
], dtype=np.float32)


def main():
    cap = cv2.VideoCapture(0)
    if not cap.isOpened():
        print("Could not open camera")
        return

    image_points = []
    window_name = "Hand Plane Calibration"

    def mouse_callback(event, x, y, flags, param):
        if event == cv2.EVENT_LBUTTONDOWN and len(image_points) < 4:
            image_points.append([x, y])
            print(f"Point {len(image_points)}: pixel = ({x}, {y})")

    cv2.namedWindow(window_name)
    cv2.setMouseCallback(window_name, mouse_callback)

    try:
        while True:
            ret, frame = cap.read()
            if not ret:
                print("Failed to read camera")
                break

            display = frame.copy()
            for i, (x, y) in enumerate(image_points):
                cv2.circle(display, (x, y), 7, (0, 255, 0), -1)
                cv2.putText(display, f"P{i + 1}", (x + 10, y - 10),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)

            cv2.putText(display, f"Selected: {len(image_points)}/4 (at y={TARGET_Y:.2f} m)",
                        (20, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
            cv2.putText(display, "Click P1 P2 P3 P4, then ENTER", (20, 60),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)

            cv2.imshow(window_name, display)
            key = cv2.waitKey(1) & 0xFF

            if key == 27:
                print("Calibration cancelled -- nothing saved.")
                break

            if key == 13:
                if len(image_points) != 4:
                    print("You must select exactly 4 points.")
                    continue

                image_points_np = np.array(image_points, dtype=np.float32)
                H, status = cv2.findHomography(image_points_np, WORLD_POINTS)

                if H is None:
                    print("Homography computation failed -- try again with clearer points.")
                    continue

                save_homography(H, name="hand_plane")
                print("\nCalibration successful! Saved to:")
                print(f"  {_path('hand_plane')}")
                print(f"\nRemember: fist_hand_teleop uses target_y={TARGET_Y} by default "
                      "-- pass --ros-args -p target_y:=... if you calibrated at a "
                      "different distance.")
                break
    finally:
        cap.release()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
