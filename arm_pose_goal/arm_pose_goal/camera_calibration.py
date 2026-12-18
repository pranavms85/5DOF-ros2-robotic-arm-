#!/usr/bin/env python3
"""
arm_pose_goal / camera_calibration.py

Automatic ground-plane calibration using a single ArUco marker (ID 0,
150 mm side). The 4 detected marker corners are matched to their known
real-world positions to compute the camera-to-world homography, which is
saved so click_to_move / object_pickup load it automatically.

Setup:
  - Print marker ID 0 from dictionary DICT_4X4_50 at EXACTLY 150 mm
    (the outer edge of the black square, not including the white margin).
    Measure it with a ruler after printing -- printer scaling is the usual
    source of error.
  - Lay it FLAT on the same surface the objects sit on, fully visible to
    the camera.

World frame: origin at the marker center, +x = image right, +y = image down
(same handedness as your old 4-click calibration). The base position and
+x direction are still set by clicks in click_to_move / object_pickup, so
the origin choice here doesn't matter.

Run:
    ros2 run arm_pose_goal camera_calibration

When the marker is detected steadily, press ENTER to save. ESC cancels.
"""

from collections import deque

import cv2
import numpy as np

from arm_pose_goal.homography_io import save_homography, HOMOGRAPHY_PATH

MARKER_ID = 0
MARKER_SIZE_M = 0.150
ARUCO_DICT_NAME = "DICT_4X4_50"  # change if your printed marker uses another dictionary
FRAMES_TO_AVERAGE = 30           # corners are averaged over this many consecutive frames

_h = MARKER_SIZE_M / 2.0
# ArUco corner order is clockwise from the marker's top-left:
# top-left, top-right, bottom-right, bottom-left.
WORLD_POINTS = np.array([
    [_h, -_h],
    [-_h, -_h],
    [-_h, _h],
    [_h, _h],
], dtype=np.float32)


def make_detector():
    dict_id = getattr(cv2.aruco, ARUCO_DICT_NAME)
    if hasattr(cv2.aruco, "ArucoDetector"):  # OpenCV >= 4.7
        dictionary = cv2.aruco.getPredefinedDictionary(dict_id)
        detector = cv2.aruco.ArucoDetector(dictionary, cv2.aruco.DetectorParameters())
        return lambda gray: detector.detectMarkers(gray)
    dictionary = cv2.aruco.Dictionary_get(dict_id)  # older OpenCV
    params = cv2.aruco.DetectorParameters_create()
    return lambda gray: cv2.aruco.detectMarkers(gray, dictionary, parameters=params)


def main():
    cap = cv2.VideoCapture(0)
    if not cap.isOpened():
        print("Could not open camera")
        return
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)

    detect = make_detector()
    buffer = deque(maxlen=FRAMES_TO_AVERAGE)
    window_name = "ArUco Calibration"
    cv2.namedWindow(window_name)

    try:
        while True:
            ret, frame = cap.read()
            if not ret:
                print("Failed to read camera")
                break

            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            corners, ids, _ = detect(gray)

            marker_corners = None
            if ids is not None:
                for c, marker_id in zip(corners, ids.flatten()):
                    if marker_id == MARKER_ID:
                        marker_corners = c.reshape(4, 2)
                        break

            if marker_corners is not None:
                buffer.append(marker_corners)
                cv2.polylines(frame, [marker_corners.astype(np.int32)], True, (0, 255, 0), 2)
                for i, (x, y) in enumerate(marker_corners):
                    cv2.circle(frame, (int(x), int(y)), 5, (0, 0, 255), -1)
                    cv2.putText(frame, str(i), (int(x) + 6, int(y) - 6),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)
            else:
                buffer.clear()  # require consecutive detections so the average is stable

            ready = len(buffer) == FRAMES_TO_AVERAGE
            if marker_corners is None:
                status, color = f"Marker ID {MARKER_ID} not found", (0, 0, 255)
            elif not ready:
                status, color = f"Hold still... {len(buffer)}/{FRAMES_TO_AVERAGE}", (0, 255, 255)
            else:
                status, color = "Marker locked -- press ENTER to save", (0, 255, 0)

            cv2.putText(frame, status, (20, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, color, 2)
            cv2.putText(frame, "ESC = cancel", (20, 60),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)

            cv2.imshow(window_name, frame)
            key = cv2.waitKey(1) & 0xFF

            if key == 27:
                print("Calibration cancelled -- nothing saved.")
                break

            if key == 13:
                if not ready:
                    print("Marker not stable yet -- wait for the green 'locked' message.")
                    continue

                avg_corners = np.mean(np.array(buffer), axis=0).astype(np.float32)
                H, _ = cv2.findHomography(avg_corners, WORLD_POINTS)
                if H is None:
                    print("Homography computation failed -- try again.")
                    continue

                # Sanity check: the marker's center pixel should map to ~(0, 0).
                center_px = avg_corners.mean(axis=0).reshape(1, 1, 2).astype(np.float32)
                cx, cy = cv2.perspectiveTransform(center_px, H)[0][0]
                print(f"Check: marker center maps to ({cx:.4f}, {cy:.4f}) m (should be ~0, 0)")

                save_homography(H)
                print("\nCalibration successful! Homography saved to:")
                print(f"  {HOMOGRAPHY_PATH}")
                print("\nclick_to_move / object_pickup will load this automatically. "
                      "Re-run only if the camera or marker plane moves.")
                break
    finally:
        cap.release()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
