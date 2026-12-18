#!/usr/bin/env python3
"""
arm_pose_goal / fist_hand_teleop.py

Right hand only, and only while it's a closed fist: tracks your palm center
on a fixed vertical plane (calibrated via hand_plane_calibration.py) and
sends the arm there as (x, z), with y held at a constant distance
(target_y). Open your hand or move it off-screen and it stops sending new
goals (arm holds its last commanded position).

Requires mediapipe:
    pip install mediapipe --break-system-packages

Run (after hand_plane_calibration has been run at least once):
    ros2 run arm_pose_goal fist_hand_teleop

If your right hand is being read as "Left" (mediapipe's handedness label can
come out mirrored depending on camera orientation), override with:
    ros2 run arm_pose_goal fist_hand_teleop --ros-args -p hand_label:=Left
"""

import time

import cv2
import numpy as np
import mediapipe as mp

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient

from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from builtin_interfaces.msg import Duration

from arm_pose_goal.analytik import move_to_xyz
from arm_pose_goal.homography_io import load_homography, _path

# Finger [tip, pip] landmark index pairs (thumb excluded -- harder to judge
# reliably with this simple heuristic, 4 fingers is enough to be robust).
FINGER_JOINTS = [(8, 6), (12, 10), (16, 14), (20, 18)]
WRIST = 0
MIDDLE_MCP = 9


def is_fist_closed(landmarks):
    """landmarks: list of (x, y) in image pixel coords. True if curled."""
    curled = 0
    for tip_idx, pip_idx in FINGER_JOINTS:
        tip_y = landmarks[tip_idx][1]
        pip_y = landmarks[pip_idx][1]
        if tip_y >= pip_y:  # tip not clearly above (extended past) the pip -> curled
            curled += 1
    return curled >= 3


class FistHandTeleop(Node):
    def __init__(self):
        super().__init__("fist_hand_teleop")

        self.declare_parameter("controller_name", "arm_controller")
        self.declare_parameter("joint_names", ["base", "shoulder", "elbow", "wrist"])
        self.declare_parameter("target_y", 0.20)
        self.declare_parameter("duration_sec", 0.6)
        self.declare_parameter("min_send_interval_sec", 0.5)
        self.declare_parameter("min_move_m", 0.01)
        self.declare_parameter("camera_index", 0)
        self.declare_parameter("hand_label", "Right")

        self.H = load_homography(name="hand_plane")
        if self.H is None:
            self.get_logger().error(
                f"No hand-plane homography found at {_path('hand_plane')}. Run "
                "'ros2 run arm_pose_goal hand_plane_calibration' first."
            )
            raise RuntimeError("Hand plane not calibrated yet.")

        controller_name = self.get_parameter("controller_name").value
        self._client = ActionClient(
            self, FollowJointTrajectory, f"/{controller_name}/follow_joint_trajectory"
        )

        self.last_sent_xz = None
        self.last_sent_time = 0.0

    def pixel_to_xz(self, x, y):
        pixel = np.array([[[x, y]]], dtype=np.float32)
        world = cv2.perspectiveTransform(pixel, self.H.astype(np.float32))
        return float(world[0][0][0]), float(world[0][0][1])

    def maybe_send_goal(self, x, z):
        now = time.time()
        min_interval = self.get_parameter("min_send_interval_sec").value
        min_move = self.get_parameter("min_move_m").value

        if now - self.last_sent_time < min_interval:
            return
        if self.last_sent_xz is not None:
            dx = x - self.last_sent_xz[0]
            dz = z - self.last_sent_xz[1]
            if (dx * dx + dz * dz) ** 0.5 < min_move:
                return

        y = self.get_parameter("target_y").value
        result = move_to_xyz(x, y, z)
        if result is None:
            self.get_logger().warn(
                f"Fist target x={x:.3f} y={y:.3f} z={z:.3f} unreachable, skipping."
            )
            return

        base_ang, biceps_ang, forearm_ang, palm_ang = result
        controller_name = self.get_parameter("controller_name").value
        if not self._client.server_is_ready():
            self.get_logger().warn(f"{controller_name} action server not ready, skipping.")
            return

        joint_names = list(self.get_parameter("joint_names").value)
        duration_sec = float(self.get_parameter("duration_sec").value)

        goal_msg = FollowJointTrajectory.Goal()
        goal_msg.trajectory = JointTrajectory()
        goal_msg.trajectory.joint_names = joint_names
        point = JointTrajectoryPoint()
        point.positions = [base_ang, biceps_ang, forearm_ang, palm_ang]
        point.time_from_start = Duration(sec=int(duration_sec))
        goal_msg.trajectory.points = [point]

        self._client.send_goal_async(goal_msg)  # fire-and-forget for teleop responsiveness

        self.last_sent_xz = (x, z)
        self.last_sent_time = now
        self.get_logger().info(f"Fist target sent: x={x:.3f} y={y:.3f} z={z:.3f}")


def main():
    rclpy.init()
    try:
        node = FistHandTeleop()
    except RuntimeError:
        rclpy.shutdown()
        return

    if not node._client.wait_for_server(timeout_sec=10.0):
        node.get_logger().error("arm_controller action server not available at startup.")

    mp_hands = mp.solutions.hands
    hands = mp_hands.Hands(
        max_num_hands=1, min_detection_confidence=0.7, min_tracking_confidence=0.5
    )

    cam_index = node.get_parameter("camera_index").value
    cap = cv2.VideoCapture(cam_index)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)

    hand_label = node.get_parameter("hand_label").value
    window_name = "Fist Hand Teleop"

    try:
        while rclpy.ok():
            ret, frame = cap.read()
            if not ret:
                node.get_logger().error("Failed to read camera")
                break

            h, w = frame.shape[:2]
            rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
            results = hands.process(rgb)

            status_text = "no hand"
            status_color = (0, 0, 255)

            if results.multi_hand_landmarks and results.multi_handedness:
                for lm_set, handedness in zip(
                    results.multi_hand_landmarks, results.multi_handedness
                ):
                    label = handedness.classification[0].label
                    if label != hand_label:
                        continue

                    pts = [(int(p.x * w), int(p.y * h)) for p in lm_set.landmark]

                    for x, y in pts:
                        cv2.circle(frame, (x, y), 3, (255, 255, 0), -1)

                    if is_fist_closed(pts):
                        cx = (pts[WRIST][0] + pts[MIDDLE_MCP][0]) // 2
                        cy = (pts[WRIST][1] + pts[MIDDLE_MCP][1]) // 2
                        cv2.circle(frame, (cx, cy), 10, (0, 255, 0), -1)

                        target_x, target_z = node.pixel_to_xz(cx, cy)
                        node.maybe_send_goal(target_x, target_z)
                        status_text = f"FIST -> x={target_x:.3f} z={target_z:.3f}"
                        status_color = (0, 255, 0)
                    else:
                        status_text = "hand open"
                        status_color = (0, 255, 255)
                    break

            cv2.putText(frame, status_text, (20, 30),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, status_color, 2)
            cv2.putText(frame, "ESC = quit", (20, h - 20),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)

            cv2.imshow(window_name, frame)
            if (cv2.waitKey(1) & 0xFF) == 27:
                break

            rclpy.spin_once(node, timeout_sec=0.0)
    finally:
        cap.release()
        cv2.destroyAllWindows()
        hands.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
