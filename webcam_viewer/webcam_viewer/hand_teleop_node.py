#!/usr/bin/env python3
"""
hand_teleop_node.py

Hand-tracking teleoperation for a 5-DOF arm using OpenCV + MediaPipe Hands + MoveIt2 (moveit_py).

Pipeline:
  camera frame -> MediaPipe hand landmarks -> normalized (x, y) of a reference
  landmark -> mapped to a fixed-height plane in the arm base frame -> MoveIt2
  pose goal -> plan + execute. Pinch distance (thumb tip <-> index tip) drives
  the gripper open/close.

This follows the same moveit_py pattern used in aruco_approach_node.py, but
instead of being triggered by a Trigger service, it runs continuously off a
throttled timer so the arm "follows" your hand.

--------------------------------------------------------------------------
DEPENDENCIES (install into the ROS2 Python env, NOT a random venv):
    sudo apt install ros-jazzy-cv-bridge ros-jazzy-moveit-py
    pip install mediapipe --break-system-packages
    # opencv: reuse ros-jazzy-opencv-contrib-python as already established
    #         for the ArUco pipeline (plain opencv-python must be removed).

RUN:
    ros2 run <your_vision_package> hand_teleop_node.py --ros-args \
        -p arm_group_name:=arm \
        -p camera_index:=0 \
        -p base_frame:=base_link \
        -p workspace_x_min:=0.15 -p workspace_x_max:=0.35 \
        -p workspace_y_min:=-0.20 -p workspace_y_max:=0.20 \
        -p plane_z:=0.15 \
        -p mirror_x:=true \
        -p show_preview:=true

CALIBRATION NOTE:
  workspace_x/y_min/max define the rectangle in the arm's base frame that the
  full camera field of view maps onto. Start conservative (small rectangle
  well within reach + joint limits) and expand once you've verified motion
  direction and scaling feel right. mirror_x flips left/right if the camera
  is facing you (mirror-image) vs. facing the same way as the arm.
--------------------------------------------------------------------------
"""

import math
import threading
import time
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass
from typing import Optional

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Float64MultiArray
from scipy.spatial.transform import Rotation as R

try:
    import mediapipe as mp
except ImportError as e:
    raise ImportError(
        "mediapipe not found. Install with: pip install mediapipe --break-system-packages"
    ) from e

from moveit.planning import MoveItPy
from moveit.core.robot_state import RobotState


@dataclass
class HandTarget:
    """Latest detected hand reference point, normalized to [0, 1] image coords."""
    norm_x: float
    norm_y: float
    pinch_norm: float  # 0.0 (closed/pinched) .. 1.0 (open), normalized to hand size
    timestamp: float


class HandTracker:
    """Wraps MediaPipe Hands and extracts a stable reference point + pinch amount."""

    # MediaPipe hand landmark indices
    WRIST = 0
    THUMB_TIP = 4
    INDEX_MCP = 5
    INDEX_TIP = 8
    MIDDLE_MCP = 9

    def __init__(self, max_num_hands: int = 1, min_detection_confidence: float = 0.6,
                 min_tracking_confidence: float = 0.6):
        self._mp_hands = mp.solutions.hands
        self._hands = self._mp_hands.Hands(
            static_image_mode=False,
            max_num_hands=max_num_hands,
            min_detection_confidence=min_detection_confidence,
            min_tracking_confidence=min_tracking_confidence,
        )
        self._mp_draw = mp.solutions.drawing_utils

    def process(self, bgr_frame) -> Optional[HandTarget]:
        rgb = cv2.cvtColor(bgr_frame, cv2.COLOR_BGR2RGB)
        result = self._hands.process(rgb)
        if not result.multi_hand_landmarks:
            return None

        landmarks = result.multi_hand_landmarks[0]
        lm = landmarks.landmark

        # Reference point for arm target: middle-finger MCP is a good stable
        # "palm center-ish" point (more stable than wrist, less noisy than
        # fingertips).
        ref = lm[self.MIDDLE_MCP]

        # Pinch distance normalized by hand scale (wrist -> middle MCP) so it's
        # roughly invariant to hand distance from camera.
        wrist = lm[self.WRIST]
        hand_scale = math.hypot(ref.x - wrist.x, ref.y - wrist.y) + 1e-6
        thumb = lm[self.THUMB_TIP]
        index = lm[self.INDEX_TIP]
        pinch_dist = math.hypot(thumb.x - index.x, thumb.y - index.y)
        pinch_norm = min(pinch_dist / (hand_scale * 2.5), 1.0)

        return HandTarget(norm_x=ref.x, norm_y=ref.y, pinch_norm=pinch_norm,
                           timestamp=time.time())

    def draw(self, bgr_frame, result_landmarks):
        self._mp_draw.draw_landmarks(bgr_frame, result_landmarks, self._mp_hands.HAND_CONNECTIONS)


def map_to_workspace(norm_x: float, norm_y: float,
                      x_min: float, x_max: float,
                      y_min: float, y_max: float,
                      mirror_x: bool, mirror_y: bool) -> tuple:
    """Map normalized image coords [0,1] to the arm base-frame workspace rectangle."""
    if mirror_x:
        norm_x = 1.0 - norm_x
    if mirror_y:
        norm_y = 1.0 - norm_y

    # Image x -> base frame Y (left/right), image y -> base frame X (forward
    # distance). This is the common convention for a front-facing arm camera;
    # swap if your camera mounting differs.
    target_y = y_min + norm_x * (y_max - y_min)
    target_x = x_min + (1.0 - norm_y) * (x_max - x_min)
    return target_x, target_y


class HandTeleopNode(Node):
    def __init__(self):
        super().__init__("hand_teleop_node")

        # ---- Parameters -----------------------------------------------
        self.declare_parameter("arm_group_name", "arm")
        self.declare_parameter("end_effector_link", "tool")
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("camera_index", 0)
        self.declare_parameter("control_rate_hz", 5.0)
        self.declare_parameter("move_threshold_m", 0.01)
        self.declare_parameter("workspace_x_min", 0.15)
        self.declare_parameter("workspace_x_max", 0.35)
        self.declare_parameter("workspace_y_min", -0.20)
        self.declare_parameter("workspace_y_max", 0.20)
        self.declare_parameter("plane_z", 0.15)
        self.declare_parameter("mirror_x", True)
        self.declare_parameter("mirror_y", False)
        self.declare_parameter("show_preview", True)
        self.declare_parameter("gripper_topic", "/gripper_controller/commands")
        self.declare_parameter("gripper_open_value", 0.02)
        self.declare_parameter("gripper_closed_value", 0.0)
        self.declare_parameter("pinch_close_threshold", 0.35)

        p = self.get_parameter
        self.arm_group_name = p("arm_group_name").value
        self.ee_link = p("end_effector_link").value
        self.base_frame = p("base_frame").value
        self.camera_index = p("camera_index").value
        self.control_rate_hz = p("control_rate_hz").value
        self.move_threshold_m = p("move_threshold_m").value
        self.ws_x_min = p("workspace_x_min").value
        self.ws_x_max = p("workspace_x_max").value
        self.ws_y_min = p("workspace_y_min").value
        self.ws_y_max = p("workspace_y_max").value
        self.plane_z = p("plane_z").value
        self.mirror_x = p("mirror_x").value
        self.mirror_y = p("mirror_y").value
        self.show_preview = p("show_preview").value
        self.gripper_open_value = p("gripper_open_value").value
        self.gripper_closed_value = p("gripper_closed_value").value
        self.pinch_close_threshold = p("pinch_close_threshold").value

        # ---- MoveIt2 setup ----------------------------------------------
        self.get_logger().info("Initializing MoveItPy (this can take a few seconds)...")
        self.moveit = MoveItPy(node_name="hand_teleop_moveit_py")
        self.arm = self.moveit.get_planning_component(self.arm_group_name)
        self.get_logger().info("MoveItPy ready.")

        # Fixed top-down orientation for the end effector. Adjust to match
        # your gripper's "ready" pose orientation convention.
        self.fixed_quat = R.from_euler("xyz", [math.pi, 0, 0]).as_quat()  # gripper pointing down

        # ---- Gripper command publisher -----------------------------------
        gripper_topic = p("gripper_topic").value
        self.gripper_pub = self.create_publisher(Float64MultiArray, gripper_topic, 10)

        # ---- Shared state between camera thread and control timer --------
        self._lock = threading.Lock()
        self._latest_hand: Optional[HandTarget] = None
        self._last_commanded_xy: Optional[tuple] = None
        self._is_gripper_closed = False

        self._executor_pool = ThreadPoolExecutor(max_workers=1)
        self._plan_future = None

        # ---- Start camera + MediaPipe thread ------------------------------
        self._stop_event = threading.Event()
        self._cam_thread = threading.Thread(target=self._camera_loop, daemon=True)
        self._cam_thread.start()

        # ---- Control timer ------------------------------------------------
        self.create_timer(1.0 / self.control_rate_hz, self._control_tick)

        self.get_logger().info("Hand teleop node started.")

    # -----------------------------------------------------------------
    def _camera_loop(self):
        cap = cv2.VideoCapture(self.camera_index)
        if not cap.isOpened():
            self.get_logger().error(f"Could not open camera index {self.camera_index}")
            return

        tracker = HandTracker()

        while not self._stop_event.is_set() and rclpy.ok():
            ok, frame = cap.read()
            if not ok:
                self.get_logger().warn("Camera read failed")
                continue

            frame = cv2.flip(frame, 1)  # natural mirror preview; mapping mirror is separate

            rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
            result = tracker._hands.process(rgb)

            hand_target = None
            if result.multi_hand_landmarks:
                landmarks = result.multi_hand_landmarks[0]
                hand_target = tracker.process(frame)
                if self.show_preview:
                    tracker.draw(frame, landmarks)

            if hand_target is not None:
                with self._lock:
                    self._latest_hand = hand_target

            if self.show_preview:
                status = "TRACKING" if hand_target else "NO HAND"
                cv2.putText(frame, status, (10, 30), cv2.FONT_HERSHEY_SIMPLEX,
                            0.8, (0, 255, 0) if hand_target else (0, 0, 255), 2)
                cv2.imshow("hand_teleop", frame)
                if cv2.waitKey(1) & 0xFF == ord("q"):
                    self._stop_event.set()
                    break

        cap.release()
        if self.show_preview:
            cv2.destroyAllWindows()

    # -----------------------------------------------------------------
    def _control_tick(self):
        with self._lock:
            hand = self._latest_hand

        if hand is None:
            return

        # Ignore stale detections (hand left frame a while ago)
        if time.time() - hand.timestamp > 0.5:
            return

        target_x, target_y = map_to_workspace(
            hand.norm_x, hand.norm_y,
            self.ws_x_min, self.ws_x_max,
            self.ws_y_min, self.ws_y_max,
            self.mirror_x, self.mirror_y,
        )

        # Skip tiny movements to avoid constant replanning / jitter
        if self._last_commanded_xy is not None:
            dx = target_x - self._last_commanded_xy[0]
            dy = target_y - self._last_commanded_xy[1]
            if math.hypot(dx, dy) < self.move_threshold_m:
                self._update_gripper(hand.pinch_norm)
                return

        # Don't queue a new plan while one is still executing
        if self._plan_future is not None and not self._plan_future.done():
            return

        self._last_commanded_xy = (target_x, target_y)
        self._plan_future = self._executor_pool.submit(
            self._plan_and_execute, target_x, target_y, self.plane_z
        )

        self._update_gripper(hand.pinch_norm)

    # -----------------------------------------------------------------
    def _plan_and_execute(self, x: float, y: float, z: float):
        goal_pose = PoseStamped()
        goal_pose.header.frame_id = self.base_frame
        goal_pose.pose.position.x = x
        goal_pose.pose.position.y = y
        goal_pose.pose.position.z = z
        goal_pose.pose.orientation.x = self.fixed_quat[0]
        goal_pose.pose.orientation.y = self.fixed_quat[1]
        goal_pose.pose.orientation.z = self.fixed_quat[2]
        goal_pose.pose.orientation.w = self.fixed_quat[3]

        try:
            self.arm.set_start_state_to_current_state()
            self.arm.set_goal_state(pose_stamped_msg=goal_pose, pose_link=self.ee_link)

            plan_result = self.arm.plan()
            if plan_result:
                self.moveit.execute(plan_result.trajectory, controllers=[])
                self.get_logger().info(f"Moved to x={x:.3f} y={y:.3f} z={z:.3f}")
            else:
                self.get_logger().warn(f"Planning failed for x={x:.3f} y={y:.3f} z={z:.3f}")
        except Exception as e:
            self.get_logger().error(f"Plan/execute exception: {e}")

    # -----------------------------------------------------------------
    def _update_gripper(self, pinch_norm: float):
        should_close = pinch_norm < self.pinch_close_threshold
        if should_close == self._is_gripper_closed:
            return  # no change, don't spam the topic

        self._is_gripper_closed = should_close
        value = self.gripper_closed_value if should_close else self.gripper_open_value
        msg = Float64MultiArray()
        msg.data = [value]
        self.gripper_pub.publish(msg)
        self.get_logger().info(f"Gripper {'CLOSE' if should_close else 'OPEN'} ({value})")

    # -----------------------------------------------------------------
    def destroy_node(self):
        self._stop_event.set()
        self._cam_thread.join(timeout=2.0)
        self._executor_pool.shutdown(wait=False)
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = HandTeleopNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
