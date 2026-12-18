#!/usr/bin/env python3
"""
arm_pose_goal / object_pickup.py

Setup sequence (click in this order):
    1. Base           -> sets (0, 0)
    2. +X direction   -> any point in the arm's +x direction (sets orientation)
    3. Drop-off point -> where picked objects get placed
    4 & 5. Detection area -> two clicks (opposite corners) defining the
       rectangle the camera will actually scan for objects in. Anything
       outside this box (wires, clutter, etc.) is ignored.

After setup: continuously scans for an object inside that rectangle (tune
the "Threshold" trackbar live). It does NOT act automatically -- press
ENTER while an object is highlighted to run the pick-and-place sequence:

    open gripper -> approach above object -> descend -> CLOSE gripper (grab)
    -> lift -> transit above drop-off -> descend -> OPEN gripper (release)
    -> lift -> return home -> cooldown -> resume scanning

Requires the "ground" plane calibration (same one click_to_move uses):
    ros2 run arm_pose_goal camera_calibration

Run (hw + arm_controller + gripper_controller must be up):
    ros2 run arm_pose_goal object_pickup
"""

import time

import cv2
import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient

from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from builtin_interfaces.msg import Duration

from arm_pose_goal.analytik import move_to_xyz
from arm_pose_goal.homography_io import load_homography, _path


class ObjectPickup(Node):
    def __init__(self):
        super().__init__("object_pickup")

        self.declare_parameter("controller_name", "arm_controller")
        self.declare_parameter("gripper_controller_name", "gripper_controller")
        self.declare_parameter("joint_names", ["base", "shoulder", "elbow", "wrist"])
        self.declare_parameter("pick_z", 0.15)
        self.declare_parameter("lift_z", 0.25)
        self.declare_parameter("home_x", 0.15)
        self.declare_parameter("home_y", 0.0)
        self.declare_parameter("home_z", 0.25)
        self.declare_parameter("duration_sec", 3.0)
        self.declare_parameter("gripper_open_deg", 90)
        self.declare_parameter("gripper_closed_deg", -90.0)
        self.declare_parameter("gripper_joint_name", "gripper")
        self.declare_parameter("gripper_duration_sec", 1.0)
        self.declare_parameter("camera_index", 0)
        self.declare_parameter("min_area", 800)
        self.declare_parameter("max_area", 60000)
        self.declare_parameter("threshold_value", 180)
        self.declare_parameter("cooldown_sec", 3.0)

        self.H = load_homography(name="ground")
        if self.H is None:
            self.get_logger().error(
                f"No ground-plane homography found at {_path('ground')}. Run "
                "'ros2 run arm_pose_goal camera_calibration' first."
            )
            raise RuntimeError("Ground plane not calibrated yet.")

        controller_name = self.get_parameter("controller_name").value
        gripper_controller_name = self.get_parameter("gripper_controller_name").value
        self.arm_client = ActionClient(
            self, FollowJointTrajectory, f"/{controller_name}/follow_joint_trajectory"
        )
        self.gripper_client = ActionClient(
            self, FollowJointTrajectory, f"/{gripper_controller_name}/follow_joint_trajectory"
        )

        self.base_world = None
        self.x_axis_angle = None
        self.dropoff_rel = None  # (x, y) relative to base, already rotated into arm frame

    def pixel_to_world(self, x, y):
        pixel = np.array([[[x, y]]], dtype=np.float32)
        world = cv2.perspectiveTransform(pixel, self.H.astype(np.float32))
        return float(world[0][0][0]), float(world[0][0][1])

    def pixel_to_arm_frame(self, px, py):
        """Pixel -> world -> relative to base -> rotated into arm's +x frame."""
        X, Y = self.pixel_to_world(px, py)
        rel = np.array([X, Y]) - self.base_world
        theta = -self.x_axis_angle
        rx = rel[0] * np.cos(theta) - rel[1] * np.sin(theta)
        ry = rel[0] * np.sin(theta) + rel[1] * np.cos(theta)
        return float(rx), float(ry)

    # ---- arm / gripper motion -----------------------------------------
    def send_arm_goal(self, x, y, z):
        result = move_to_xyz(x, y, z)
        if result is None:
            self.get_logger().error(f"IK failed for x={x:.3f} y={y:.3f} z={z:.3f} -- aborting.")
            return False

        base_ang, biceps_ang, forearm_ang, palm_ang = result
        if not self.arm_client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error("arm_controller action server not available.")
            return False

        joint_names = list(self.get_parameter("joint_names").value)
        duration_sec = float(self.get_parameter("duration_sec").value)

        goal_msg = FollowJointTrajectory.Goal()
        goal_msg.trajectory = JointTrajectory()
        goal_msg.trajectory.joint_names = joint_names
        point = JointTrajectoryPoint()
        point.positions = [base_ang, biceps_ang, forearm_ang, palm_ang]
        point.time_from_start = Duration(sec=int(duration_sec))
        goal_msg.trajectory.points = [point]

        send_future = self.arm_client.send_goal_async(goal_msg)
        rclpy.spin_until_future_complete(self, send_future)
        goal_handle = send_future.result()
        if goal_handle is None or not goal_handle.accepted:
            self.get_logger().error("Arm trajectory goal rejected.")
            return False

        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)
        res = result_future.result().result
        if res.error_code != 0:
            self.get_logger().error(f"Arm trajectory failed: {res.error_code} {res.error_string}")
            return False
        return True

    def send_gripper_goal(self, angle_deg):
        if not self.gripper_client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error("gripper_controller action server not available.")
            return False

        joint_name = self.get_parameter("gripper_joint_name").value
        duration_sec = float(self.get_parameter("gripper_duration_sec").value)

        goal_msg = FollowJointTrajectory.Goal()
        goal_msg.trajectory = JointTrajectory()
        goal_msg.trajectory.joint_names = [joint_name]
        point = JointTrajectoryPoint()
        point.positions = [float(np.deg2rad(angle_deg))]
        point.time_from_start = Duration(sec=int(duration_sec))
        goal_msg.trajectory.points = [point]

        send_future = self.gripper_client.send_goal_async(goal_msg)
        rclpy.spin_until_future_complete(self, send_future)
        goal_handle = send_future.result()
        if goal_handle is None or not goal_handle.accepted:
            self.get_logger().error("Gripper trajectory goal rejected.")
            return False

        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)
        res = result_future.result().result
        if res.error_code != 0:
            self.get_logger().error(f"Gripper trajectory failed: {res.error_code} {res.error_string}")
            return False
        return True

    # ---- full pick-and-place sequence ----------------------------------
    def run_pick_and_place(self, obj_x, obj_y):
        p = self.get_parameter
        pick_z = p("pick_z").value
        lift_z = p("lift_z").value
        drop_x, drop_y = self.dropoff_rel
        home = (p("home_x").value, p("home_y").value, p("home_z").value)
        gripper_open = p("gripper_open_deg").value
        gripper_closed = p("gripper_closed_deg").value

        steps = [
            ("open gripper", lambda: self.send_gripper_goal(gripper_open)),
            ("approach object", lambda: self.send_arm_goal(obj_x, obj_y, lift_z)),
            ("descend to object", lambda: self.send_arm_goal(obj_x, obj_y, pick_z)),
            ("grab (close gripper)", lambda: self.send_gripper_goal(gripper_closed)),
            ("lift", lambda: self.send_arm_goal(obj_x, obj_y, lift_z)),
            ("transit to drop-off", lambda: self.send_arm_goal(drop_x, drop_y, lift_z)),
            ("descend at drop-off", lambda: self.send_arm_goal(drop_x, drop_y, pick_z)),
            ("release (open gripper)", lambda: self.send_gripper_goal(gripper_open)),
            ("lift away", lambda: self.send_arm_goal(drop_x, drop_y, lift_z)),
            ("return home", lambda: self.send_arm_goal(*home)),
        ]

        for name, action in steps:
            self.get_logger().info(f"[pick-place] {name}...")
            if not action():
                self.get_logger().error(f"[pick-place] Failed at step '{name}' -- aborting sequence.")
                return False
        self.get_logger().info("[pick-place] Sequence complete.")
        return True


def detect_object(frame, roi, min_area, max_area, threshold_value):
    """
    roi = (x1, y1, x2, y2) in full-frame pixel coords. Detection is
    restricted to this rectangle. Returns (cx, cy, contour_full_frame) or
    None -- cx/cy and the contour are already offset back to full-frame
    pixel coords (so pixel_to_world works directly on them).
    """
    x1, y1, x2, y2 = roi
    sub = frame[y1:y2, x1:x2]
    if sub.size == 0:
        return None

    gray = cv2.cvtColor(sub, cv2.COLOR_BGR2GRAY)
    blurred = cv2.GaussianBlur(gray, (7, 7), 0)
    _, thresh = cv2.threshold(blurred, threshold_value, 255, cv2.THRESH_BINARY)

    contours, _ = cv2.findContours(thresh, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        return None

    best = None
    best_area = 0
    for c in contours:
        area = cv2.contourArea(c)
        if min_area <= area <= max_area and area > best_area:
            best = c
            best_area = area

    if best is None:
        return None

    M = cv2.moments(best)
    if M["m00"] == 0:
        return None
    cx = int(M["m10"] / M["m00"]) + x1
    cy = int(M["m01"] / M["m00"]) + y1

    contour_full = best + np.array([[x1, y1]])
    return cx, cy, contour_full


def main():
    rclpy.init()
    try:
        node = ObjectPickup()
    except RuntimeError:
        rclpy.shutdown()
        return

    cam_index = node.get_parameter("camera_index").value
    cap = cv2.VideoCapture(cam_index)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)

    window_name = "Object Pickup"
    cv2.namedWindow(window_name)
    threshold_value = node.get_parameter("threshold_value").value
    cv2.createTrackbar("Threshold", window_name, threshold_value, 255, lambda v: None)

    # SETUP_BASE -> SETUP_XDIR -> SETUP_DROPOFF -> SETUP_AREA_1 -> SETUP_AREA_2 -> SCANNING -> BUSY
    state = "SETUP_BASE"
    roi_pt1 = None
    roi = None  # (x1, y1, x2, y2), normalized so x1<x2, y1<y2
    current_detection = None  # (cx, cy, contour) or None, updated each frame while SCANNING

    def mouse_callback(event, x, y, flags, param):
        nonlocal state, roi_pt1, roi
        if event != cv2.EVENT_LBUTTONDOWN:
            return

        if state == "SETUP_BASE":
            X, Y = node.pixel_to_world(x, y)
            node.base_world = np.array([X, Y])
            state = "SETUP_XDIR"
            node.get_logger().info(f"Base set at world ({X:.4f},{Y:.4f}). Click a point in +X direction.")

        elif state == "SETUP_XDIR":
            X, Y = node.pixel_to_world(x, y)
            vec = np.array([X, Y]) - node.base_world
            node.x_axis_angle = float(np.arctan2(vec[1], vec[0]))
            state = "SETUP_DROPOFF"
            node.get_logger().info(
                f"+X direction set ({np.rad2deg(node.x_axis_angle):.1f} deg). "
                "Now click the drop-off point."
            )

        elif state == "SETUP_DROPOFF":
            rx, ry = node.pixel_to_arm_frame(x, y)
            node.dropoff_rel = (rx, ry)
            state = "SETUP_AREA_1"
            node.get_logger().info(
                f"Drop-off set at ({rx:.4f},{ry:.4f}). "
                "Now click one corner of the detection area."
            )

        elif state == "SETUP_AREA_1":
            roi_pt1 = (x, y)
            state = "SETUP_AREA_2"
            node.get_logger().info("Click the opposite corner of the detection area.")

        elif state == "SETUP_AREA_2":
            x1, y1 = roi_pt1
            x2, y2 = x, y
            roi = (min(x1, x2), min(y1, y2), max(x1, x2), max(y1, y2))
            state = "SCANNING"
            node.get_logger().info(
                f"Detection area set: {roi}. Scanning... press ENTER to pick "
                "up a highlighted object."
            )

    cv2.setMouseCallback(window_name, mouse_callback)

    last_cooldown_end = 0.0

    try:
        while rclpy.ok():
            ret, frame = cap.read()
            if not ret:
                node.get_logger().error("Failed to read camera")
                break

            threshold_value = cv2.getTrackbarPos("Threshold", window_name)
            min_area = node.get_parameter("min_area").value
            max_area = node.get_parameter("max_area").value

            display = frame.copy()

            prompts = {
                "SETUP_BASE": "Click to set BASE",
                "SETUP_XDIR": "Click a point in +X direction",
                "SETUP_DROPOFF": "Click the DROP-OFF point",
                "SETUP_AREA_1": "Click one corner of the DETECTION AREA",
                "SETUP_AREA_2": "Click the OPPOSITE corner of the DETECTION AREA",
            }

            if state in prompts:
                cv2.putText(display, prompts[state], (20, 30),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 255), 2)
                if state == "SETUP_AREA_2" and roi_pt1 is not None:
                    cv2.circle(display, roi_pt1, 5, (0, 255, 255), -1)

            elif state == "SCANNING":
                cv2.rectangle(display, (roi[0], roi[1]), (roi[2], roi[3]), (255, 200, 0), 2)

                if time.time() < last_cooldown_end:
                    current_detection = None
                    cv2.putText(display, "Cooldown...", (20, 30),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 0), 2)
                else:
                    current_detection = detect_object(frame, roi, min_area, max_area, threshold_value)
                    if current_detection is not None:
                        cx, cy, contour = current_detection
                        cv2.drawContours(display, [contour], -1, (0, 255, 0), 2)
                        cv2.circle(display, (cx, cy), 5, (0, 0, 255), -1)
                        cv2.putText(display, "Object found -- ENTER to pick up", (20, 30),
                                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)
                    else:
                        cv2.putText(display, "Scanning for object...", (20, 30),
                                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 255), 2)

            cv2.putText(display, "R = reset all    ESC = quit", (20, display.shape[0] - 20),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)

            cv2.imshow(window_name, display)
            key = cv2.waitKey(1) & 0xFF

            if key == 13 and state == "SCANNING" and current_detection is not None:
                cx, cy, _ = current_detection
                node.get_logger().info(f"ENTER pressed -- picking up object at pixel ({cx},{cy}).")
                obj_x, obj_y = node.pixel_to_arm_frame(cx, cy)
                node.run_pick_and_place(obj_x, obj_y)
                current_detection = None
                last_cooldown_end = time.time() + node.get_parameter("cooldown_sec").value

            if key == ord('r'):
                state = "SETUP_BASE"
                node.base_world = None
                node.x_axis_angle = None
                node.dropoff_rel = None
                roi_pt1 = None
                roi = None
                current_detection = None
                node.get_logger().info("Reset. Click a new base point.")

            if key == 27:
                break
    finally:
        cap.release()
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
