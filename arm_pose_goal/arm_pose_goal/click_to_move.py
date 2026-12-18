#!/usr/bin/env python3
"""
arm_pose_goal / click_to_move.py

Click 1 on the camera feed = sets that point as (0, 0) base.
Click 2+ = computes (x, y) relative to base (via your homography), fixes
z = target_z (default 0.15 m), runs it through your analytical IK, and
sends the resulting joint angles straight to arm_controller.

R = reset base, ESC = quit.

Run:
    ros2 run arm_pose_goal click_to_move
"""

import cv2
import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient

from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from builtin_interfaces.msg import Duration

from arm_pose_goal.analytik import move_to_xyz
from arm_pose_goal.homography_io import load_homography, HOMOGRAPHY_PATH


class ClickToMove(Node):
    def __init__(self):
        super().__init__("click_to_move")

        self.declare_parameter("controller_name", "arm_controller")
        self.declare_parameter("joint_names", ["base", "shoulder", "elbow", "wrist"])
        self.declare_parameter("target_z", 0.20)
        self.declare_parameter("duration_sec", 3.0)
        self.declare_parameter("camera_index", 0)

        self.H = load_homography()
        if self.H is None:
            self.get_logger().error(
                f"No homography found at {HOMOGRAPHY_PATH}. Run "
                "'ros2 run arm_pose_goal camera_calibration' first."
            )
            raise RuntimeError("Homography not calibrated yet.")

        controller_name = self.get_parameter("controller_name").value
        self._client = ActionClient(
            self, FollowJointTrajectory, f"/{controller_name}/follow_joint_trajectory"
        )

        self.base_world = None
        self.x_axis_angle = None  # radians: rotation from homography frame to arm frame

    def pixel_to_world(self, x, y):
        pixel = np.array([[[x, y]]], dtype=np.float32)
        world = cv2.perspectiveTransform(pixel, self.H.astype(np.float32))
        return world[0][0][0], world[0][0][1]

    def send_goal(self, x, y, z):
        self.get_logger().info(f"Solving IK for x={x:.3f} y={y:.3f} z={z:.3f}")
        result = move_to_xyz(x, y, z)

        if result is None:
            self.get_logger().error(
                "IK failed -- point out of reach or too close to base. Arm NOT moved."
            )
            return

        base_ang, biceps_ang, forearm_ang, palm_ang = result

        controller_name = self.get_parameter("controller_name").value
        if not self._client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error(f"{controller_name} action server not available.")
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

        send_future = self._client.send_goal_async(goal_msg)
        rclpy.spin_until_future_complete(self, send_future)
        goal_handle = send_future.result()

        if goal_handle is None or not goal_handle.accepted:
            self.get_logger().error("Trajectory goal was rejected by the controller.")
            return

        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)
        result = result_future.result().result

        if result.error_code == 0:
            self.get_logger().info("Done -- trajectory executed successfully.")
        else:
            self.get_logger().error(
                f"Trajectory failed with error_code={result.error_code}: {result.error_string}"
            )


def main():
    rclpy.init()
    try:
        node = ClickToMove()
    except RuntimeError:
        rclpy.shutdown()
        return

    cam_index = node.get_parameter("camera_index").value
    cap = cv2.VideoCapture(cam_index)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)

    target_z = node.get_parameter("target_z").value

    def mouse_callback(event, x, y, flags, param):
        if event != cv2.EVENT_LBUTTONDOWN:
            return

        X, Y = node.pixel_to_world(x, y)

        if node.base_world is None:
            node.base_world = np.array([X, Y])
            node.get_logger().info(
                f"BASE SET -- pixel ({x},{y}) -> world ({X:.4f},{Y:.4f}) m. "
                "Now click a point in the arm's +x direction to set orientation."
            )
        elif node.x_axis_angle is None:
            vec = np.array([X, Y]) - node.base_world
            angle = np.arctan2(vec[1], vec[0])
            node.x_axis_angle = angle
            node.get_logger().info(
                f"+X DIRECTION SET -- angle={np.rad2deg(angle):.1f} deg from homography frame. "
                "Click a point to send the arm there."
            )
        else:
            relative = np.array([X, Y]) - node.base_world
            # Rotate into the arm's frame so the clicked +x direction maps to
            # arm +x, regardless of how the camera/homography is oriented.
            theta = -node.x_axis_angle
            rel_x = relative[0] * np.cos(theta) - relative[1] * np.sin(theta)
            rel_y = relative[0] * np.sin(theta) + relative[1] * np.cos(theta)
            node.get_logger().info(
                f"Target relative to base (rotated): ({rel_x:.4f}, {rel_y:.4f}, {target_z:.4f}) m"
            )
            node.send_goal(float(rel_x), float(rel_y), target_z)

    window_name = "Ground Coordinate Tester"
    cv2.namedWindow(window_name)
    cv2.setMouseCallback(window_name, mouse_callback)

    try:
        while rclpy.ok():
            ret, frame = cap.read()
            if not ret:
                node.get_logger().error("Failed to read camera")
                break

            if node.base_world is None:
                cv2.putText(frame, "CLICK BASE CENTER", (20, 30),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 255), 2)
            elif node.x_axis_angle is None:
                cv2.putText(frame, "CLICK A POINT IN +X DIRECTION", (20, 30),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 255), 2)
            else:
                cv2.putText(frame, "BASE + ORIENTATION SET", (20, 30),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)

            cv2.putText(frame, "R = reset all    ESC = quit", (20, 60),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)

            cv2.imshow(window_name, frame)
            key = cv2.waitKey(1) & 0xFF

            if key == ord('r'):
                node.base_world = None
                node.x_axis_angle = None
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
