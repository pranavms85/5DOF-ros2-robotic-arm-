#!/usr/bin/env python3
"""
arm_pose_goal / interactive_pose_marker.py

Publishes a draggable dot in RViz (base_frame origin = base_link origin).
Drag it along the red/green/blue axis arrows. As you move it, it live-checks
reachability via /compute_ik and colors itself:
    GREEN = reachable
    RED   = not reachable (out of range / self-collision / no IK solution)
It also shows the exact x, y, z as text above the dot.

Right-click the dot -> "Send goal to arm" to actually execute the move
(goes through move_group's default pipeline, same as your normal setup).

Run:
    ros2 launch arm_pose_goal interactive_target.launch.py

Then in RViz: Add -> By display type -> InteractiveMarkers
    -> set "Update Topic" to /arm_pose_goal_marker_server/update
(Your move_group launch's RViz config probably doesn't have this display
saved yet -- add it once and re-save the .rviz config if you want it to
persist.)
"""

import time

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient

from tf2_ros import Buffer, TransformListener

from interactive_markers.interactive_marker_server import InteractiveMarkerServer
from interactive_markers.menu_handler import MenuHandler

from visualization_msgs.msg import InteractiveMarker, InteractiveMarkerControl, Marker
from geometry_msgs.msg import Pose, PoseStamped

from moveit_msgs.srv import GetPositionIK
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import (
    MotionPlanRequest,
    PlanningOptions,
    Constraints,
    PositionConstraint,
)
from shape_msgs.msg import SolidPrimitive


class InteractivePoseMarker(Node):
    def __init__(self):
        super().__init__("arm_pose_goal_interactive_marker")

        self.declare_parameter("planning_group", "arm")
        self.declare_parameter("end_effector_link", "gripper_link")
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("start_x", 0.15)
        self.declare_parameter("start_y", 0.0)
        self.declare_parameter("start_z", 0.20)
        self.declare_parameter("position_tolerance_m", 0.01)
        self.declare_parameter("max_velocity_scaling_factor", 0.2)
        self.declare_parameter("max_acceleration_scaling_factor", 0.2)

        self.planning_group = self.get_parameter("planning_group").value
        self.end_effector_link = self.get_parameter("end_effector_link").value
        self.base_frame = self.get_parameter("base_frame").value

        self.current_pose = Pose()
        self.current_pose.position.x = self.get_parameter("start_x").value
        self.current_pose.position.y = self.get_parameter("start_y").value
        self.current_pose.position.z = self.get_parameter("start_z").value

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        qx, qy, qz, qw = self._lookup_current_orientation()
        self.current_pose.orientation.x = qx
        self.current_pose.orientation.y = qy
        self.current_pose.orientation.z = qz
        self.current_pose.orientation.w = qw

        self.server = InteractiveMarkerServer(self, "arm_pose_goal_marker_server")
        self.menu_handler = MenuHandler()
        self.menu_handler.insert("Send goal to arm", callback=self.on_send_goal)

        self.ik_client = self.create_client(GetPositionIK, "/compute_ik")
        self.move_client = ActionClient(self, MoveGroup, "move_action")

        self._draw_marker(reachable=None)
        self.server.applyChanges()
        self._check_reachability()

    def _lookup_current_orientation(self, timeout_sec=5.0):
        # The marker only has translate handles (no rotation), so this
        # orientation is captured once at startup and stays fixed for the
        # session -- using the arm's real current orientation instead of
        # identity avoids over-constraining a 5-DOF chain to an unreachable
        # 6-DOF pose during the reachability check.
        start = time.time()
        while time.time() - start < timeout_sec:
            if self.tf_buffer.can_transform(
                self.base_frame, self.end_effector_link, rclpy.time.Time()
            ):
                t = self.tf_buffer.lookup_transform(
                    self.base_frame, self.end_effector_link, rclpy.time.Time()
                )
                q = t.transform.rotation
                self.get_logger().info(
                    f"Using current end-effector orientation for reachability "
                    f"checks: x={q.x:.3f} y={q.y:.3f} z={q.z:.3f} w={q.w:.3f}"
                )
                return q.x, q.y, q.z, q.w
            rclpy.spin_once(self, timeout_sec=0.1)
        self.get_logger().warn(
            "Could not look up current end-effector orientation via TF -- "
            "falling back to identity, which may cause false 'unreachable' "
            "results on a 5-DOF arm."
        )
        return 0.0, 0.0, 0.0, 1.0

    # ---- marker drawing --------------------------------------------------
    def _draw_marker(self, reachable):
        int_marker = InteractiveMarker()
        int_marker.header.frame_id = self.base_frame
        int_marker.name = "arm_target"
        int_marker.description = ""
        int_marker.scale = 0.15
        int_marker.pose = self.current_pose

        if reachable is True:
            color = (0.2, 0.85, 0.2, 0.9)
            status = "REACHABLE"
        elif reachable is False:
            color = (0.85, 0.2, 0.2, 0.9)
            status = "UNREACHABLE"
        else:
            color = (0.8, 0.8, 0.2, 0.9)
            status = "checking..."

        sphere = Marker()
        sphere.type = Marker.SPHERE
        sphere.scale.x = sphere.scale.y = sphere.scale.z = 0.03
        sphere.color.r, sphere.color.g, sphere.color.b, sphere.color.a = color
        sphere_ctrl = InteractiveMarkerControl()
        sphere_ctrl.orientation.w = 1.0
        sphere_ctrl.always_visible = True
        sphere_ctrl.markers.append(sphere)
        int_marker.controls.append(sphere_ctrl)

        text = Marker()
        text.type = Marker.TEXT_VIEW_FACING
        text.scale.z = 0.025
        text.color.r = text.color.g = text.color.b = text.color.a = 1.0
        text.pose.position.z = 0.06
        text.text = (
            f"x={self.current_pose.position.x:.3f}  "
            f"y={self.current_pose.position.y:.3f}  "
            f"z={self.current_pose.position.z:.3f}\n{status}"
        )
        text_ctrl = InteractiveMarkerControl()
        text_ctrl.orientation.w = 1.0
        text_ctrl.always_visible = True
        text_ctrl.markers.append(text)
        int_marker.controls.append(text_ctrl)

        for name, (x, y, z, w) in [
            ("move_x", (1.0, 0.0, 0.0, 1.0)),
            ("move_y", (0.0, 0.0, 1.0, 1.0)),
            ("move_z", (0.0, 1.0, 0.0, 1.0)),
        ]:
            ctrl = InteractiveMarkerControl()
            ctrl.name = name
            ctrl.orientation.x = x
            ctrl.orientation.y = y
            ctrl.orientation.z = z
            ctrl.orientation.w = w
            ctrl.interaction_mode = InteractiveMarkerControl.MOVE_AXIS
            int_marker.controls.append(ctrl)

        self.server.insert(int_marker, feedback_callback=self.on_feedback)
        self.menu_handler.apply(self.server, "arm_target")

    # ---- interaction --------------------------------------------------
    def on_feedback(self, feedback):
        self.current_pose = feedback.pose
        if feedback.event_type in (feedback.MOUSE_UP, feedback.POSE_UPDATE):
            self._check_reachability()

    def _check_reachability(self):
        if not self.ik_client.service_is_ready():
            self.get_logger().warn("compute_ik service not up yet -- is move_group running?")
            return
        req = GetPositionIK.Request()
        req.ik_request.group_name = self.planning_group
        req.ik_request.avoid_collisions = True
        req.ik_request.ik_link_name = self.end_effector_link
        ps = PoseStamped()
        ps.header.frame_id = self.base_frame
        ps.pose = self.current_pose
        req.ik_request.pose_stamped = ps
        req.ik_request.timeout.sec = 0
        req.ik_request.timeout.nanosec = 200_000_000

        future = self.ik_client.call_async(req)
        future.add_done_callback(self._on_ik_response)

    def _on_ik_response(self, future):
        try:
            res = future.result()
            reachable = res.error_code.val == 1  # MoveItErrorCodes.SUCCESS
        except Exception as e:
            self.get_logger().error(f"IK check failed: {e}")
            reachable = None
        self._draw_marker(reachable)
        self.server.applyChanges()

    # ---- send to arm --------------------------------------------------
    def on_send_goal(self, feedback):
        self.get_logger().info(
            f"Sending goal: x={self.current_pose.position.x:.3f} "
            f"y={self.current_pose.position.y:.3f} "
            f"z={self.current_pose.position.z:.3f}"
        )
        if not self.move_client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error("move_group action server not available.")
            return

        goal_msg = MoveGroup.Goal()
        req = MotionPlanRequest()
        req.group_name = self.planning_group
        req.allowed_planning_time = 5.0
        req.num_planning_attempts = 3
        req.max_velocity_scaling_factor = self.get_parameter(
            "max_velocity_scaling_factor"
        ).value
        req.max_acceleration_scaling_factor = self.get_parameter(
            "max_acceleration_scaling_factor"
        ).value

        pos_tol = self.get_parameter("position_tolerance_m").value
        pc = PositionConstraint()
        pc.header.frame_id = self.base_frame
        pc.link_name = self.end_effector_link
        sphere = SolidPrimitive()
        sphere.type = SolidPrimitive.SPHERE
        sphere.dimensions = [pos_tol]
        target_pose = Pose()
        target_pose.position = self.current_pose.position
        target_pose.orientation.w = 1.0
        pc.constraint_region.primitives = [sphere]
        pc.constraint_region.primitive_poses = [target_pose]
        pc.weight = 1.0

        constraints = Constraints()
        constraints.position_constraints = [pc]
        req.goal_constraints = [constraints]

        goal_msg.request = req
        goal_msg.planning_options = PlanningOptions()
        goal_msg.planning_options.plan_only = False

        send_future = self.move_client.send_goal_async(goal_msg)
        send_future.add_done_callback(self._on_goal_response)

    def _on_goal_response(self, future):
        goal_handle = future.result()
        if goal_handle is None or not goal_handle.accepted:
            self.get_logger().error("Goal was rejected by move_group.")
            return
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self._on_result)

    def _on_result(self, future):
        result = future.result().result
        if result.error_code.val == 1:
            self.get_logger().info("Done -- goal reached successfully.")
        else:
            self.get_logger().error(
                f"move_group failed with error code {result.error_code.val}."
            )


def main():
    rclpy.init()
    node = InteractivePoseMarker()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
