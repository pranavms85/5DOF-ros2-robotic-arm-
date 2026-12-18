#!/usr/bin/env python3
"""
arm_pose_goal / move_to_pose.py

Takes an (x, y, z) position in meters, expressed in the arm's base frame
(origin = base_link origin), and sends it as a goal to the ALREADY RUNNING
move_group node via its action interface (moveit_msgs/action/MoveGroup).

This deliberately does NOT spin up its own MoveItPy/moveit_cpp planning
context -- it reuses whatever move_group your hw bringup launch already has
running (with your working Pilz config), so there's no duplicate config to
keep in sync.

Run it like (after your hw + move_group launch is already up):

    ros2 run arm_pose_goal move_to_pose --ros-args \
        -p x:=0.20 -p y:=0.05 -p z:=0.30

Adjust these params to match YOUR MoveIt2 config if needed:
    - planning_group      -> the planning group name in your SRDF
    - end_effector_link    -> the link MoveIt should treat as the goal link
    - base_frame           -> the frame x/y/z are expressed in (your base_link)
    - pipeline_id / planner_id -> left empty by default, so move_group uses
      its own configured default pipeline (OMPL, for you). Set explicitly
      if you want to force a specific pipeline/planner.
"""

import time

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient

from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import (
    MotionPlanRequest,
    PlanningOptions,
    Constraints,
    PositionConstraint,
    OrientationConstraint,
)
from shape_msgs.msg import SolidPrimitive
from geometry_msgs.msg import Pose

from tf2_ros import Buffer, TransformListener


class ArmPoseGoalClient(Node):
    def __init__(self):
        super().__init__("arm_pose_goal_action_client")

        self.declare_parameter("x", 0.0)
        self.declare_parameter("y", 0.0)
        self.declare_parameter("z", 0.0)
        self.declare_parameter("planning_group", "arm")
        self.declare_parameter("end_effector_link", "gripper_link")
        self.declare_parameter("base_frame", "base_link")
        # OFF by default: your arm has 4 actuated joints (base/shoulder/elbow/
        # wrist) driving a 6-DOF pose (gripper doesn't count, it just opens/
        # closes). Constraining orientation on top of position over-constrains
        # the IK problem and is the most common cause of "no valid state
        # found" / "out of reach" errors that aren't actually about reach.
        # Only turn this on if you specifically need a particular orientation
        # and understand it will shrink your reachable positions a lot.
        self.declare_parameter("constrain_orientation", False)
        self.declare_parameter("keep_current_orientation", True)
        self.declare_parameter("qx", 0.0)
        self.declare_parameter("qy", 0.0)
        self.declare_parameter("qz", 0.0)
        self.declare_parameter("qw", 1.0)
        self.declare_parameter("pipeline_id", "")
        self.declare_parameter("planner_id", "")
        self.declare_parameter("max_velocity_scaling_factor", 0.2)
        self.declare_parameter("max_acceleration_scaling_factor", 0.2)
        self.declare_parameter("position_tolerance_m", 0.01)
        self.declare_parameter("orientation_tolerance_rad", 0.05)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self._client = ActionClient(self, MoveGroup, "move_action")

    def get_param(self, name):
        return self.get_parameter(name).value

    def run(self):
        x = self.get_param("x")
        y = self.get_param("y")
        z = self.get_param("z")
        planning_group = self.get_param("planning_group")
        end_effector_link = self.get_param("end_effector_link")
        base_frame = self.get_param("base_frame")
        constrain_orientation = self.get_param("constrain_orientation")
        keep_current_orientation = self.get_param("keep_current_orientation")

        self.get_logger().info(
            f"Goal position (base frame '{base_frame}'): "
            f"x={x:.3f} m, y={y:.3f} m, z={z:.3f} m"
        )

        self.get_logger().info("Waiting for move_group action server (move_action)...")
        if not self._client.wait_for_server(timeout_sec=10.0):
            self.get_logger().error(
                "move_group action server not available. Is your hw + "
                "move_group launch running?"
            )
            return

        # ---- resolve orientation (only if actually constraining it) --------
        qx = qy = qz = qw = None
        if constrain_orientation:
            if keep_current_orientation:
                qx, qy, qz, qw = self._lookup_current_orientation(
                    base_frame, end_effector_link
                )
                if qx is None:
                    self.get_logger().error(
                        "Could not look up current end-effector orientation via "
                        "TF -- is robot_state_publisher running with real joint "
                        "states?"
                    )
                    return
                self.get_logger().info("Keeping current end-effector orientation.")
            else:
                qx = self.get_param("qx")
                qy = self.get_param("qy")
                qz = self.get_param("qz")
                qw = self.get_param("qw")
        else:
            self.get_logger().info(
                "Position-only goal (orientation unconstrained) -- move_group "
                "is free to pick whatever orientation reaches this point."
            )

        # ---- build the MoveGroup goal --------------------------------------
        goal_msg = MoveGroup.Goal()
        req = MotionPlanRequest()
        req.group_name = planning_group
        # Leave pipeline_id/planner_id empty (the default) to just use
        # whatever default pipeline move_group is configured with -- for
        # you that's OMPL, which is what's working reliably. Set them
        # explicitly via params only if you want to force a specific one.
        pipeline_id = self.get_param("pipeline_id")
        planner_id = self.get_param("planner_id")
        if pipeline_id:
            req.pipeline_id = pipeline_id
        if planner_id:
            req.planner_id = planner_id
        req.allowed_planning_time = 5.0
        req.num_planning_attempts = 3
        req.max_velocity_scaling_factor = self.get_param("max_velocity_scaling_factor")
        req.max_acceleration_scaling_factor = self.get_param(
            "max_acceleration_scaling_factor"
        )

        pos_tol = self.get_param("position_tolerance_m")
        orient_tol = self.get_param("orientation_tolerance_rad")

        constraints = Constraints()

        pc = PositionConstraint()
        pc.header.frame_id = base_frame
        pc.link_name = end_effector_link
        pc.target_point_offset.x = 0.0
        pc.target_point_offset.y = 0.0
        pc.target_point_offset.z = 0.0
        sphere = SolidPrimitive()
        sphere.type = SolidPrimitive.SPHERE
        sphere.dimensions = [pos_tol]
        target_pose = Pose()
        target_pose.position.x = x
        target_pose.position.y = y
        target_pose.position.z = z
        target_pose.orientation.w = 1.0
        pc.constraint_region.primitives = [sphere]
        pc.constraint_region.primitive_poses = [target_pose]
        pc.weight = 1.0

        constraints.position_constraints = [pc]

        if constrain_orientation:
            oc = OrientationConstraint()
            oc.header.frame_id = base_frame
            oc.link_name = end_effector_link
            oc.orientation.x = qx
            oc.orientation.y = qy
            oc.orientation.z = qz
            oc.orientation.w = qw
            oc.absolute_x_axis_tolerance = orient_tol
            oc.absolute_y_axis_tolerance = orient_tol
            oc.absolute_z_axis_tolerance = orient_tol
            oc.weight = 1.0
            constraints.orientation_constraints = [oc]

        req.goal_constraints = [constraints]

        goal_msg.request = req
        goal_msg.planning_options = PlanningOptions()
        goal_msg.planning_options.plan_only = False  # plan AND execute

        self.get_logger().info("Sending goal to move_group...")
        send_future = self._client.send_goal_async(goal_msg)
        rclpy.spin_until_future_complete(self, send_future)
        goal_handle = send_future.result()

        if goal_handle is None or not goal_handle.accepted:
            self.get_logger().error("Goal was rejected by move_group.")
            return

        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)
        result = result_future.result().result

        # moveit_msgs/MoveItErrorCodes SUCCESS == 1
        if result.error_code.val == 1:
            self.get_logger().info("Done -- goal reached successfully.")
        else:
            self.get_logger().error(
                f"move_group failed with error code {result.error_code.val} "
                "-- goal is genuinely out of reach or in self-collision "
                "(orientation was NOT constrained this time, so it isn't an "
                "over-constraint issue). The arm should NOT have moved."
                if not constrain_orientation
                else
                f"move_group failed with error code {result.error_code.val} "
                "-- with orientation constrained on a 4-DOF chain, many "
                "positions simply won't satisfy both constraints together. "
                "Try again with constrain_orientation:=false. "
                "The arm should NOT have moved."
            )

    def _lookup_current_orientation(self, base_frame, end_effector_link, timeout_sec=5.0):
        start = time.time()
        while time.time() - start < timeout_sec:
            if self.tf_buffer.can_transform(base_frame, end_effector_link, rclpy.time.Time()):
                t = self.tf_buffer.lookup_transform(
                    base_frame, end_effector_link, rclpy.time.Time()
                )
                q = t.transform.rotation
                return q.x, q.y, q.z, q.w
            rclpy.spin_once(self, timeout_sec=0.1)
        return None, None, None, None


def main():
    rclpy.init()
    node = ArmPoseGoalClient()
    try:
        node.run()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
