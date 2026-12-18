#!/usr/bin/env python3
"""
arm_pose_goal / analytical_move_to_pose.py

Takes (x, y, z) in meters, runs it through your analytical IK (analytik.py),
and sends the resulting 4 joint angles directly to arm_controller's
FollowJointTrajectory action. No MoveIt involved at all.

Run:
    ros2 run arm_pose_goal analytical_move_to_pose --ros-args \
        -p x:=0.0 -p y:=0.22 -p z:=0.15
"""

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient

from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from builtin_interfaces.msg import Duration

from arm_pose_goal.analytik import move_to_xyz


class AnalyticalPoseGoal(Node):
    def __init__(self):
        super().__init__("analytical_move_to_pose")

        self.declare_parameter("x", 0.0)
        self.declare_parameter("y", 0.0)
        self.declare_parameter("z", 0.0)
        self.declare_parameter("joint_names", ["base", "shoulder", "elbow", "wrist"])
        self.declare_parameter("controller_name", "arm_controller")
        self.declare_parameter("duration_sec", 3.0)

        self._client = ActionClient(
            self,
            FollowJointTrajectory,
            f"/{self.get_parameter('controller_name').value}/follow_joint_trajectory",
        )

    def run(self):
        x = self.get_parameter("x").value
        y = self.get_parameter("y").value
        z = self.get_parameter("z").value

        self.get_logger().info(f"Solving IK for x={x:.3f} y={y:.3f} z={z:.3f}")
        result = move_to_xyz(x, y, z)

        if result is None:
            self.get_logger().error(
                "IK failed -- point is out of reach or too close to the base. "
                "Arm has NOT moved."
            )
            return

        base_ang, biceps_ang, forearm_ang, palm_ang = result
        self.get_logger().info(
            f"Joint angles (rad): base={base_ang:.3f} shoulder={biceps_ang:.3f} "
            f"elbow={forearm_ang:.3f} wrist={palm_ang:.3f}"
        )

        controller_name = self.get_parameter("controller_name").value
        self.get_logger().info(f"Waiting for {controller_name} action server...")
        if not self._client.wait_for_server(timeout_sec=10.0):
            self.get_logger().error(
                f"{controller_name} action server not available -- is your "
                "hw bringup launch running?"
            )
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

        self.get_logger().info("Sending trajectory goal...")
        send_future = self._client.send_goal_async(goal_msg)
        rclpy.spin_until_future_complete(self, send_future)
        goal_handle = send_future.result()

        if goal_handle is None or not goal_handle.accepted:
            self.get_logger().error("Trajectory goal was rejected by the controller.")
            return

        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)
        result = result_future.result().result

        # control_msgs/FollowJointTrajectoryResult error_code: 0 = SUCCESSFUL
        if result.error_code == 0:
            self.get_logger().info("Done -- trajectory executed successfully.")
        else:
            self.get_logger().error(
                f"Trajectory failed with error_code={result.error_code}: "
                f"{result.error_string}"
            )


def main():
    rclpy.init()
    node = AnalyticalPoseGoal()
    try:
        node.run()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
