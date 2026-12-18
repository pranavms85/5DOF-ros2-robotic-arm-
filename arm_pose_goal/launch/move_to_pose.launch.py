from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # No MoveIt config needed here -- this node just calls the move_group
    # action server that your hw + move_group launch already started.
    return LaunchDescription([
        DeclareLaunchArgument("x", default_value="0.0"),
        DeclareLaunchArgument("y", default_value="0.0"),
        DeclareLaunchArgument("z", default_value="0.0"),
        DeclareLaunchArgument("planning_group", default_value="arm"),
        DeclareLaunchArgument("end_effector_link", default_value="gripper_link"),
        DeclareLaunchArgument("base_frame", default_value="base_link"),
        # Off by default -- position-only goals. Your arm has 4 actuated
        # joints driving a 6-DOF pose, so also constraining orientation
        # over-constrains most goals. Set true (+ keep_current_orientation
        # or qx/qy/qz/qw) only if you specifically need a fixed orientation.
        DeclareLaunchArgument("constrain_orientation", default_value="false"),
        DeclareLaunchArgument("keep_current_orientation", default_value="true"),
        # Empty = use move_group's own default pipeline (OMPL, for you).
        # Override at the command line if you ever want to force one, e.g.
        # pipeline_id:=ompl planner_id:=RRTConnectkConfigDefault
        DeclareLaunchArgument("pipeline_id", default_value=""),
        DeclareLaunchArgument("planner_id", default_value=""),
        DeclareLaunchArgument("max_velocity_scaling_factor", default_value="0.2"),
        DeclareLaunchArgument("max_acceleration_scaling_factor", default_value="0.2"),

        Node(
            package="arm_pose_goal",
            executable="move_to_pose",
            name="arm_pose_goal_action_client",
            output="screen",
            parameters=[{
                "x": LaunchConfiguration("x"),
                "y": LaunchConfiguration("y"),
                "z": LaunchConfiguration("z"),
                "planning_group": LaunchConfiguration("planning_group"),
                "end_effector_link": LaunchConfiguration("end_effector_link"),
                "base_frame": LaunchConfiguration("base_frame"),
                "constrain_orientation": LaunchConfiguration("constrain_orientation"),
                "keep_current_orientation": LaunchConfiguration("keep_current_orientation"),
                "pipeline_id": LaunchConfiguration("pipeline_id"),
                "planner_id": LaunchConfiguration("planner_id"),
                "max_velocity_scaling_factor": LaunchConfiguration("max_velocity_scaling_factor"),
                "max_acceleration_scaling_factor": LaunchConfiguration("max_acceleration_scaling_factor"),
            }],
        ),
    ])
