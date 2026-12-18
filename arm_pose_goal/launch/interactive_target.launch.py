from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("planning_group", default_value="arm"),
        DeclareLaunchArgument("end_effector_link", default_value="gripper_link"),
        DeclareLaunchArgument("base_frame", default_value="base_link"),
        DeclareLaunchArgument("start_x", default_value="0.15"),
        DeclareLaunchArgument("start_y", default_value="0.0"),
        DeclareLaunchArgument("start_z", default_value="0.20"),
        DeclareLaunchArgument("max_velocity_scaling_factor", default_value="0.2"),
        DeclareLaunchArgument("max_acceleration_scaling_factor", default_value="0.2"),

        Node(
            package="arm_pose_goal",
            executable="interactive_target",
            name="arm_pose_goal_interactive_marker",
            output="screen",
            parameters=[{
                "planning_group": LaunchConfiguration("planning_group"),
                "end_effector_link": LaunchConfiguration("end_effector_link"),
                "base_frame": LaunchConfiguration("base_frame"),
                "start_x": LaunchConfiguration("start_x"),
                "start_y": LaunchConfiguration("start_y"),
                "start_z": LaunchConfiguration("start_z"),
                "max_velocity_scaling_factor": LaunchConfiguration("max_velocity_scaling_factor"),
                "max_acceleration_scaling_factor": LaunchConfiguration("max_acceleration_scaling_factor"),
            }],
        ),
    ])
