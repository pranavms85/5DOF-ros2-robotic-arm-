from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("x", default_value="0.0"),
        DeclareLaunchArgument("y", default_value="0.0"),
        DeclareLaunchArgument("z", default_value="0.0"),
        DeclareLaunchArgument("controller_name", default_value="arm_controller"),
        DeclareLaunchArgument("duration_sec", default_value="3.0"),

        Node(
            package="arm_pose_goal",
            executable="analytical_move_to_pose",
            name="analytical_move_to_pose",
            output="screen",
            parameters=[{
                "x": LaunchConfiguration("x"),
                "y": LaunchConfiguration("y"),
                "z": LaunchConfiguration("z"),
                "controller_name": LaunchConfiguration("controller_name"),
                "duration_sec": LaunchConfiguration("duration_sec"),
                "joint_names": ["base", "shoulder", "elbow", "wrist"],
            }],
        ),
    ])
