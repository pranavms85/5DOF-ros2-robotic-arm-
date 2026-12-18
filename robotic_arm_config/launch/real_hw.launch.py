import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():

    # ---- Launch arguments ----------------------------------------------
    use_real_hw_arg = DeclareLaunchArgument(
        "use_real_hw",
        default_value="true",
        description="Load arm_hardware_interface/ArmHardwareInterface instead of mock_components",
    )
    debug_mode_arg = DeclareLaunchArgument(
        "debug_mode",
        default_value="false",
        description="Skip PCA9685 I2C calls and print computed angles/pulses to terminal instead",
    )

    use_real_hw = LaunchConfiguration("use_real_hw")
    debug_mode = LaunchConfiguration("debug_mode")

    # ---- MoveIt config ----------------------------------------------
    # NOTE: replace "your_arm_name" / "your_arm_moveit_config" and the xacro
    # path/mappings with your actual package + file names.
    moveit_config = (
        MoveItConfigsBuilder("robotic_arm", package_name="robotic_arm_config")
        .robot_description(
            file_path="config/robotic_arm.urdf.xacro",
            mappings={
                "use_real_hw": use_real_hw,
                "debug_mode": debug_mode,
            },
        )
        .robot_description_semantic(file_path="config/robotic_arm.srdf")
        .robot_description_kinematics(file_path="config/kinematics.yaml")
        .trajectory_execution(file_path="config/moveit_controllers.yaml")
        .planning_pipelines()
        .to_moveit_configs()
    )

    robot_description = moveit_config.robot_description

    # ---- robot_state_publisher ------------------------------------------
    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[robot_description],
    )

    # ---- ros2_control_node (controller manager) --------------------------
    control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[
            robot_description,
            os.path.join(
                moveit_config.package_path, "config", "ros2_controllers.yaml"
            ),
        ],
        output="screen",
    )

    # ---- controller spawners ----------------------------------------------
    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster", "-c", "/controller_manager"],
    )

    # NOTE: replace "arm_controller" with whatever your ros2_controllers.yaml
    # actually names the joint_trajectory_controller for this arm.
    arm_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["arm_controller", "-c", "/controller_manager"],
    )

    # Gripper has its own controller (GripperActionController), separate from
    # the arm's joint_trajectory_controller - Setup Assistant generates this
    # automatically when the gripper is defined as its own planning group.
    gripper_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["gripper_controller", "-c", "/controller_manager"],
    )

    # ---- move_group ----------------------------------------------
    move_group_node = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=[moveit_config.to_dict()],
    )

    # ---- RViz ----------------------------------------------
    rviz_config = os.path.join(
        moveit_config.package_path, "config", "moveit.rviz"
    )
    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        output="log",
        arguments=["-d", rviz_config],
        parameters=[
            robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.robot_description_kinematics,
            moveit_config.planning_pipelines,
            moveit_config.joint_limits,
        ],
    )

    return LaunchDescription(
        [
            use_real_hw_arg,
            debug_mode_arg,
            robot_state_publisher,
            control_node,
            joint_state_broadcaster_spawner,
            arm_controller_spawner,
            gripper_controller_spawner,
            move_group_node,
            rviz_node,
        ]
    )
