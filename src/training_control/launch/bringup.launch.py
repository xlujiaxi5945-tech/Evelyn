import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    bringup_share = get_package_share_directory("training_bringup")
    control_share = get_package_share_directory("training_control")

    sim_launch_path = os.path.join(
        bringup_share,
        "launch",
        "sim.launch.py",
    )

    robot_xacro_path = os.path.join(
        control_share,
        "urdf",
        "training_robot_control.urdf.xacro",
    )

    joint_state_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "joint_state_broadcaster",
            "--controller-manager",
            "/controller_manager",
            "--controller-manager-timeout",
            "30",
        ],
        output="screen",
    )

    diff_drive_spawner = Node(
            package="controller_manager",
            executable="spawner",
            arguments=[
                "diff_drive_controller",
                "--controller-manager",
                "/controller_manager",
                "--controller-manager-timeout",
                "30",
            ],
            output="screen",
        )

    arm_spawner = Node(
            package="controller_manager",
            executable="spawner",
            arguments=[
                "arm_controller",
                "--controller-manager",
                "/controller_manager",
                "--controller-manager-timeout",
                "30",
            ],
            output="screen",
        )


    spawners = TimerAction(
        period=3.0,
        actions=[
            joint_state_spawner,
            diff_drive_spawner,
            arm_spawner,
        ],
    )

    gui_arg = DeclareLaunchArgument(
        "gui",
        default_value="true",
        choices=["true","false"],
        description="Whether to show the Gazebo GUI.",
    )

    sensors_arg = DeclareLaunchArgument(
        "sensors",
        default_value="false",
        choices=["true","false"],
        description="Whether to enable camera and LiDAR.",
    )

    spawn_arg = DeclareLaunchArgument(
            "spawn",
            default_value="start",
            choices=["start","pickup"],
            description="Robot spawn location.",
        )

    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(sim_launch_path),
        launch_arguments={
            "robot_xacro": robot_xacro_path,
            "gui": LaunchConfiguration("gui"),
            "sensors": LaunchConfiguration("sensors"),
            "spawn": LaunchConfiguration("spawn"),
        }.items(),
    )

    return LaunchDescription([
        gui_arg,
        sensors_arg,
        spawn_arg,
        simulation,
        spawners,
    ])

