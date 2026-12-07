#!/usr/bin/env python3

import os
import dotenv

from launch import LaunchDescription
from launch.actions import RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.substitutions import (
    Command,
    FindExecutable,
    PathJoinSubstitution,
)
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

robot_env = os.path.join(
    os.path.expanduser("~"), "robot-admin-console", "backend", ".env"
)
dotenv.load_dotenv(dotenv_path=robot_env, verbose=True)

linear_multiplier = float(os.getenv("ROBOT_LINEAR_MULTIPLIER", 1.0))
angular_multiplier = float(os.getenv("ROBOT_ANGULAR_MULTIPLIER", 1.0))

rt_params = {
    "thread_priority": 90,
    "lock_memory": True,
}


def generate_launch_description():

    robot_config = PathJoinSubstitution(
        [FindPackageShare("r600_bringup"), "config", "r600.yaml"]
    )

    robot_description_content = Command(
        [
            PathJoinSubstitution([FindExecutable(name="xacro")]),
            " ",
            PathJoinSubstitution(
                [
                    FindPackageShare("r600_description"),
                    "urdf",
                    "robot.urdf.xacro",
                ]
            ),
        ]
    )
    robot_description = {"robot_description": robot_description_content}

    control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        output="screen",
        parameters=[
            robot_config,
            {
                "wheel_separation_multiplier": angular_multiplier,
                "left_wheel_radius_multiplier": linear_multiplier,
                "right_wheel_radius_multiplier": linear_multiplier,
            },
            rt_params,
        ],
        arguments=["--ros-args", "--disable-external-lib-logs"],
        remappings=[("~/robot_description", "/robot_description")],
    )

    robot_state_publisher_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[robot_description],
        arguments=["--ros-args", "--disable-external-lib-logs"],
    )

    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "joint_state_broadcaster",
        ],
    )

    r600_base_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "r600_base_controller",
        ],
    )

    delay_joint_state_broadcaster_spawner = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=r600_base_controller_spawner,
            on_exit=[joint_state_broadcaster_spawner],
        )
    )

    twist_mux_node = Node(
        package="twist_mux",
        executable="twist_mux",
        output="screen",
        parameters=[robot_config],
        arguments=["--ros-args", "--disable-external-lib-logs"],
        remappings=[("/cmd_vel_out", "/r600_base_controller/cmd_vel")],
    )

    return LaunchDescription(
        [
            control_node,
            robot_state_publisher_node,
            r600_base_controller_spawner,
            delay_joint_state_broadcaster_spawner,
            twist_mux_node,
        ],
    )
