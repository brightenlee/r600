#!/usr/bin/env python3

import os
import dotenv

from launch import LaunchDescription
from launch_ros.actions import Node

robot_env = os.path.join(
    os.path.expanduser("~"), "robot-admin-console", "backend", ".env"
)
dotenv.load_dotenv(dotenv_path=robot_env, verbose=True)

robot_subtype = os.getenv("ROBOT_SUBTYPE", "AGV").lower()
has_code_reader = os.getenv("HAS_CODE_READER", "False").lower() == "true"

has_lift = os.getenv("HAS_LIFT", "False").lower() == "true"


def generate_launch_description():

    control_board_node = Node(
        package="r600_control_board",
        executable="r600_control_board",
        name="r600_control_board_node",
        output="screen",
        parameters=[{"port": "/dev/ttyS2", "use_internal_led_control": False}],
        arguments=["--ros-args", "--disable-external-lib-logs"],
    )

    code_reader_node = Node(
        package="code_reader_driver",
        executable="code_reader_driver",
        name="code_reader_driver_node",
        output="screen",
        parameters=[
            {
                "code_reader_ip": "192.168.99.11",
                "code_reader_port": 3000,
                "bind_ip": "192.168.99.10",
                "reverse_pose": True,
            }
        ],
        arguments=["--ros-args", "--disable-external-lib-logs"],
    )

    lift_node = Node(
        package="r600_lift_driver",
        executable="r600_lift_driver",
        name="r600_lift_driver_node",
        output="screen",
        parameters=[
            {
                "port": "/dev/ttyS0",
                "lift_speed": 1500,
                "lift_acceleration": 3000,
                "stop_deceleration": 4500,
                "max_travel_revolutions": 110.0,
            }
        ],
        arguments=["--ros-args", "--disable-external-lib-logs"],
    )

    nodes = [control_board_node]

    if has_code_reader:
        nodes.append(code_reader_node)

    if has_lift:
        nodes.append(lift_node)

    return LaunchDescription(nodes)
