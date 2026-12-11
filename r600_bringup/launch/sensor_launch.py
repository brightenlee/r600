#!/usr/bin/env python3

import math

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():

    imu_node = Node(
        package="witmotion_ros2",
        executable="hwt601_driver_node",
        name="hwt601_driver_node",
        output="screen",
        parameters=[
            {
                "port": "/dev/ttyIMU",
                "frame_id": "imu_link",
            }
        ],
        arguments=["--ros-args", "--disable-external-lib-logs"],
    )

    lidar_common_params = {
        "host_ip": "192.168.99.10",
        "interface_ip": "0.0.0.0",
        "host_udp_port": 0,
        "channel": 0,
        "channel_enabled": True,
        "skip": 0,
        "time_offset": 0.0,
        "general_system_state": True,
        "derived_settings": True,
        "measurement_data": True,
        "intrusion_data": True,
        "application_io_data": True,
        "use_persistent_config": False,
        "min_intensities": 0.0,
    }

    def lidar_node(prefix: str, sensor_ip: str, fov_deg: float) -> Node:
        half_fov = math.radians(fov_deg / 2.0)
        return Node(
            package="sick_safetyscanners2",
            executable="sick_safetyscanners2_node",
            name="lidar_node",
            namespace=prefix,
            output="screen",
            parameters=[
                lidar_common_params,
                {
                    "frame_id": f"{prefix}_lidar_link",
                    "sensor_ip": sensor_ip,
                    "angle_start": -half_fov,
                    "angle_end": half_fov,
                },
            ],
            ros_arguments=["--disable-external-lib-logs"],
        )

    realsense_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare("realsense2_camera"), "launch", "rs_launch.py"]
            )
        ),
        launch_arguments={
            "camera_name": "camera",
            "camera_namespace": "",
            "enable_color": "true",
            "enable_depth": "true",
            "pointcloud.enable": "true",
            "publish_tf": "true",
            "initial_reset": "true",
        }.items(),
    )

    nodes = [
        imu_node,
        lidar_node("front", "192.168.99.11", 245.0),
        lidar_node("rear", "192.168.99.12", 180.0),
        realsense_launch,
    ]

    return LaunchDescription(nodes)
