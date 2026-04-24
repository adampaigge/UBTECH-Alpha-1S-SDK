"""
Launch file for Alpha 1S ROS 2 driver + robot_state_publisher + RViz.

Usage:
  ros2 launch alpha1s_ros2 alpha1s.launch.py bt_address:=AA:BB:CC:DD:EE:FF
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_dir = get_package_share_directory("alpha1s_ros2")
    urdf_file = os.path.join(pkg_dir, "urdf", "alpha1s.urdf")

    with open(urdf_file, "r") as f:
        robot_description = f.read()

    return LaunchDescription([
        # ── Arguments ──
        DeclareLaunchArgument("bt_address", default_value="",
                              description="Bluetooth MAC of Alpha 1S"),
        DeclareLaunchArgument("bt_transport", default_value="rfcomm",
                              description="Transport: rfcomm or ble"),

        # ── Alpha 1S driver node ──
        Node(
            package="alpha1s_ros2",
            executable="alpha1s_driver",
            name="alpha1s_driver",
            output="screen",
            parameters=[{
                "bt_address": LaunchConfiguration("bt_address"),
                "bt_transport": LaunchConfiguration("bt_transport"),
                "publish_rate_hz": 20.0,
            }],
        ),

        # ── Robot State Publisher (reads URDF, publishes TF) ──
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            name="robot_state_publisher",
            output="screen",
            parameters=[{"robot_description": robot_description}],
            remappings=[("/joint_states", "/alpha1s/joint_states")],
        ),

        # ── RViz ──
        Node(
            package="rviz2",
            executable="rviz2",
            name="rviz2",
            output="screen",
            arguments=["-d", os.path.join(pkg_dir, "config", "alpha1s.rviz")],
        ),
    ])
