"""
Launch Alpha 1S in Gazebo (Harmonic / Fortress).

For developers without an NVIDIA GPU who can't run Isaac Lab.
Uses the same URDF and ros2_control config.

Usage:
  ros2 launch alpha1s_ros2 gazebo.launch.py
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    ExecuteProcess,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_dir = get_package_share_directory("alpha1s_ros2")
    urdf_file = os.path.join(pkg_dir, "urdf", "alpha1s.urdf")

    with open(urdf_file, "r") as f:
        robot_description = f.read()

    return LaunchDescription([
        # ── Gazebo ──
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([
                os.path.join(
                    get_package_share_directory("ros_gz_sim"),
                    "launch", "gz_sim.launch.py",
                )
            ]),
            launch_arguments={"gz_args": "-r empty.sdf"}.items(),
        ),

        # ── Spawn robot ──
        Node(
            package="ros_gz_sim",
            executable="create",
            arguments=[
                "-name", "alpha1s",
                "-topic", "/robot_description",
                "-z", "0.25",
            ],
            output="screen",
        ),

        # ── Robot State Publisher ──
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            output="screen",
            parameters=[{"robot_description": robot_description}],
        ),

        # ── ros2_control ──
        Node(
            package="controller_manager",
            executable="ros2_control_node",
            parameters=[
                {"robot_description": robot_description},
                os.path.join(pkg_dir, "config", "ros2_controllers.yaml"),
            ],
            output="screen",
        ),

        # ── Spawn controllers ──
        ExecuteProcess(
            cmd=[
                "ros2", "control", "load_controller", "--set-state", "active",
                "joint_state_broadcaster",
            ],
            output="screen",
        ),
        ExecuteProcess(
            cmd=[
                "ros2", "control", "load_controller", "--set-state", "active",
                "joint_trajectory_controller",
            ],
            output="screen",
        ),

        # ── Bridge Gazebo ↔ ROS topics ──
        Node(
            package="ros_gz_bridge",
            executable="parameter_bridge",
            arguments=[
                "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
            ],
            output="screen",
        ),
    ])
