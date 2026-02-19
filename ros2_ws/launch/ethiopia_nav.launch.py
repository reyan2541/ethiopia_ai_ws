#!/usr/bin/env python3
"""
Question 5 — Gazebo Launch File

Launches:
  1. Gazebo Sim with the Ethiopia world
  2. ros_gz_bridge — bridges all sensor topics to ROS 2
  3. (Optional) RViz for visualisation

Usage:
    ros2 launch ethiopia_navigation ethiopia_nav.launch.py
    ros2 launch ethiopia_navigation ethiopia_nav.launch.py \
        start:="Addis Ababa" goal:="Harar"
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    TimerAction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node


PKG = "ethiopia_navigation"


def generate_launch_description():
    pkg_dir   = get_package_share_directory(PKG)
    world_file = os.path.join(pkg_dir, "worlds", "ethiopia.world")
    model_path = os.path.join(pkg_dir, "models")

    # ── Launch arguments ────────────────────────────────────────────────────
    start_arg = DeclareLaunchArgument(
        "start", default_value="Addis Ababa",
        description="Starting city for BFS navigation"
    )
    goal_arg = DeclareLaunchArgument(
        "goal", default_value="Harar",
        description="Goal city for BFS navigation"
    )

    start_city = LaunchConfiguration("start")
    goal_city  = LaunchConfiguration("goal")

    # ── Gazebo Sim ──────────────────────────────────────────────────────────
    gazebo = ExecuteProcess(
        cmd=[
            "gz", "sim", "-r",
            world_file,
            "--render-engine", "ogre2",
        ],
        additional_env={
            "GZ_SIM_RESOURCE_PATH": model_path,
        },
        output="screen",
    )

    # ── ROS–GZ bridge ──────────────────────────────────────────────────────
    # Bridges Gazebo topics → ROS 2 topics and vice-versa
    bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="ros_gz_bridge",
        arguments=[
            # cmd_vel  : ROS → Gazebo
            "/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist",
            # odom     : Gazebo → ROS
            "/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry",
            # Lidar    : Gazebo → ROS
            "/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan",
            # IMU      : Gazebo → ROS
            "/imu@sensor_msgs/msg/Imu[gz.msgs.IMU",
            # Camera   : Gazebo → ROS
            "/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image",
            # TF       : Gazebo → ROS
            "/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V",
        ],
        output="screen",
    )

    # ── BFS Navigator node (starts 5 s after Gazebo to allow world load) ──
    navigator = TimerAction(
        period=5.0,
        actions=[
            Node(
                package=PKG,
                executable="navigator",
                name="ethiopia_navigator",
                parameters=[{
                    "start":          start_city,
                    "goal":           goal_city,
                    "linear_speed":   1.5,
                    "angular_speed":  1.8,
                    "goal_tolerance": 1.5,
                }],
                output="screen",
            )
        ]
    )

    return LaunchDescription([
        start_arg,
        goal_arg,
        gazebo,
        bridge,
        navigator,
    ])
