#!/usr/bin/env python3

import os
from launch import LaunchDescription
from launch.actions import (
    IncludeLaunchDescription,
    ExecuteProcess,
    DeclareLaunchArgument,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    # Declare launch arguments
    world_arg = DeclareLaunchArgument(
        "world", default_value="orchard", description="World to load in Gazebo"
    )

    # Get package directories
    husky_sim_nav_dir = get_package_share_directory("husky_sim_nav")

    # Gazebo simulation launch
    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [
                get_package_share_directory("clearpath_gz"),
                "/launch/simulation.launch.py",
            ]
        ),
        launch_arguments={"world": LaunchConfiguration("world")}.items(),
    )

    # Nav2 bringup launch
    nav2_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [husky_sim_nav_dir, "/launch/nav2_bringup.launch.py"]
        )
    )

    # Localization launch
    localization_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [husky_sim_nav_dir, "/launch/localization.launch.py"]
        )
    )

    # Mission interface node
    mission_interface_node = Node(
        package="mission_interface",
        executable="mission_interface",
        name="mission_interface",
        output="screen",
    )

    return LaunchDescription(
        [
            world_arg,
            gazebo_launch,
            nav2_launch,
            localization_launch,
            mission_interface_node,
        ]
    )
