from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    local_ekf_config_path = os.path.join(
        get_package_share_directory("husky_sim_nav"), "config", "local_ekf.yaml"
    )
    global_ekf_config_path = os.path.join(
        get_package_share_directory("husky_sim_nav"), "config", "global_ekf.yaml"
    )
    navsat_transform_config_path = os.path.join(
        get_package_share_directory("husky_sim_nav"), "config", "navsat_transform.yaml"
    )
    remappings = [('/tf', '/a200_0000/tf'),
    ('/tf_static', '/a200_0000/tf_static')]

    return LaunchDescription(
        [
            # forwarding topics from the a200_0000 namespace to the root namespace
            # Node(
            #     package='topic_tools',
            #     executable='relay',
            #     name='tf_relay',
            #     arguments=['/a200_0000/tf', '/tf'],
            # ),
            # Node(
            #     package='topic_tools',
            #     executable='relay',
            #     name='tf_static_relay',
            #     arguments=['/a200_0000/tf_static', '/tf_static'],
            # ),
            Node(
                package="robot_localization",
                executable="ekf_node",
                name="ekf_node",
                output="screen",
                parameters=[local_ekf_config_path, {"use_sim_time": True}],
                remappings=remappings + [("odometry/filtered", "odometry/filtered/local")],
            ),
            Node(
                package="robot_localization",
                executable="ekf_node",
                name="ekf_node",
                output="screen",
                parameters=[global_ekf_config_path, {"use_sim_time": True}],
                remappings=remappings + [("odometry/filtered", "odometry/filtered/global")],
            ),
            Node(
                package="robot_localization",
                executable="navsat_transform_node",
                name="navsat_transform_node",
                output="screen",
                parameters=[navsat_transform_config_path, {"use_sim_time": True}],
                remappings=remappings + [
                    # -- Inputs
                    ("imu/data", "/a200_0000/sensors/imu_0/data"),
                    ("gps/fix", "/a200_0000/sensors/gps_0/fix"),
                    ("odometry/filtered", "odometry/filtered/global"),
                ],
            ),
        ]
    )