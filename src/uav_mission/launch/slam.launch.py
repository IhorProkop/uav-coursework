import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    config_directory = os.path.join(get_package_share_directory("uav_mission"), "config")
    use_sim_time = LaunchConfiguration("use_sim_time")
    resolution = LaunchConfiguration("map_resolution")
    return LaunchDescription(
        [
            DeclareLaunchArgument("use_sim_time", default_value="true"),
            DeclareLaunchArgument("map_resolution", default_value="0.05"),
            Node(
                package="cartographer_ros",
                executable="cartographer_node",
                name="cartographer_node",
                output="log",
                parameters=[{"use_sim_time": use_sim_time}],
                arguments=[
                    "-configuration_directory",
                    config_directory,
                    "-configuration_basename",
                    "cartographer.lua",
                ],
                remappings=[("/odom", "/odometry")],
            ),
            Node(
                package="cartographer_ros",
                executable="cartographer_occupancy_grid_node",
                name="cartographer_occupancy_grid_node",
                output="log",
                parameters=[{"use_sim_time": use_sim_time}, {"resolution": resolution}],
            ),
        ]
    )
