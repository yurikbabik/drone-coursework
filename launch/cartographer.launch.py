"""Cartographer 2D SLAM для дрона iris з 2D LiDAR (курсовий проєкт, варіант 32).

Запускає:
  * cartographer_node                — SLAM за /scan і /odometry, публікує TF map->odom;
  * cartographer_occupancy_grid_node — публікує nav_msgs/OccupancyGrid у /map;
  * rviz2 (необов'язково)            — карта, скан, TF, одометрія.

Приклад:
    source scripts/env.sh
    ros2 launch launch/cartographer.launch.py rviz:=true resolution:=0.05
"""
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

PROJECT_ROOT = Path(__file__).resolve().parent.parent
CONFIG_DIR = PROJECT_ROOT / "config"


def generate_launch_description() -> LaunchDescription:
    use_sim_time = LaunchConfiguration("use_sim_time")

    arguments = [
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        DeclareLaunchArgument("rviz", default_value="true", description="Відкрити RViz."),
        DeclareLaunchArgument(
            "configuration_directory",
            default_value=str(CONFIG_DIR / "cartographer"),
        ),
        DeclareLaunchArgument(
            "configuration_basename", default_value="cartographer_2d.lua"
        ),
        DeclareLaunchArgument(
            "resolution", default_value="0.05", description="Розмір клітини /map, м."
        ),
        DeclareLaunchArgument(
            "publish_period_sec",
            default_value="1.0",
            description="Період публікації /map, с.",
        ),
        DeclareLaunchArgument("scan_topic", default_value="/scan"),
        DeclareLaunchArgument("odom_topic", default_value="/odometry"),
        DeclareLaunchArgument(
            "rviz_config", default_value=str(CONFIG_DIR / "rviz" / "mapping.rviz")
        ),
    ]

    cartographer = Node(
        package="cartographer_ros",
        executable="cartographer_node",
        name="cartographer_node",
        output="screen",
        parameters=[{"use_sim_time": use_sim_time}],
        arguments=[
            "-configuration_directory", LaunchConfiguration("configuration_directory"),
            "-configuration_basename", LaunchConfiguration("configuration_basename"),
        ],
        remappings=[
            ("scan", LaunchConfiguration("scan_topic")),
            ("odom", LaunchConfiguration("odom_topic")),
        ],
    )

    occupancy_grid = Node(
        package="cartographer_ros",
        executable="cartographer_occupancy_grid_node",
        name="cartographer_occupancy_grid_node",
        output="screen",
        parameters=[{"use_sim_time": use_sim_time}],
        arguments=[
            "-resolution", LaunchConfiguration("resolution"),
            "-publish_period_sec", LaunchConfiguration("publish_period_sec"),
        ],
    )

    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="log",
        arguments=["-d", LaunchConfiguration("rviz_config")],
        parameters=[{"use_sim_time": ParameterValue(use_sim_time, value_type=bool)}],
        condition=IfCondition(LaunchConfiguration("rviz")),
    )

    return LaunchDescription(arguments + [cartographer, occupancy_grid, rviz])
