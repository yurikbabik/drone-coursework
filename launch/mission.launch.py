"""Наші вузли місії + (за замовчуванням) симуляція з launch/sim_mapping.launch.py.

    ros2 launch launch/mission.launch.py mode:=hover                 # зліт, зависання, посадка
    ros2 launch launch/mission.launch.py scenario:=T3_static         # маршрут зі статичною перешкодою
    ros2 launch launch/mission.launch.py waypoint_tolerance:=0.40    # експеримент Т5
    ros2 launch launch/mission.launch.py sim:=false                  # симуляція вже працює окремо
    ros2 launch launch/mission.launch.py video:=true                 # вікна Gazebo і RViz поруч для відео
"""
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

ROOT = Path(__file__).resolve().parent.parent
NODES = ["mission_manager", "planner", "path_follower", "flight_interface", "monitor",
         "mission_logger", "obstacle_spawner"]


def nodes(context):
    arg = lambda name: LaunchConfiguration(name).perform(context)  # noqa: E731
    files = [str(ROOT / "config" / "mission.yaml"), str(ROOT / "config" / "scenarios" / f"{arg('scenario')}.yaml")]
    overrides = {
        "mission_manager": {"mode": arg("mode"), "route_file": str(ROOT / arg("route")),
                            "waypoint_tolerance": float(arg("waypoint_tolerance"))},
        "mission_logger": {"log_dir": str(ROOT / "log" / "runs"), "run_id": arg("run_id"),
                           "scenario": arg("mode") if arg("mode") == "hover" else arg("scenario"),
                           "study_parameter": "waypoint_tolerance", "study_value": arg("waypoint_tolerance")},
    }
    return [Node(package="cw32_mission", executable=n, name=n, output="screen", emulate_tty=True,
                 parameters=files + [overrides.get(n, {})]) for n in NODES]


def generate_launch_description():
    args = {"mode": "mission", "scenario": "T2_route", "route": "config/routes/R04_v32.yaml",
            "waypoint_tolerance": "0.20", "run_id": "", "sim": "true", "fast": "true", "video": "false"}
    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(ROOT / "launch" / "sim_mapping.launch.py")),
        launch_arguments={"fast": LaunchConfiguration("fast"), "video": LaunchConfiguration("video")}.items(),
        condition=IfCondition(LaunchConfiguration("sim")))
    return LaunchDescription([DeclareLaunchArgument(k, default_value=v) for k, v in args.items()]
                             + [sim, OpaqueFunction(function=nodes)])
