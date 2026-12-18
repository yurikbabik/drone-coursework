"""Gazebo (світ maze) + ArduPilot SITL з ~/ardu_ws + 2D LiDAR + Cartographer.

Використовує iris_maze.launch.py з ardupilot_gz_bringup з lidar_dim:=2,
вимикає його RViz і запускає власний RViz з картою /map (launch/cartographer.launch.py).
Gazebo-сервер запускається тут же зі згенерованою копією maze.sdf (run/worlds/),
щоб крок фізики можна було задати параметром; оригінал у ~/ardu_ws не змінюється.

    source scripts/env.sh
    ros2 launch launch/sim_mapping.launch.py                 # GUI Gazebo і RViz, без прискорень
    ros2 launch launch/sim_mapping.launch.py fast:=true      # найшвидший стабільний (FAST_PRESET)
    ros2 launch launch/sim_mapping.launch.py gui:=false slam_rviz:=false  # без вікон
    ros2 launch launch/sim_mapping.launch.py video:=true     # для відео: Gazebo і RViz поруч, 1280x800
    # Експериментальні (стабільність НЕ підтверджено, у fast не входять):
    ros2 launch launch/sim_mapping.launch.py physics_step:=0.00125 gz_cpus:=2,3 ap_cpus:=3
"""
import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext, LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    SetLaunchConfiguration,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

LAUNCH_DIR = Path(__file__).resolve().parent
PROJECT_ROOT = LAUNCH_DIR.parent
DEFAULT_STEP = "0.001"  # крок фізики в оригінальному maze.sdf
MAX_STEP = 1.0 / 720.0  # межа ArduCopter: гіроскоп >= 1,8 x SCHED_LOOP_RATE (400 Гц)

# Найшвидший стабільний варіант за замірами 2026-12-17 (4 vCPU, docs/performance.md):
# без вікон Gazebo і RViz, крок 1 мс, без прив'язки до ядер — RTF ~0,34-0,36, зліт/висіння/
# посадка стабільні. Крок 2 мс відкинуто: ArduCopter не армиться (гіроскоп 500 Гц < 720 Гц).
# Прив'язка до ядер не дала приросту, а її стабільність окремо не підтверджена.
FAST_PRESET = {
    "gui": "false", "slam_rviz": "false",
    "physics_step": DEFAULT_STEP, "gz_cpus": "", "ap_cpus": "",
}
TUNABLE = ("physics_step", "gz_cpus", "ap_cpus")


def make_world(physics_step: str) -> Path:
    """Копія maze.sdf із заданим кроком фізики в run/worlds/."""
    step = float(physics_step)
    if not 0.0005 <= step <= MAX_STEP:
        # ArduCopter 4.8 (SCHED_LOOP_RATE=400) не армиться, якщо частота гіроскопа
        # < 1,8 x 400 = 720 Гц ("Gyro 0 rate 500Hz < loop rate*1.8"): крок <= 1/720 с.
        raise ValueError(f"physics_step={step} поза діапазоном 0.0005..{MAX_STEP:.5f} с")
    src = Path(get_package_share_directory("ardupilot_gz_gazebo")) / "worlds" / "maze.sdf"
    text = src.read_text()
    tag = f"<max_step_size>{DEFAULT_STEP}</max_step_size>"
    if text.count(tag) != 1:
        raise RuntimeError(f"У {src} не знайдено рівно один {tag}")
    out_dir = PROJECT_ROOT / "run" / "worlds"
    out_dir.mkdir(parents=True, exist_ok=True)
    out = out_dir / f"maze_step{step * 1000:g}ms.sdf"
    out.write_text(text.replace(tag, f"<max_step_size>{step:g}</max_step_size>"))
    return out


def is_true(context: LaunchContext, name: str) -> bool:
    return LaunchConfiguration(name).perform(context).lower() in ("1", "true", "yes")


def video_actions() -> list:
    """Режим відео: власне вікно Gazebo (video_gui.config), RViz з video.rviz, вікна поруч."""
    pkg_ros_gz_sim = Path(get_package_share_directory("ros_gz_sim"))
    gui_config = PROJECT_ROOT / "config" / "gazebo" / "video_gui.config"
    return [
        SetLaunchConfiguration("slam_rviz", "true"),
        SetLaunchConfiguration("slam_rviz_config", str(PROJECT_ROOT / "config" / "rviz" / "video.rviz")),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(pkg_ros_gz_sim / "launch" / "gz_sim.launch.py")),
            launch_arguments={"gz_args": f"-v3 -g --gui-config {gui_config}"}.items(),
        ),
        ExecuteProcess(cmd=["python3", str(PROJECT_ROOT / "scripts" / "arrange_windows.py")],
                       name="arrange_windows", output="screen"),
    ]


def setup(context: LaunchContext):
    fast = is_true(context, "fast")
    video = is_true(context, "video")
    cfg = {k: LaunchConfiguration(k).perform(context) for k in TUNABLE}
    # iris_gui — чи запускати GUI Gazebo з iris_maze: як gui, але не в fast і не в video.
    iris_gui = "false" if (fast or video) else LaunchConfiguration("gui").perform(context)
    actions = [SetLaunchConfiguration("iris_gui", iris_gui)]
    if video:
        fast = False  # відео потребує вікон; решта як у fast: крок 1 мс, без прив'язки
        cfg = {k: FAST_PRESET[k] for k in TUNABLE}
        actions += video_actions()
    elif fast:
        cfg = {k: FAST_PRESET[k] for k in TUNABLE}
        # gui і slam_rviz читаються наступними include, тож задаємо їх тут, до них.
        actions += [SetLaunchConfiguration(k, FAST_PRESET[k]) for k in ("gui", "slam_rviz")]
    world = make_world(cfg["physics_step"])
    pkg_ros_gz_sim = Path(get_package_share_directory("ros_gz_sim"))

    actions += [
        LogInfo(msg=f"[sim_mapping] fast={fast}, video={video}, physics_step={cfg['physics_step']} с, "
                    f"gz_cpus='{cfg['gz_cpus']}', ap_cpus='{cfg['ap_cpus']}', world={world}"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(pkg_ros_gz_sim / "launch" / "gz_sim.launch.py")),
            launch_arguments={"gz_args": f"-v3 -s -r {world}"}.items(),
        ),
    ]
    if cfg["gz_cpus"] or cfg["ap_cpus"]:
        actions.append(ExecuteProcess(
            cmd=[str(PROJECT_ROOT / "scripts" / "pin_sim_cpus.sh"), str(os.getpid()),
                 cfg["gz_cpus"], cfg["ap_cpus"]],
            name="pin_sim_cpus", output="screen",
        ))
    return actions


def generate_launch_description() -> LaunchDescription:
    bringup = Path(get_package_share_directory("ardupilot_gz_bringup"))

    arguments = [
        DeclareLaunchArgument("gui", default_value="true", description="Gazebo GUI."),
        DeclareLaunchArgument("slam_rviz", default_value="true",
                              description="RViz з картою /map."),
        DeclareLaunchArgument("slam", default_value="true",
                              description="Запускати Cartographer (false — запис сенсорів для офлайн-SLAM)."),
        DeclareLaunchArgument("slam_delay", default_value="8.0",
                              description="Затримка старту Cartographer, с."),
        DeclareLaunchArgument("fast", default_value="false",
                              description="Найшвидший стабільний режим: без вікон, крок 1 мс, без "
                                          "прив'язки (перекриває gui, slam_rviz, physics_step, "
                                          "gz_cpus, ap_cpus)."),
        DeclareLaunchArgument("video", default_value="false",
                              description="Для запису відео: Gazebo і RViz поруч на екрані 1280x800 "
                                          "(перекриває fast)."),
        DeclareLaunchArgument("slam_rviz_config",
                              default_value=str(PROJECT_ROOT / "config" / "rviz" / "mapping.rviz"),
                              description="Файл конфігурації RViz."),
        DeclareLaunchArgument("physics_step", default_value=DEFAULT_STEP,
                              description="Крок фізики Gazebo, с (0.0005..0.00138)."),
        DeclareLaunchArgument("gz_cpus", default_value="",
                              description="Ядра для Gazebo-сервера (taskset), напр. 2,3."),
        DeclareLaunchArgument("ap_cpus", default_value="",
                              description="Ядра для arducopter (taskset), напр. 3."),
    ]

    # Увага: IncludeLaunchDescription у Humble не ізолює аргументи, тому
    # rviz:=false для iris_maze стає глобальним. Через це наш RViz керується
    # окремим аргументом slam_rviz. GroupAction(scoped=True) тут не підходить:
    # обробники подій iris_maze читають свої аргументи вже після виходу зі scope.
    # Сервер Gazebo iris_maze вимкнено: його запускає setup() з нашою копією світу.
    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(bringup / "launch" / "iris_maze.launch.py")),
        launch_arguments={
            "lidar_dim": "2",
            "rviz": "false",
            "use_gz_sim_server": "false",
            "use_gz_sim_gui": LaunchConfiguration("iris_gui"),
        }.items(),
    )

    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(LAUNCH_DIR / "cartographer.launch.py")),
        launch_arguments={
            "use_sim_time": "true",
            "rviz": LaunchConfiguration("slam_rviz"),
            "rviz_config": LaunchConfiguration("slam_rviz_config"),
        }.items(),
    )

    # Cartographer стартує після появи TF і /scan, щоб не сипати попередженнями.
    delayed_slam = TimerAction(period=LaunchConfiguration("slam_delay"), actions=[slam],
                               condition=IfCondition(LaunchConfiguration("slam")))

    return LaunchDescription(
        arguments + [OpaqueFunction(function=setup), simulation, delayed_slam]
    )
