#!/usr/bin/env python3
"""Додає перешкоду-коробку в заданій точці світу під час польоту (для демонстрації на захисті).

Місце перевіряє та сама функція, що й obstacle_spawner (cw32_core.obstacles.check_obstacle):
не на стіні, не на дроні (/odometry), не в контрольній точці, обхід з безпечним відступом існує.
Ураховує стіни maze.sdf і всі вже створені перешкоди (моделі obstacle_* у Gazebo), щоб нова
не перекрила єдиний прохід. Якщо місце не підходить — друкує причину й нічого не створює.

    scripts/add_obstacle.sh X Y            # через обгортку (середовище ROS)
    python3 scripts/add_obstacle.py X Y [--route ...] [--check-only]

Координати — кадр світу Gazebo (= odom: дрон стартує в його початку, design.md, розд. 12).
Контрольні точки: з подій поточного запуску (log/runs/<run_id>/events.csv: маршрут і номер поточної
точки), інакше — усі точки з файлу маршруту відносно старту (0; 0).
"""
from __future__ import annotations

import argparse
import csv
import json
import re
import subprocess
import sys
import time
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "src" / "cw32_core"))
from cw32_core.geometry import offsets_to_targets  # noqa: E402
from cw32_core.obstacles import Box, check_obstacle, load_walls  # noqa: E402
from cw32_core.pipeline import PlanningConfig  # noqa: E402
from cw32_core.planners import create_planner  # noqa: E402
from cw32_core.route import load_route  # noqa: E402


def config() -> dict:
    """Безпечний відступ, розмір перешкоди й алгоритм — з config/mission.yaml (як у вузлів)."""
    y = yaml.safe_load((ROOT / "config" / "mission.yaml").read_text(encoding="utf-8"))
    spawner = y["obstacle_spawner"]["ros__parameters"]
    planner = y["planner"]["ros__parameters"]
    return {"margin": float(y["/**"]["ros__parameters"]["safety_margin"]),
            "size": float(spawner["size"]), "height": float(spawner["height"]), "world": spawner["world"],
            "planner": create_planner(planner["algorithm"], neighbors=planner["neighbors"],
                                      heuristic=planner["heuristic"], weight=planner["weight"])}


def gz(*args: str, timeout: float = 15) -> str:
    out = subprocess.run(["gz", *args], capture_output=True, text=True, timeout=timeout)
    return out.stdout


def drone_position() -> tuple[float, float] | None:
    """Положення дрона з /odometry (одне повідомлення)."""
    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.qos import qos_profile_sensor_data
    rclpy.init()
    node = rclpy.create_node("add_obstacle")
    got = []
    node.create_subscription(Odometry, "/odometry",
                             lambda m: got.append((m.pose.pose.position.x, m.pose.pose.position.y)),
                             qos_profile_sensor_data)
    end = time.monotonic() + 10.0
    while not got and time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.2)
    node.destroy_node()
    rclpy.try_shutdown()
    return got[-1] if got else None


def existing_obstacles(size: float) -> list[tuple[str, Box]]:
    """Моделі obstacle_* у Gazebo (статична, динамічна, додані раніше) як прямокутники."""
    names = re.findall(r"^\s*-\s*(obstacle_\S+)\s*$", gz("model", "--list"), re.M)
    boxes = []
    for name in names:
        nums = re.findall(r"-?\d+(?:\.\d+)?(?:e-?\d+)?", gz("model", "-m", name, "-p").split("XYZ")[-1])
        # Після «XYZ (m) ] [ RPY (rad) ]:» ідуть x y z, потім roll pitch yaw.
        if len(nums) >= 6:
            x, y, yaw = float(nums[0]), float(nums[1]), float(nums[5])
            boxes.append((name, Box(x, y, yaw, size / 2, size / 2)))
    return boxes


def remaining_targets(route_file: Path) -> tuple[list, str]:
    """Ще не досягнуті контрольні точки: з events.csv поточного запуску або з файлу маршруту."""
    runs = sorted((ROOT / "log" / "runs").glob("*/events.csv"), key=lambda p: p.stat().st_mtime)
    if runs and time.time() - runs[-1].stat().st_mtime < 600:
        targets, index, terminal = None, 0, False
        with runs[-1].open(encoding="utf-8") as f:
            for row in csv.DictReader(f):
                e = json.loads(row["data"])
                if e["type"] == "route":
                    targets = [tuple(t) for t in e["targets"]]
                elif e["type"] == "state":
                    index = e["waypoint"]
                    terminal = e["state"] in ("COMPLETED", "ABORTED", "FAILED_ON_GROUND")
        if targets is not None and not terminal:
            return targets[index:], f"поточний запуск {runs[-1].parent.name}, точки з P{index + 1}"
    return offsets_to_targets((0.0, 0.0), load_route(str(route_file))), f"усі точки {route_file.name}"


def spawn(name: str, x: float, y: float, size: float, height: float, world: str) -> bool:
    box = f"<geometry><box><size>{size} {size} {height}</size></box></geometry>"
    sdf = (f'<sdf version="1.9"><model name="{name}"><static>true</static><pose>{x} {y} {height / 2} 0 0 0</pose>'
           f'<link name="link"><collision name="c">{box}</collision><visual name="v">{box}'
           f'<material><diffuse>1 0 0 1</diffuse></material></visual></link></model></sdf>')
    out = gz("service", "-s", f"/world/{world}/create", "--reqtype", "gz.msgs.EntityFactory",
             "--reptype", "gz.msgs.Boolean", "--timeout", "5000",
             "--req", f"sdf: {json.dumps(sdf)} allow_renaming: true")
    return "data: true" in out


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("x", type=float, help="X у кадрі світу, м")
    ap.add_argument("y", type=float, help="Y у кадрі світу, м")
    ap.add_argument("--route", type=Path, default=ROOT / "config" / "routes" / "R04_v32.yaml")
    ap.add_argument("--world-sdf", type=Path, help="maze.sdf (типово з пакета ardupilot_gz_gazebo)")
    ap.add_argument("--check-only", action="store_true", help="лише перевірити місце, не створювати")
    a = ap.parse_args()

    cfg = config()
    if a.world_sdf is None:
        from ament_index_python.packages import get_package_share_directory
        a.world_sdf = Path(get_package_share_directory("ardupilot_gz_gazebo")) / "worlds" / "maze.sdf"
    walls = load_walls(str(a.world_sdf))
    drone = drone_position()
    if drone is None:
        print("ВІДМОВА: немає /odometry — симуляція не працює?")
        return 2
    obstacles = existing_obstacles(cfg["size"])
    targets, source = remaining_targets(a.route)
    print(f"дрон ({drone[0]:.2f}; {drone[1]:.2f}); перешкоди в Gazebo: "
          + (", ".join(f"{n} ({b.cx:.2f}; {b.cy:.2f})" for n, b in obstacles) or "немає")
          + f"; контрольні точки: {source}")

    planning = PlanningConfig(safety_margin=cfg["margin"])
    reason = check_obstacle(a.x, a.y, cfg["size"], walls + [b for _, b in obstacles], drone, targets,
                            cfg["planner"], planning)
    if reason == "на стіні" and not check_obstacle(a.x, a.y, cfg["size"], walls, drone, [], cfg["planner"],
                                                   planning) == "на стіні":
        reason = "на іншій перешкоді"
    if reason:
        print(f"ВІДМОВА: ({a.x:.2f}; {a.y:.2f}) — {reason}. Перешкоду не створено.")
        return 1
    if a.check_only:
        print(f"МІСЦЕ ПІДХОДИТЬ: ({a.x:.2f}; {a.y:.2f}) (--check-only, нічого не створено)")
        return 0
    if not spawn("obstacle_manual", a.x, a.y, cfg["size"], cfg["height"], cfg["world"]):
        print("ПОМИЛКА: сервіс Gazebo /world/<world>/create не підтвердив створення")
        return 3
    print(f"СТВОРЕНО: коробка {cfg['size']} × {cfg['size']} × {cfg['height']} м у ({a.x:.2f}; {a.y:.2f})")
    return 0


if __name__ == "__main__":
    sys.exit(main())
