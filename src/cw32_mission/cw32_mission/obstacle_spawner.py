"""Перешкоди в Gazebo: статична з конфігурації до зльоту (Т3) і динамічна на шляху (Т4).

Місце перевіряє cw32_core.obstacles: не на стіні, не на дроні, не в цілі, обхід існує.
Seed, координати й кількість спроб ідуть у журнал (подія "obstacle").
"""
import json
import os
import random
import subprocess
import time

from ament_index_python.packages import get_package_share_directory
from nav_msgs.msg import Path
from rclpy.node import Node
from std_msgs.msg import String

from cw32_core.obstacles import check_obstacle, choose_dynamic, load_walls
from cw32_core.pipeline import PlanningConfig
from cw32_core.planners import AStarPlanner
from cw32_mission.common import PoseSource, declare, now_s, path_points, publish_event, run


class ObstacleSpawner(Node):
    def __init__(self):
        super().__init__("obstacle_spawner")
        self.p = declare(self, scenario="none", static_x=0.0, static_y=0.0, seed=-1, size=0.5, height=2.5,
                         safety_margin=0.6, dynamic_delay=5.0, world="maze", world_sdf="")
        if self.p.scenario not in ("none", "static", "dynamic"):
            raise ValueError("scenario має бути none, static або dynamic")
        sdf = self.p.world_sdf or os.path.join(get_package_share_directory("ardupilot_gz_gazebo"), "worlds", "maze.sdf")
        self.walls = load_walls(sdf)
        self.seed = self.p.seed if self.p.seed >= 0 else int(time.time()) % 100000
        self.rng = random.Random(self.seed)
        self.cfg = PlanningConfig(safety_margin=self.p.safety_margin)
        self.pose = PoseSource(self, max_age=1.0)
        self.events = self.create_publisher(String, "/mission/events", 50)
        self.targets, self.index, self.path = None, 0, []
        self.follow_since, self.done = None, self.p.scenario == "none"
        self.create_subscription(String, "/mission/events", self.on_event, 50)
        self.create_subscription(Path, "/mission/active_path", lambda m: setattr(self, "path", path_points(m)), 10)
        self.create_timer(0.5, self.step)

    def on_event(self, msg):
        e = json.loads(msg.data)
        if e["type"] == "route":
            self.targets = [tuple(t) for t in e["targets"]]
        elif e["type"] == "state":
            self.index = e["waypoint"]
            following = e["state"] == "FOLLOWING"
            self.follow_since = (self.follow_since or now_s(self)) if following else None

    def step(self):
        pose = self.pose.get()
        if self.done or self.targets is None or pose is None:
            return
        rest = self.targets[self.index:]
        if self.p.scenario == "static":  # до зльоту, щойно відомий маршрут
            x, y = self.p.static_x, self.p.static_y
            reason = check_obstacle(x, y, self.p.size, self.walls, pose[:2], rest, AStarPlanner(), self.cfg)
            self.finish(x, y, 1, reason)
        elif self.follow_since is not None and now_s(self) - self.follow_since >= self.p.dynamic_delay \
                and len(self.path) >= 2:
            found = choose_dynamic(self.rng, [pose[:2]] + self.path[1:], pose[:2], rest, self.walls,
                                   self.p.size, AStarPlanner(), self.cfg)
            self.finish(*(found or (None, None, 0)), "" if found else "не знайдено місця")

    def finish(self, x, y, attempts, reason):
        """Створює перешкоду (якщо місце підходить) і пише подію в журнал."""
        self.done = True
        ok = not reason and self.spawn(x, y)
        publish_event(self.events, self, "obstacle", kind=self.p.scenario, seed=self.seed, x=x, y=y,
                      size=self.p.size, attempts=attempts, spawned=ok, reason=reason)
        log = self.get_logger().info if ok else self.get_logger().error
        log(f"перешкода {self.p.scenario}: ({x}, {y}), seed={self.seed}, створено={ok} {reason}")

    def spawn(self, x, y) -> bool:
        """Сервіс Gazebo /world/<world>/create: статична коробка size x size x height."""
        s, h = self.p.size, self.p.height
        box = f"<geometry><box><size>{s} {s} {h}</size></box></geometry>"
        sdf = (f'<sdf version="1.9"><model name="obstacle"><static>true</static><pose>{x} {y} {h / 2} 0 0 0</pose>'
               f'<link name="link"><collision name="c">{box}</collision><visual name="v">{box}'
               f'<material><diffuse>1 0 0 1</diffuse></material></visual></link></model></sdf>')
        req = f"sdf: {json.dumps(sdf)} allow_renaming: true"
        try:
            out = subprocess.run(["gz", "service", "-s", f"/world/{self.p.world}/create", "--reqtype",
                                  "gz.msgs.EntityFactory", "--reptype", "gz.msgs.Boolean", "--timeout", "5000",
                                  "--req", req], capture_output=True, text=True, timeout=15)
        except (OSError, subprocess.TimeoutExpired) as exc:
            self.get_logger().error(f"gz service: {exc}")
            return False
        return "data: true" in out.stdout


def main():
    run(ObstacleSpawner)
