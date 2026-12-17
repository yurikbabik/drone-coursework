"""Перешкоди в Gazebo: статична з конфігурації до зльоту і/або динамічна на решті шляху в польоті.

Місце перевіряє cw32_core.obstacles: не на стіні, не на дроні, не в цілі, обхід існує (з урахуванням
уже створених перешкод). Усе — у кадрі odom (= світ Gazebo, дрон стартує в його початку);
активний шлях переводимо з map у odom. Seed і координати — у журнал (подія "obstacle").
"""
import json
import os
import random
import subprocess
import time

from ament_index_python.packages import get_package_share_directory
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String

from cw32_core.geometry import inverse, remaining_path, transform_point
from cw32_core.obstacles import Box, check_obstacle, choose_dynamic, load_walls
from cw32_core.pipeline import PlanningConfig
from cw32_core.planners import AStarPlanner
from cw32_mission.common import PoseSource, declare, now_s, path_points, publish_event, run


class ObstacleSpawner(Node):
    def __init__(self):
        super().__init__("obstacle_spawner")
        self.p = declare(self, static=False, static_x=0.0, static_y=0.0, dynamic=False, seed=-1, size=0.5,
                         height=2.5, safety_margin=0.6, dynamic_delay=5.0, world="maze", world_sdf="")
        sdf = self.p.world_sdf or os.path.join(get_package_share_directory("ardupilot_gz_gazebo"), "worlds", "maze.sdf")
        self.walls = load_walls(sdf)
        self.seed = self.p.seed if self.p.seed >= 0 else int(time.time()) % 100000
        self.rng = random.Random(self.seed)
        self.cfg = PlanningConfig(safety_margin=self.p.safety_margin)
        self.pose = PoseSource(self, max_age=1.0)
        self.events = self.create_publisher(String, "/mission/events", 50)
        self.targets, self.index, self.path, self.odom = None, 0, [], None
        self.follow_since = None
        self.pending = [k for k in ("static", "dynamic") if getattr(self.p, k)]  # ще не створені
        self.create_subscription(Odometry, "/odometry", self.on_odom, qos_profile_sensor_data)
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

    def on_odom(self, msg):
        self.odom = (msg.pose.pose.position.x, msg.pose.pose.position.y)

    def step(self):
        if not self.pending or self.targets is None or self.odom is None:
            return
        rest = self.targets[self.index:]
        if "static" in self.pending:  # до зльоту, щойно відомий маршрут
            x, y = self.p.static_x, self.p.static_y
            reason = check_obstacle(x, y, self.p.size, self.walls, self.odom, rest, AStarPlanner(), self.cfg)
            self.finish("static", x, y, 1, reason)
        map_odom = self.pose.map_from_odom()
        if "dynamic" in self.pending and self.follow_since is not None and map_odom \
                and now_s(self) - self.follow_since >= self.p.dynamic_delay and len(self.path) >= 2:
            odom_map = inverse(map_odom)
            # Лише попереду дрона: /mission/active_path містить і вже пройдену частину.
            rest_path = remaining_path([transform_point(odom_map, q) for q in self.path], self.odom)
            found = choose_dynamic(self.rng, rest_path, self.odom, rest, self.walls,
                                   self.p.size, AStarPlanner(), self.cfg)
            self.finish("dynamic", *(found or (None, None, 0)), "" if found else "не знайдено місця")

    def finish(self, kind, x, y, attempts, reason):
        """Створює перешкоду (якщо місце підходить) і пише подію в журнал."""
        self.pending.remove(kind)
        ok = not reason and self.spawn(kind, x, y)
        if ok:  # наступна перешкода має лишати обхід і з урахуванням цієї
            self.walls.append(Box(x, y, 0.0, self.p.size / 2, self.p.size / 2))
        publish_event(self.events, self, "obstacle", kind=kind, seed=self.seed, x=x, y=y,
                      size=self.p.size, attempts=attempts, spawned=ok, reason=reason, drone=self.odom)
        log = self.get_logger().info if ok else self.get_logger().error
        log(f"перешкода {kind}: ({x}, {y}), seed={self.seed}, створено={ok} {reason}")

    def spawn(self, kind, x, y) -> bool:
        """Сервіс Gazebo /world/<world>/create: статична коробка size x size x height."""
        s, h = self.p.size, self.p.height
        box = f"<geometry><box><size>{s} {s} {h}</size></box></geometry>"
        sdf = (f'<sdf version="1.9"><model name="obstacle_{kind}"><static>true</static><pose>{x} {y} {h / 2} 0 0 0</pose>'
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
