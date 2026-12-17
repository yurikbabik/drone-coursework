"""Сервіс планування /planning/plan_path: карта Cartographer + замінний алгоритм (FR-5, FR-6, NFR-8)."""
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.node import Node

from cw32_core.pipeline import PlanningConfig, plan_path
from cw32_core.planners import create_planner
from cw32_interfaces.srv import PlanPath
from cw32_mission.common import declare, grid_from_msg, make_path, now_s, run


class Planner(Node):
    def __init__(self):
        super().__init__("planner")
        self.p = declare(self, algorithm="astar", neighbors=4, heuristic="manhattan", weight=1.0,
                         safety_margin=0.6, occupied_threshold=65, unknown_cost=5.0,
                         smoothing="until_converged", map_timeout=10.0)
        self.planner = create_planner(self.p.algorithm, neighbors=self.p.neighbors,
                                      heuristic=self.p.heuristic, weight=self.p.weight)
        self.cfg = PlanningConfig(self.p.safety_margin, self.p.occupied_threshold, self.p.unknown_cost,
                                  self.p.smoothing)
        self.map, self.map_time = None, None
        self.create_subscription(OccupancyGrid, "/map", self.on_map, 1)
        self.path_pub = self.create_publisher(Path, "/planning/path", 1)  # для RViz
        self.create_service(PlanPath, "/planning/plan_path", self.on_request)
        self.get_logger().info(f"алгоритм {self.p.algorithm}, відступ {self.p.safety_margin} м")

    def on_map(self, msg):
        self.map, self.map_time = msg, now_s(self)

    def on_request(self, req, resp):
        if self.map is None or now_s(self) - self.map_time > self.p.map_timeout:
            resp.success, resp.reason = False, "немає актуальної карти /map"
            return resp
        out = plan_path(self.planner, grid_from_msg(self.map), (req.start.x, req.start.y),
                        (req.goal.x, req.goal.y), self.cfg)
        resp.success, resp.reason = out.success, out.reason
        for key, value in out.stats.items():  # показники табл. 7
            setattr(resp, key, type(getattr(resp, key))(value))
        resp.path = make_path(self, out.points)
        if out.success:
            self.path_pub.publish(resp.path)
        self.get_logger().info(f"план: {out.reason or 'успіх'}, {out.stats}")
        return resp


def main():
    run(Planner)
