"""Нагляд у польоті: свіжість даних, небезпечна близькість і розбіжність SLAM з /odometry (FR-12),
блокування шляху (FR-9, FR-10).

/safety/status  — "OK", "WARN: ..." або "CRITICAL: ..." (критичне -> аварійна посадка)
/path_monitor/blocked — причина, якщо на решті активного шляху з'явилася перешкода
"""
from ardupilot_msgs.msg import Status
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

from cw32_core.follower import obstacle_ahead, scan_points
from cw32_core.geometry import point_segment_distance
from cw32_core.grid import build_cost_grid
from cw32_core.pipeline import path_blocked
from cw32_mission.common import PoseSource, declare, grid_from_msg, now_s, path_points, run, slam_drift


class Monitor(Node):
    def __init__(self):
        super().__init__("monitor")
        self.p = declare(self, critical_distance=0.30, warn_distance=0.45, corridor_half_width=0.4,
                         lidar_lookahead=2.0, safety_margin=0.6, block_tolerance=0.1, occupied_threshold=51, rate=5.0, max_slam_drift=0.3,
                         scan_timeout=1.0, odom_timeout=1.0, tf_timeout=0.5, map_timeout=10.0, status_timeout=2.0)
        self.pose = PoseSource(self, self.p.tf_timeout)
        self.seen = {}  # тема -> час останнього повідомлення
        self.scan, self.costs, self.path, self.odom = None, None, [], None
        sensor = qos_profile_sensor_data
        self.create_subscription(LaserScan, "/scan", lambda m: self.got("scan", m), sensor)
        self.create_subscription(Odometry, "/odometry", lambda m: self.got("odom", m), sensor)
        self.create_subscription(Status, "/ap/v1/status", lambda m: self.got("status", m), sensor)
        self.create_subscription(OccupancyGrid, "/map", lambda m: self.got("map", m), 1)
        self.create_subscription(Path, "/mission/active_path", lambda m: setattr(self, "path", path_points(m)), 10)
        self.status_pub = self.create_publisher(String, "/safety/status", 10)
        self.blocked_pub = self.create_publisher(String, "/path_monitor/blocked", 10)
        self.create_timer(1.0 / self.p.rate, self.check)

    def got(self, name, msg):
        self.seen[name] = now_s(self)
        if name == "scan":
            self.scan = msg
        elif name == "odom":
            self.odom = (msg.pose.pose.position.x, msg.pose.pose.position.y)
        elif name == "map":  # перешкоди, розширені на відступ, рахуємо раз на оновлення карти
            # Гістерезис: планувальник тримає повний відступ, а шлях скасовуємо, лише якщо перешкода
            # зайшла в зону відступу глибше block_tolerance (інакше зсув стіни на клітину — вічні перебудови).
            margin = self.p.safety_margin - self.p.block_tolerance
            self.costs = build_cost_grid(grid_from_msg(msg), margin, self.p.occupied_threshold)

    def check(self):
        now, pose = now_s(self), self.pose.get()
        limits = {"scan": self.p.scan_timeout, "odom": self.p.odom_timeout,
                  "map": self.p.map_timeout, "status": self.p.status_timeout}
        stale = [k for k, limit in limits.items() if now - self.seen.get(k, -1e9) > limit]
        if pose is None:
            stale.append("tf")
        s = self.scan
        valid = [r for r in s.ranges if s.range_min < r < s.range_max] if s else []
        nearest = min(valid, default=float("inf"))
        drift = slam_drift(self.pose.map_from_odom(), self.odom)
        if stale:
            status = "CRITICAL: немає даних " + ", ".join(stale)
        elif drift > self.p.max_slam_drift:
            status = f"CRITICAL: розбіжність SLAM і /odometry {drift:.2f} м"
        elif nearest < self.p.critical_distance:
            status = f"CRITICAL: перешкода на {nearest:.2f} м"
        elif nearest < self.p.warn_distance:
            status = f"WARN: перешкода на {nearest:.2f} м"
        else:
            status = "OK"
        self.status_pub.publish(String(data=status))
        if pose is not None and len(self.path) >= 2 and not stale:
            self.check_path(pose)

    def check_path(self, pose):
        xy = pose[:2]
        # Решта шляху: від найближчого до дрона сегмента.
        segs = list(zip(self.path, self.path[1:]))
        i = min(range(len(segs)), key=lambda k: point_segment_distance(xy, *segs[k]))
        rest = self.path[i + 1:]
        if path_blocked(self.costs, [xy] + rest):
            reason = "карта: шлях перетинає перешкоду або зону відступу"
        else:
            s = self.scan
            pts = scan_points(xy, pose[2], s.ranges, s.angle_min, s.angle_increment, s.range_min, s.range_max)
            d = obstacle_ahead(xy, rest, pts, self.p.corridor_half_width, self.p.lidar_lookahead)
            reason = None if d is None else f"LiDAR: перешкода на шляху за {d:.2f} м"
        if reason:
            self.blocked_pub.publish(String(data=reason))


def main():
    run(Monitor)
