"""Рух активним шляхом (FR-7): швидкість залежно від відстані, утримання висоти."""
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from cw32_core.follower import FollowerConfig, PathTracker
from cw32_mission.common import PoseSource, declare, make_twist, path_points, run


class PathFollower(Node):
    def __init__(self):
        super().__init__("path_follower")
        self.p = declare(self, max_speed=0.8, min_speed=0.1, k_p=0.8, switch_radius=0.3, corner_speed=0.4,
                         rate=20.0, flight_altitude=1.5, altitude_kp=0.8, max_climb=0.5, tf_timeout=0.5)
        self.cfg = FollowerConfig(self.p.max_speed, self.p.min_speed, self.p.k_p, self.p.switch_radius,
                                  self.p.corner_speed)
        self.pose = PoseSource(self, self.p.tf_timeout)
        self.tracker = None
        self.z = None
        self.cmd = self.create_publisher(TwistStamped, "/uav/cmd_vel", 10)
        self.create_subscription(Path, "/mission/active_path", self.on_path, 10)
        self.create_subscription(Odometry, "/odometry", self.on_odom, qos_profile_sensor_data)
        self.create_timer(1.0 / self.p.rate, self.step)

    def on_odom(self, msg):
        self.z = msg.pose.pose.position.z  # висота над землею (Gazebo)

    def on_path(self, msg: Path):
        points = path_points(msg)
        if len(points) < 2:  # порожній шлях = команда зупинитися (розд. 8.3, 8.4)
            self.tracker = None
            self.publish(0.0, 0.0, 0.0)
        else:
            self.tracker = PathTracker(points, self.cfg)

    def step(self):
        if self.tracker is None:
            return
        pose = self.pose.get()
        if pose is None or self.z is None:
            self.get_logger().warn("немає положення дрона, зупинка", throttle_duration_sec=2.0)
            return self.publish(0.0, 0.0, 0.0)
        vx, vy, _ = self.tracker.update(pose[:2])
        vz = max(-self.p.max_climb, min(self.p.max_climb, self.p.altitude_kp * (self.p.flight_altitude - self.z)))
        self.publish(vx, vy, vz)

    def publish(self, vx, vy, vz):
        self.cmd.publish(make_twist(self, "map", vx, vy, vz))


def main():
    run(PathFollower)
