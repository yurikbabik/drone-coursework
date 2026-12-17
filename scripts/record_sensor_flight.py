#!/usr/bin/env python3
"""Політ для запису сенсорів (без SLAM і вузлів місії): маршрут R04_v32 за еталонною /odometry.

Шлях між точками — A* з відступом 0,6 м на растрі стін із maze.sdf (світ відомий заздалегідь).
Потрібен для офлайн-налаштування Cartographer на rosbag (scripts/slam_replay.sh).

    scripts/run_sim_mapping.sh --background fast:=true slam:=false
    ros2 bag record -o log/bags/sensors /scan /odometry /imu /tf /tf_static /clock &
    python3 scripts/record_sensor_flight.py
"""
import os
import sys
import time

import rclpy
from ardupilot_msgs.msg import Status
from ardupilot_msgs.srv import ArmMotors, ModeSwitch, Takeoff
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from cw32_core.follower import FollowerConfig, PathTracker
from cw32_core.geometry import distance, offsets_to_targets
from cw32_core.obstacles import load_walls, rasterize
from cw32_core.pipeline import PlanningConfig, plan_path
from cw32_core.planners import AStarPlanner
from cw32_core.route import load_route

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SDF = os.path.join(os.environ.get("ARDU_WS", os.path.expanduser("~/ardu_ws")),
                   "install/ardupilot_gz_gazebo/share/ardupilot_gz_gazebo/worlds/maze.sdf")


class Recorder(Node):
    def __init__(self):
        super().__init__("sensor_flight", parameter_overrides=[rclpy.parameter.Parameter("use_sim_time", value=True)])
        self.odom = self.status = None
        self.create_subscription(Odometry, "/odometry", lambda m: setattr(self, "odom", m), qos_profile_sensor_data)
        self.create_subscription(Status, "/ap/v1/status", lambda m: setattr(self, "status", m), qos_profile_sensor_data)
        self.cmd = self.create_publisher(TwistStamped, "/ap/v1/cmd_vel", 10)

    def xy(self):
        p = self.odom.pose.pose.position
        return p.x, p.y

    def wait(self, cond, timeout, what):
        t0 = time.time()
        while not cond():
            rclpy.spin_once(self, timeout_sec=0.05)
            if time.time() - t0 > timeout:
                sys.exit(f"тайм-аут: {what}")

    def call(self, srv_type, name, **fields):
        cli = self.create_client(srv_type, name)
        cli.wait_for_service(timeout_sec=30)
        req = srv_type.Request()
        for k, v in fields.items():
            setattr(req, k, v)
        fut = cli.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=10)
        return fut.result()

    def send(self, vx, vy):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "map"  # ENU світу Gazebo: ArduPilot сам переводить у NED
        msg.twist.linear.x, msg.twist.linear.y = float(vx), float(vy)
        self.cmd.publish(msg)


def main():
    rclpy.init()
    node = Recorder()
    node.wait(lambda: node.odom is not None and node.status is not None, 120, "дані")
    start = node.xy()
    z0 = node.odom.pose.pose.position.z
    targets = offsets_to_targets(start, load_route(os.path.join(ROOT, "config/routes/R04_v32.yaml")))
    world, cfg = rasterize(load_walls(SDF), resolution=0.05), PlanningConfig()
    stops = [start] + targets
    paths = [plan_path(AStarPlanner(), world, a, b, cfg) for a, b in zip(stops, stops[1:])]
    assert all(p.success for p in paths), "немає шляху в моделі світу"
    print("довжини ділянок:", [round(p.stats["planned_length_m"], 2) for p in paths])

    t0 = time.time()
    while not node.status.armed:  # GUIDED + arm з повторами, поки ArduPilot не готовий
        node.call(ModeSwitch, "/ap/v1/mode_switch", mode=4)
        node.call(ArmMotors, "/ap/v1/arm_motors", arm=True)
        for _ in range(20):  # 1 с, оновлюючи статус
            rclpy.spin_once(node, timeout_sec=0.05)
        if time.time() - t0 > 300:
            sys.exit("не вдалося армувати")
    node.call(Takeoff, "/ap/v1/experimental/takeoff", alt=1.5)
    node.wait(lambda: node.odom.pose.pose.position.z - z0 > 1.4, 300, "висота")
    for i, plan in enumerate(paths):
        tracker = PathTracker(plan.points, FollowerConfig())
        while distance(node.xy(), targets[i]) > 0.1:
            vx, vy, _ = tracker.update(node.xy())
            node.send(vx, vy)
            end = node.get_clock().now().nanoseconds + 50_000_000  # 20 Гц у часі симуляції
            node.wait(lambda: node.get_clock().now().nanoseconds >= end, 30, "годинник")
        node.send(0, 0)
        print(f"P{i + 1} досягнуто, похибка {distance(node.xy(), targets[i]):.3f} м")
        hold = node.get_clock().now().nanoseconds + 1_000_000_000
        node.wait(lambda: node.get_clock().now().nanoseconds >= hold, 60, "утримання")
    node.call(ModeSwitch, "/ap/v1/mode_switch", mode=9)
    node.wait(lambda: not node.status.armed, 300, "посадка")
    print("посадка виконана")
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
