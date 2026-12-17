"""Журнал експерименту (FR-13): log/runs/<id>/events.csv, trajectory.csv, summary.json.

summary.json містить усі показники розд. 9 і табл. 7 (обчислює MissionMetrics).
"""
import csv
import json
import os
import time

from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

from cw32_core.metrics import MissionMetrics
from cw32_core.mission_fsm import AIRBORNE, S
from cw32_mission.common import PoseSource, declare, now_s, run, slam_drift


class MissionLogger(Node):
    def __init__(self):
        super().__init__("mission_logger")
        self.p = declare(self, log_dir="log/runs", run_id="", scenario="T2",
                         study_parameter="waypoint_tolerance", study_value="0.20", trajectory_period=0.2)
        run_id = self.p.run_id or time.strftime("%Y%m%d_%H%M%S") + f"_{self.p.scenario}"
        self.dir = os.path.join(self.p.log_dir, run_id)
        os.makedirs(self.dir, exist_ok=True)
        self.metrics = MissionMetrics(self.p.study_parameter, self.p.study_value)
        self.obstacles = []
        self.airborne = False
        self.pose = PoseSource(self)
        self.last_row = -1e9
        self.files = [open(os.path.join(self.dir, n), "w", newline="", encoding="utf-8")
                      for n in ("events.csv", "trajectory.csv")]
        self.events_csv, self.traj_csv = (csv.writer(f) for f in self.files)
        self.events_csv.writerow(["t", "type", "data"])
        self.traj_csv.writerow(["t", "x", "y", "z", "speed", "slam_drift"])
        self.create_subscription(String, "/mission/events", self.on_event, 50)
        self.create_subscription(Odometry, "/odometry", self.on_odom, qos_profile_sensor_data)
        self.create_subscription(LaserScan, "/scan", self.on_scan, qos_profile_sensor_data)
        self.get_logger().info(f"журнал: {self.dir}")

    def on_event(self, msg):
        e = json.loads(msg.data)
        self.events_csv.writerow([e["t"], e["type"], msg.data])
        self.files[0].flush()
        if e["type"] == "state":
            self.airborne = S(e["state"]) in AIRBORNE
            self.metrics.on_state(e["t"], e["state"])
            if self.metrics.t_end is not None:
                self.write_summary()
        elif e["type"] == "plan" and e["success"]:
            self.metrics.on_plan(e["waypoint"], {k: v for k, v in e.items() if k not in ("t", "type")})
        elif e["type"] == "waypoint":
            self.metrics.on_waypoint(e["index"], e["target"], e["actual"])
        elif e["type"] == "obstacle":
            self.obstacles.append(e)  # seed і координати перешкоди

    def on_odom(self, msg):
        p, v = msg.pose.pose.position, msg.twist.twist.linear
        self.metrics.on_odometry((p.x, p.y), self.airborne)
        drift = slam_drift(self.pose.map_from_odom(), (p.x, p.y))
        if self.airborne:
            self.metrics.on_drift(drift)
        t = now_s(self)
        if t - self.last_row >= self.p.trajectory_period:
            self.last_row = t
            self.traj_csv.writerow([round(t, 3), round(p.x, 3), round(p.y, 3), round(p.z, 3),
                                    round((v.x ** 2 + v.y ** 2) ** 0.5, 3), round(drift, 3)])

    def on_scan(self, msg):
        if self.airborne:  # «найменше коректне значення LiDAR під час польоту»
            self.metrics.on_scan(msg.ranges, msg.range_min, msg.range_max)

    def write_summary(self):
        summary = {"scenario": self.p.scenario, **self.metrics.summary(), "obstacles": self.obstacles}
        with open(os.path.join(self.dir, "summary.json"), "w", encoding="utf-8") as f:
            json.dump(summary, f, ensure_ascii=False, indent=2)
        self.get_logger().info(f"підсумок записано: {summary['result']}")

    def on_shutdown(self):
        self.write_summary()  # навіть якщо місію перервано
        for f in self.files:
            f.close()


def main():
    run(MissionLogger)
