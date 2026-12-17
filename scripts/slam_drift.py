#!/usr/bin/env python3
"""Розбіжність SLAM і еталону: |xy(map->base_link) - xy(odom->base_link)| кожні 0,2 с сим. часу.

Кадр map Cartographer починається в положенні старту, odom — еталон Gazebo, тож в ідеалі вони
збігаються. Вузол завершується, коли час симуляції перестав іти (запис скінчився).
    python3 scripts/slam_drift.py out.csv
"""
import csv
import math
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener


class Drift(Node):
    def __init__(self, out):
        super().__init__("slam_drift", parameter_overrides=[Parameter("use_sim_time", value=True)])
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.rows, self.out = [], out
        self.last_sim, self.last_wall = None, time.time()
        self.create_timer(0.2, self.sample)

    def xy(self, parent, t):
        tr = self.buffer.lookup_transform(parent, "base_link", t).transform.translation
        return tr.x, tr.y, tr.z

    def sample(self):
        try:
            stamp = self.buffer.lookup_transform("map", "base_link", Time()).header.stamp
            m = self.xy("map", Time.from_msg(stamp))
            o = self.xy("odom", Time.from_msg(stamp))
        except TransformException:
            return
        t = stamp.sec + stamp.nanosec * 1e-9
        if self.rows and t <= self.rows[-1][0]:
            return
        self.rows.append((t, o[0], o[1], o[2], m[0], m[1], math.hypot(m[0] - o[0], m[1] - o[1])))


def main():
    rclpy.init()
    node = Drift(sys.argv[1])
    sim_prev, idle = None, time.time()
    while rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.1)
        now = node.get_clock().now().nanoseconds
        if now != sim_prev:
            sim_prev, idle = now, time.time()
        elif node.rows and time.time() - idle > 10:
            break  # час симуляції стоїть 10 с — запис скінчився
    with open(node.out, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t", "odom_x", "odom_y", "odom_z", "map_x", "map_y", "drift"])
        w.writerows(node.rows)
    air = [r for r in node.rows if r[3] > 0.5]
    d = [r[6] for r in air] or [0]
    print(f"зразків {len(node.rows)}, у повітрі {len(air)}: розбіжність макс {max(d):.3f} м, "
          f"сер {sum(d) / len(d):.3f} м, у кінці {node.rows[-1][6]:.3f} м")
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
