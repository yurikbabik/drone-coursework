#!/usr/bin/env python3
"""Найбільша командна швидкість у rosbag з темою /uav/cmd_vel (geometry_msgs/TwistStamped).

Перевірка розділу 8.3 методички: межа 0,8 м/с стосується командної швидкості.
Скрипт перевірки, у код системи не входить. Потрібне середовище ROS: source scripts/env.sh

    scripts/cmd_vel_stats.py log/bags/<каталог_bag> [--limit 0.8] [--events]
"""
import argparse
import json
import math

import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message


def read(bag, topics):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=bag, storage_id="sqlite3"),
                rosbag2_py.ConverterOptions("cdr", "cdr"))
    types = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types()}
    while reader.has_next():
        topic, data, stamp = reader.read_next()
        if topic in topics:
            yield topic, deserialize_message(data, types[topic]), stamp


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("bag")
    ap.add_argument("--limit", type=float, default=0.8)
    a = ap.parse_args()
    n = above = 0
    best = (0.0, None, None)
    best_3d = 0.0
    max_vz = 0.0
    t0 = None
    for _, msg, _ in read(a.bag, {"/uav/cmd_vel"}):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        t0 = t if t0 is None else t0
        v = msg.twist.linear
        h = math.hypot(v.x, v.y)
        n += 1
        above += h > a.limit + 1e-9
        best_3d = max(best_3d, math.sqrt(v.x * v.x + v.y * v.y + v.z * v.z))
        max_vz = max(max_vz, abs(v.z))
        if h > best[0]:
            best = (h, t, (v.x, v.y))
    print(json.dumps({
        "messages": n, "frame": "map",
        "max_horizontal_cmd_m_s": round(best[0], 6), "at_stamp_s": best[1],
        "vx_vy": [round(c, 6) for c in best[2]] if best[2] else None,
        "max_3d_cmd_m_s": round(best_3d, 6), "max_abs_vz_m_s": round(max_vz, 6),
        "above_limit": above, "limit_m_s": a.limit, "first_stamp_s": t0,
    }, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
