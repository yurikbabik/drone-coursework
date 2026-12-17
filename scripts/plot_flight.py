#!/usr/bin/env python3
"""Карта польоту: стіни світу, заплановані шляхи (з rosbag), фактична траєкторія, точки.

    source scripts/env.sh
    python3 scripts/plot_flight.py log/runs/T2_try5 log/bags/T2_try5 docs/figures/T2_route_flight.png

Шляхи беруться з теми /mission/active_path у rosbag (запис: ros2 bag record /mission/active_path ...).
Виконаний шлях до точки — останній опублікований перед її досягненням; решта — відкинуті при перебудові.
"""
import csv
import json
import os
import sqlite3
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import Circle, Polygon  # noqa: E402

from cw32_core.obstacles import load_walls  # noqa: E402

PLANNED, ACTUAL, DISCARDED = "#257de0", "#f47230", "#b5b5b5"
TEXT, TEXT2, WALL = "#191919", "#666666", "#8a8a8a"
OBST = "#6b4fa0"  # додані перешкоди


def read_paths(bag_dir):
    """[(час, [(x, y), ...]), ...] з /mission/active_path; порожні шляхи (стоп) пропускаються."""
    from nav_msgs.msg import Path as PathMsg
    from rclpy.serialization import deserialize_message
    db = sqlite3.connect(str(next(Path(bag_dir).glob("*.db3"))))
    topic = {n: i for i, n in db.execute("select id, name from topics")}["/mission/active_path"]
    out = []
    for (data,) in db.execute("select data from messages where topic_id=? order by timestamp", (topic,)):
        m = deserialize_message(data, PathMsg)
        if m.poses:
            out.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9,
                        [(p.pose.position.x, p.pose.position.y) for p in m.poses]))
    return out


def wall_corners(w):
    import math
    c, s = math.cos(w.yaw), math.sin(w.yaw)
    return [(w.cx + dx * c - dy * s, w.cy + dx * s + dy * c)
            for dx, dy in ((-w.half_x, -w.half_y), (w.half_x, -w.half_y), (w.half_x, w.half_y), (-w.half_x, w.half_y))]


def main(run_dir, bag_dir, out_png):
    run = Path(run_dir)
    summary = json.load(open(run / "summary.json", encoding="utf-8"))
    events = [json.loads(r["data"]) for r in csv.DictReader(open(run / "events.csv", encoding="utf-8"))]
    traj = [{k: float(v) for k, v in r.items()} for r in csv.DictReader(open(run / "trajectory.csv"))]
    route = next(e for e in events if e["type"] == "route")
    reached = [e["t"] for e in events if e["type"] == "state" and e["state"] == "WAYPOINT_REACHED"]
    t_air = next(e["t"] for e in events if e["type"] == "state" and e["state"] == "TAKEOFF")
    paths = read_paths(bag_dir)
    executed = [[p for t, p in paths if t <= tr][-1] for tr in reached]
    sdf = os.path.join(os.environ.get("ARDU_WS", os.path.expanduser("~/ardu_ws")),
                       "install/ardupilot_gz_gazebo/share/ardupilot_gz_gazebo/worlds/maze.sdf")
    walls = load_walls(sdf)

    fig, ax = plt.subplots(figsize=(9, 8.2), dpi=150)
    for w in walls:
        ax.add_patch(Polygon(wall_corners(w), closed=True, facecolor=WALL, edgecolor="none"))
    # Додані перешкоди — з журналу (подія "obstacle", лише створені).
    for e in (e for e in events if e["type"] == "obstacle" and e["spawned"]):
        h = e["size"] / 2
        ax.add_patch(Polygon([(e["x"] - h, e["y"] - h), (e["x"] + h, e["y"] - h), (e["x"] + h, e["y"] + h),
                              (e["x"] - h, e["y"] + h)], facecolor=OBST, edgecolor="none", zorder=3))
        ax.annotate("статична" if e["kind"] == "static" else "динамічна", (e["x"], e["y"] + h),
                    textcoords="offset points", xytext=(0, 4), ha="center", fontsize=8, color="#333333")
    for t, p in paths:
        if not any(p is e for e in executed):
            ax.plot(*zip(*p), color=DISCARDED, lw=1, ls=(0, (4, 3)), zorder=2)
    for i, p in enumerate(executed):
        ax.plot(*zip(*p), color=PLANNED, lw=2, zorder=3)
    fly = [r for r in traj if r["t"] >= t_air]
    ax.plot([r["x"] for r in fly], [r["y"] for r in fly], color=ACTUAL, lw=2, zorder=4)
    start = route["start"]
    ax.plot(*start, marker="s", ms=9, color=TEXT, mec="white", mew=2, zorder=6)
    ax.annotate("Старт", start, xytext=(8, -14), textcoords="offset points", color=TEXT, fontsize=9)
    errors = summary["waypoint_errors_m"]
    # Похибка e — з журналу: ціль і /odometry в момент досягнення (кадр odom).
    offsets = [(10, 8), (-30, 10), (8, 10), (8, 10), (8, -16)]
    for i, (x, y) in enumerate(route["targets"]):
        ax.add_patch(Circle((x, y), 0.20, facecolor="none", edgecolor=TEXT, lw=1, zorder=5))
        ax.plot(x, y, marker="o", ms=8, color="white", mec=TEXT, mew=2, zorder=6)
        label = f"P{i + 1}  e = {errors[str(i)]:.3f} м" if str(i) in errors else f"P{i + 1}"
        ax.annotate(label, (x, y), xytext=offsets[i % len(offsets)],
                    textcoords="offset points", color=TEXT, fontsize=9, zorder=7,
                    bbox=dict(boxstyle="round,pad=0.2", fc="white", ec="none", alpha=0.85))
    ax.plot([], [], color=PLANNED, lw=2, label="Запланований шлях (виконаний)")
    ax.plot([], [], color=DISCARDED, lw=1, ls=(0, (4, 3)), label="Шляхи, замінені при перебудові")
    ax.plot([], [], color=ACTUAL, lw=2, label="Фактична траєкторія (/odometry)")
    ax.plot([], [], marker="o", ms=8, color="white", mec=TEXT, mew=2, ls="none", label="Контрольна точка, допуск 0,20 м")
    ax.add_patch(Polygon([(0, 0)], facecolor=WALL, label="Стіни світу maze"))
    if any(e["type"] == "obstacle" and e["spawned"] for e in events):
        ax.add_patch(Polygon([(0, 0)], facecolor=OBST, label="Додана перешкода 0,5 м"))
    ax.legend(loc="upper right", fontsize=8, frameon=True, framealpha=0.95, edgecolor="#dddddd")
    ax.set_aspect("equal")
    ax.set_xlabel("x, м", color=TEXT2)
    ax.set_ylabel("y, м", color=TEXT2)
    ax.tick_params(colors=TEXT2, labelsize=8)
    for s in ax.spines.values():
        s.set_color("#cccccc")
    ax.grid(color="#eeeeee", lw=0.6)
    ax.set_axisbelow(True)
    xs = [r["x"] for r in fly] + [t[0] for t in route["targets"]]
    ys = [r["y"] for r in fly] + [t[1] for t in route["targets"]]
    ax.set_xlim(min(xs) - 1.5, max(xs) + 1.5)
    ax.set_ylim(min(ys) - 1.5, max(ys) + 1.5)
    s = summary
    ax.set_title(f"{run.name}: {s['result']}, час місії {s['mission_time_s']:.1f} с, "
                 f"перебудов {s['replans']}, мін. LiDAR {s['min_distance_m']:.2f} м\n"
                 f"Шляхи — у кадрі map; траєкторія й похибка e — за еталоном /odometry. "
                 f"Макс. розбіжність SLAM: {s.get('max_slam_drift_m', float('nan')):.3f} м",
                 fontsize=9, color=TEXT, loc="left")
    fig.tight_layout()
    fig.savefig(out_png)
    print(f"збережено: {out_png}")


if __name__ == "__main__":
    if len(sys.argv) != 4:
        sys.exit(__doc__)
    main(*sys.argv[1:])
