"""Спільне для вузлів: параметри, положення з TF, карта, події, запуск і завершення."""
import json
from types import SimpleNamespace

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav_msgs.msg import Path
from rclpy.executors import ExternalShutdownException
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

from cw32_core.geometry import yaw_from_quaternion
from cw32_core.grid import GridMap


def declare(node, **defaults) -> SimpleNamespace:
    """Оголошує ROS 2 параметри зі значеннями за замовчуванням і повертає їх (NFR-2)."""
    return SimpleNamespace(**{k: node.declare_parameter(k, v).value for k, v in defaults.items()})


def now_s(node) -> float:
    """Поточний час у секундах (час симуляції, якщо use_sim_time)."""
    return node.get_clock().now().nanoseconds * 1e-9


class PoseSource:
    """Положення дрона в кадрі map: TF map->odom (Cartographer) + odom->base_link."""

    def __init__(self, node, max_age: float = 0.5):
        self.node, self.max_age = node, max_age
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, node)

    def get(self):
        """(x, y, yaw) або None, якщо TF немає чи вона застаріла."""
        try:
            t = self.buffer.lookup_transform("map", "base_link", Time())
        except TransformException:
            return None
        if now_s(self.node) - Time.from_msg(t.header.stamp).nanoseconds * 1e-9 > self.max_age:
            return None
        q = t.transform.rotation
        return t.transform.translation.x, t.transform.translation.y, yaw_from_quaternion(q.x, q.y, q.z, q.w)


def grid_from_msg(msg) -> GridMap:
    """nav_msgs/OccupancyGrid -> GridMap (карта Cartographer без повороту)."""
    info = msg.info
    data = np.array(msg.data, dtype=np.int16).reshape(info.height, info.width)
    return GridMap(info.resolution, info.origin.position.x, info.origin.position.y, data)


def path_points(msg: Path) -> list:
    """nav_msgs/Path -> [(x, y), ...]."""
    return [(ps.pose.position.x, ps.pose.position.y) for ps in msg.poses]


def make_path(node, points) -> Path:
    """[(x, y), ...] -> nav_msgs/Path у кадрі map."""
    msg = Path()
    msg.header.frame_id = "map"
    msg.header.stamp = node.get_clock().now().to_msg()
    for x, y in points:
        ps = PoseStamped(header=msg.header)
        ps.pose.position.x, ps.pose.position.y = float(x), float(y)
        msg.poses.append(ps)
    return msg


def make_twist(node, frame: str, vx=0.0, vy=0.0, vz=0.0) -> TwistStamped:
    msg = TwistStamped()
    msg.header.stamp = node.get_clock().now().to_msg()
    msg.header.frame_id = frame
    msg.twist.linear.x, msg.twist.linear.y, msg.twist.linear.z = float(vx), float(vy), float(vz)
    return msg


def publish_event(pub, node, kind: str, **data):
    """Подія місії як JSON-рядок у /mission/events (її пише журнал)."""
    pub.publish(String(data=json.dumps({"t": round(now_s(node), 3), "type": kind, **data}, ensure_ascii=False)))


def run(node_class):
    """Запуск вузла і коректне завершення ROS 2 за Ctrl+C або сигналом launch."""
    rclpy.init()
    node = node_class()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if hasattr(node, "on_shutdown"):
            node.on_shutdown()
        node.destroy_node()
        rclpy.try_shutdown()
