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

from cw32_core.geometry import compose, distance, transform_point, yaw_from_quaternion
from cw32_core.grid import GridMap


def declare(node, **defaults) -> SimpleNamespace:
    """Оголошує ROS 2 параметри зі значеннями за замовчуванням і повертає їх (NFR-2)."""
    return SimpleNamespace(**{k: node.declare_parameter(k, v).value for k, v in defaults.items()})


def now_s(node) -> float:
    """Поточний час у секундах (час симуляції, якщо use_sim_time)."""
    return node.get_clock().now().nanoseconds * 1e-9


class PoseSource:
    """Положення дрона в кадрі map = найсвіжіша map->odom (Cartographer, раз на скан)
    + найсвіжіша odom->base_link (Gazebo, 50 Гц). Так положення не старіє на час скану."""

    def __init__(self, node, max_age: float = 0.5, map_max_age: float = 1.0):
        self.node, self.max_age, self.map_max_age = node, max_age, map_max_age
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, node)

    def lookup(self, parent, child, max_age):
        """(x, y, yaw) дочірнього кадру в батьківському або None (немає чи застаріла)."""
        try:
            t = self.buffer.lookup_transform(parent, child, Time())
        except TransformException:
            return None
        if now_s(self.node) - Time.from_msg(t.header.stamp).nanoseconds * 1e-9 > max_age:
            return None
        q = t.transform.rotation
        return t.transform.translation.x, t.transform.translation.y, yaw_from_quaternion(q.x, q.y, q.z, q.w)

    def map_from_odom(self):
        return self.lookup("map", "odom", self.map_max_age)

    def get(self):
        """(x, y, yaw) у кадрі map або None."""
        mo, ob = self.map_from_odom(), self.lookup("odom", "base_link", self.max_age)
        return None if mo is None or ob is None else compose(mo, ob)


def slam_drift(map_odom, odom_xy) -> float:
    """Розбіжність SLAM і еталона: map і odom починаються в точці старту, тож в ідеалі збігаються."""
    if map_odom is None or odom_xy is None:
        return 0.0  # відсутність даних перевіряється окремо
    return distance(transform_point(map_odom, odom_xy), odom_xy)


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


def publish_event(pub, node, event_type: str, **data):
    """Подія місії як JSON-рядок у /mission/events (її пише журнал)."""
    msg = {"t": round(now_s(node), 3), "type": event_type, **data}
    pub.publish(String(data=json.dumps(msg, ensure_ascii=False)))


def run(node_class):
    """Запуск вузла і коректне завершення ROS 2 за Ctrl+C або сигналом launch."""
    rclpy.init()
    node = node_class()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():
            raise  # справжня помилка вузла
        # Контекст уже закрив сигнал launch (у Humble spin тоді кидає RCLError) — штатне завершення.
    finally:
        if hasattr(node, "on_shutdown"):
            node.on_shutdown()
        node.destroy_node()
        rclpy.try_shutdown()
