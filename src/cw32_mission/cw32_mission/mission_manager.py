"""Керування місією за автоматом станів (FR-1…FR-4, FR-8, FR-11, FR-12, розд. 8.4-8.5).

Кожні 0,1 с: обробник поточного стану перевіряє умови й повертає подію,
автомат MissionFSM вирішує, куди перейти. mode="hover" — тестовий політ без маршруту.
Цілі задано відносно старту, тому вони живуть у кадрі odom (еталон /odometry); у кадр map
(карта, планування) їх переводимо поточною TF map->odom. Досягнення й похибку рахуємо за /odometry.
"""
import math

from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String

from cw32_core.geometry import distance, is_waypoint_reached, offsets_to_targets, transform_point
from cw32_core.mission_fsm import AIRBORNE, MissionFSM, S
from cw32_core.route import load_route
from cw32_interfaces.srv import PlanPath
from cw32_mission.ardupilot import GUIDED, LAND, ArduPilotClient
from cw32_mission.common import PoseSource, declare, make_path, now_s, publish_event, run

STOP_STATES = (S.PLANNING, S.WAYPOINT_REACHED, S.HOLD_BLOCKED, S.LANDING, S.EMERGENCY_LANDING)


class MissionManager(Node):
    def __init__(self):
        super().__init__("mission_manager")
        self.p = declare(self, mode="mission", route_file="", flight_altitude=1.5, waypoint_tolerance=0.2,
                         waypoint_hold_time=1.0, hover_time=10.0, readiness_timeout=120.0, arm_timeout=30.0,
                         takeoff_timeout=60.0, segment_timeout=180.0, mission_timeout=900.0,
                         replan_timeout=15.0, max_replans_per_segment=15, hold_min_time=1.5,
                         stop_speed=0.1, tf_timeout=0.5)
        if self.p.mode not in ("mission", "hover"):
            raise ValueError("mode має бути mission або hover")
        self.offsets = load_route(self.p.route_file) if self.p.mode == "mission" else []
        self.fsm = MissionFSM()
        self.pose = PoseSource(self, self.p.tf_timeout)
        self.events = self.create_publisher(String, "/mission/events", 50)
        self.ap = ArduPilotClient(self, self.on_service_failed)
        self.plan_client = self.create_client(PlanPath, "/planning/plan_path")
        self.path_pub = self.create_publisher(Path, "/mission/active_path", 10)
        self.create_subscription(Odometry, "/odometry", self.on_odom, qos_profile_sensor_data)
        self.create_subscription(String, "/safety/status", self.on_safety, 10)
        self.create_subscription(String, "/path_monitor/blocked", self.on_blocked, 10)
        self.targets, self.index, self.replans = None, 0, 0
        self.z = self.z_ground = self.speed = 0.0
        self.odom_xy, self.path_end = None, None
        self.safety, self.blocked, self.was_armed = "", None, False
        self.plan_future, self.last_plan = None, -1e9
        self.t_state = self.t_segment = now_s(self)
        self.t_takeoff = None
        self.create_timer(0.1, self.tick)

    # --- вхідні дані ---
    def on_odom(self, msg):
        self.z = msg.pose.pose.position.z
        self.odom_xy = (msg.pose.pose.position.x, msg.pose.pose.position.y)
        self.speed = math.hypot(msg.twist.twist.linear.x, msg.twist.twist.linear.y)

    def on_safety(self, msg):
        if msg.data.startswith("CRITICAL") and not self.safety.startswith("CRITICAL"):
            self.get_logger().error(msg.data)
        self.safety = msg.data

    def on_service_failed(self, name):
        if name == "prearm":  # ArduPilot ще не готовий (EKF) — це очікування, а не відмова
            self.get_logger().info("prearm: ще не готовий", throttle_duration_sec=5.0)
        else:
            self.get_logger().warn(f"відмова сервісу {name}")
            self.event("service_failed", service=name)

    def on_blocked(self, msg):
        if self.fsm.state == S.FOLLOWING:
            self.blocked = msg.data

    # --- допоміжне ---
    def event(self, kind, **data):
        publish_event(self.events, self, kind, **data)

    def elapsed(self, now):
        return now - self.t_state

    # --- головний цикл ---
    def tick(self):
        now, pose = now_s(self), self.pose.get()
        self.ap.poll()
        status = self.ap.status
        self.was_armed |= bool(status and status.armed)
        event = None
        state = self.fsm.state
        if state in AIRBORNE and self.safety.startswith("CRITICAL"):
            event = "critical"  # втрата даних або перешкода ближче критичної відстані
        elif state in AIRBORNE and self.t_takeoff and now - self.t_takeoff > self.p.mission_timeout:
            event = "critical"
            self.get_logger().error("перевищено час місії")
        elif self.was_armed and status and not status.armed and state not in (S.LANDING, S.EMERGENCY_LANDING):
            event = "disarmed"  # неочікуване роззброєння
        else:
            event = getattr(self, "on_" + state.value.lower(), lambda *_: None)(now, pose)
        if event and self.fsm.handle(event):
            self.enter(state, event, now)

    def enter(self, old, event, now):
        new = self.fsm.state
        self.t_state = now
        self.get_logger().info(f"{old.value} --{event}--> {new.value}")
        self.event("state", state=new.value, prev=old.value, trigger=event, waypoint=self.index)
        if new in STOP_STATES:
            self.path_pub.publish(make_path(self, []))  # порожній шлях = нульова швидкість
        if new == S.ARMING:
            self.z_ground = self.z  # odom z на землі (~0,2 м): висоту рахуємо від неї
        if new == S.TAKEOFF:
            self.t_takeoff = now
        if new == S.WAYPOINT_REACHED:
            target = self.targets[self.index]  # обидві точки в кадрі odom (формула 8)
            self.event("waypoint", index=self.index, target=target, actual=self.odom_xy,
                       error=distance(self.odom_xy, target))
        if new == S.HOLD_BLOCKED:
            self.replans += 1
            self.event("blocked", reason=self.blocked, waypoint=self.index, replans=self.replans)

    # --- обробники станів: повертають подію або None ---
    def on_check_readiness(self, now, pose):
        if self.elapsed(now) > self.p.readiness_timeout:
            return "timeout"
        missing = [name for name, ok in (
            ("TF map->base_link", pose), ("/odometry", self.odom_xy), ("статус ArduPilot", self.ap.status),
            ("монітор безпеки", self.safety and not self.safety.startswith("CRITICAL")),
            ("планувальник", self.p.mode == "hover" or self.plan_client.service_is_ready())) if not ok]
        if missing:
            self.get_logger().info("очікування: " + ", ".join(missing), throttle_duration_sec=5.0)
            return None
        if self.targets is None:
            self.targets = offsets_to_targets(self.odom_xy, self.offsets)
            self.event("route", start=self.odom_xy, targets=self.targets, frame="odom", mode=self.p.mode)
        if self.ap.ok.get("prearm"):
            return "ready"
        self.ap.call("prearm")
        return None

    def on_arming(self, now, pose):
        if self.ap.status.armed:
            return "armed"
        if self.elapsed(now) > self.p.arm_timeout:
            return "timeout"
        if self.ap.status.mode != GUIDED:
            self.ap.call("mode", mode=GUIDED)
        else:
            self.ap.call("arm", arm=True)
        return None

    def on_takeoff(self, now, pose):
        if self.z - self.z_ground >= 0.9 * self.p.flight_altitude:
            return "hover_test" if self.p.mode == "hover" else "altitude_reached"
        if self.elapsed(now) > self.p.takeoff_timeout:
            return "timeout"
        if not self.ap.ok.get("takeoff"):
            self.ap.call("takeoff", alt=float(self.p.flight_altitude))
        return None

    def on_hovering(self, now, pose):
        return "done" if self.elapsed(now) >= self.p.hover_time else None

    def on_select_waypoint(self, now, pose):
        if self.index >= len(self.targets):
            return "no_more"
        self.replans, self.t_segment = 0, now
        return "next"

    def on_planning(self, now, pose):
        if self.plan_future is None:
            if self.elapsed(now) > self.p.replan_timeout:
                return "timeout"  # шлях не знайдено за відведений час
            map_odom = self.pose.map_from_odom()
            if pose and map_odom and now - self.last_plan >= 1.0 and self.plan_client.service_is_ready():
                req = PlanPath.Request()
                req.start.x, req.start.y = pose[:2]
                req.goal.x, req.goal.y = transform_point(map_odom, self.targets[self.index])
                self.plan_future, self.last_plan = self.plan_client.call_async(req), now
            return None
        if not self.plan_future.done():
            return None
        r = self.plan_future.result()
        self.plan_future = None
        stats = {k: getattr(r, k) for k in ("plan_time_ms", "expanded_cells", "planned_length_m",
                                            "raw_length_m", "straight_moves", "diagonal_moves", "turns")}
        self.event("plan", waypoint=self.index, success=r.success, reason=r.reason, **stats)
        if not r.success:
            self.get_logger().warn(f"шлях до P{self.index + 1} не знайдено: {r.reason}")
            return None
        self.blocked = None
        self.path_end = (r.path.poses[-1].pose.position.x, r.path.poses[-1].pose.position.y)
        self.path_pub.publish(r.path)
        return "path_found"

    def on_following(self, now, pose):
        if is_waypoint_reached(self.odom_xy, self.targets[self.index], self.p.waypoint_tolerance):
            return "reached"
        if pose and distance(pose[:2], self.path_end) < 0.05 and self.speed < self.p.stop_speed:
            self.blocked = "кінець шляху, але ціль не досягнута за /odometry (зсув карти)"
        if self.blocked:
            self.get_logger().warn(self.blocked)
            return "blocked"
        return "timeout" if now - self.t_segment > self.p.segment_timeout else None

    def on_waypoint_reached(self, now, pose):
        if self.elapsed(now) < self.p.waypoint_hold_time:
            return None
        self.index += 1
        return "done"

    def on_hold_blocked(self, now, pose):
        if self.replans > self.p.max_replans_per_segment:
            return "too_many_replans"
        # Чекаємо зупинки і оновлення карти, потім плануємо від поточного положення.
        stopped = self.speed < self.p.stop_speed and self.elapsed(now) >= self.p.hold_min_time
        return "stopped" if stopped else None

    def on_landing(self, now, pose):
        if not self.ap.status.armed:
            return "landed"
        if self.ap.status.mode != LAND:
            self.ap.call("mode", mode=LAND)
        return None

    on_emergency_landing = on_landing


def main():
    run(MissionManager)
