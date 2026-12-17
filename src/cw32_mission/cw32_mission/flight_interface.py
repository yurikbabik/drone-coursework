"""Команди швидкості до ArduPilot: кадр map -> base_link і сторожовий таймер."""
from geometry_msgs.msg import TwistStamped
from rclpy.node import Node

from cw32_core.geometry import world_to_body
from cw32_mission.common import PoseSource, declare, make_twist, now_s, run


class FlightInterface(Node):
    def __init__(self):
        super().__init__("flight_interface")
        self.p = declare(self, cmd_timeout=0.5, rate=20.0, tf_timeout=0.5)
        self.pose = PoseSource(self, self.p.tf_timeout)
        self.out = self.create_publisher(TwistStamped, "/ap/v1/cmd_vel", 10)
        self.create_subscription(TwistStamped, "/uav/cmd_vel", self.on_cmd, 10)
        self.last_cmd = now_s(self)
        self.stopped = True  # до першої команди нічого не шлемо (не заважаємо зльоту)
        self.create_timer(1.0 / self.p.rate, self.watchdog)

    def send(self, vx=0.0, vy=0.0, vz=0.0):
        self.out.publish(make_twist(self, "base_link", vx, vy, vz))  # швидкості відносно корпусу

    def on_cmd(self, msg: TwistStamped):
        self.last_cmd, self.stopped = now_s(self), False
        pose = self.pose.get()
        if pose is None:  # без TF не знаємо курсу — краще зупинитися
            self.get_logger().warn("немає TF map->base_link, зупинка", throttle_duration_sec=2.0)
            return self.send()
        vx, vy = world_to_body(msg.twist.linear.x, msg.twist.linear.y, pose[2])
        # ArduPilot 4.8 (AP_DDS_ExternalControl.cpp) для base_link не міняє знак y при переході
        # FLU -> FRD, тобто вісь y трактує як «вправо». Компенсуємо: -vy.
        self.send(vx, -vy, msg.twist.linear.z)

    def watchdog(self):
        """Команди перестали надходити — один раз шлемо нульову швидкість."""
        if not self.stopped and now_s(self) - self.last_cmd > self.p.cmd_timeout:
            self.send()
            self.stopped = True


def main():
    run(FlightInterface)
