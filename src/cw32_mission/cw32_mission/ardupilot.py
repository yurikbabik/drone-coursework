"""Адаптер сервісів ArduPilot DDS (/ap/v1/...). Лише тут відомі номери режимів і типи сервісів."""
from ardupilot_msgs.msg import Status
from ardupilot_msgs.srv import ArmMotors, ModeSwitch, Takeoff
from rclpy.qos import qos_profile_sensor_data
from std_srvs.srv import Trigger

from cw32_mission.common import now_s

GUIDED, LAND = 4, 9  # номери режимів ArduCopter
# назва -> (тип, ім'я сервісу, поле відповіді з успіхом)
SERVICES = {
    "prearm": (Trigger, "/ap/v1/prearm_check", "success"),
    "mode": (ModeSwitch, "/ap/v1/mode_switch", "status"),
    "arm": (ArmMotors, "/ap/v1/arm_motors", "result"),
    "takeoff": (Takeoff, "/ap/v1/experimental/takeoff", "status"),
}


class ArduPilotClient:
    """Асинхронні виклики: одночасно не більше одного, повтор не частіше period секунд."""

    def __init__(self, node, on_failure, period: float = 1.0):
        self.node, self.on_failure, self.period = node, on_failure, period
        self.clients = {k: node.create_client(t, name) for k, (t, name, _) in SERVICES.items()}
        self.status = None   # останній ardupilot_msgs/Status
        self.status_time = None
        self.ok = {}         # останній результат кожного сервісу
        self.pending = None  # (назва, future)
        self.last_call = -1e9
        node.create_subscription(Status, "/ap/v1/status", self._on_status, qos_profile_sensor_data)

    def _on_status(self, msg):
        self.status, self.status_time = msg, now_s(self.node)

    def call(self, name: str, **fields):
        self.poll()
        client = self.clients[name]
        if self.pending or now_s(self.node) - self.last_call < self.period or not client.service_is_ready():
            return
        req = client.srv_type.Request()
        for k, v in fields.items():
            setattr(req, k, v)
        self.pending, self.last_call = (name, client.call_async(req)), now_s(self.node)

    def poll(self):
        """Забирає відповідь, якщо вона прийшла; відмову повідомляє (розд. 8.5)."""
        if not self.pending or not self.pending[1].done():
            return
        name, future = self.pending
        self.pending = None
        resp = future.result()
        self.ok[name] = bool(resp and getattr(resp, SERVICES[name][2]))
        if not self.ok[name]:
            self.on_failure(name)
