"""Автомат станів місії (docs/diagrams/mission_states.png).

Переходи задані таблицею (стан, подія) -> новий стан. Вузол mission_manager лише
повідомляє події, а дії виконує за станом. Подія, якої немає в таблиці, ігнорується.
"""
from enum import Enum


class S(str, Enum):
    CHECK_READINESS = "CHECK_READINESS"
    ARMING = "ARMING"
    TAKEOFF = "TAKEOFF"
    HOVERING = "HOVERING"            # тестовий режим: зависання без маршруту
    SELECT_WAYPOINT = "SELECT_WAYPOINT"
    PLANNING = "PLANNING"
    FOLLOWING = "FOLLOWING"
    WAYPOINT_REACHED = "WAYPOINT_REACHED"
    HOLD_BLOCKED = "HOLD_BLOCKED"
    LANDING = "LANDING"
    EMERGENCY_LANDING = "EMERGENCY_LANDING"
    COMPLETED = "COMPLETED"
    ABORTED = "ABORTED"
    FAILED_ON_GROUND = "FAILED_ON_GROUND"


TRANSITIONS = {
    (S.CHECK_READINESS, "ready"): S.ARMING,
    (S.CHECK_READINESS, "timeout"): S.FAILED_ON_GROUND,
    (S.ARMING, "armed"): S.TAKEOFF,
    (S.ARMING, "failed"): S.FAILED_ON_GROUND,
    (S.ARMING, "timeout"): S.FAILED_ON_GROUND,
    (S.TAKEOFF, "altitude_reached"): S.SELECT_WAYPOINT,
    (S.TAKEOFF, "hover_test"): S.HOVERING,
    (S.TAKEOFF, "timeout"): S.EMERGENCY_LANDING,
    (S.HOVERING, "done"): S.LANDING,
    (S.SELECT_WAYPOINT, "next"): S.PLANNING,
    (S.SELECT_WAYPOINT, "no_more"): S.LANDING,
    (S.PLANNING, "path_found"): S.FOLLOWING,
    (S.PLANNING, "timeout"): S.EMERGENCY_LANDING,      # шлях не знайдено за replan_timeout
    (S.FOLLOWING, "reached"): S.WAYPOINT_REACHED,
    (S.FOLLOWING, "blocked"): S.HOLD_BLOCKED,
    (S.FOLLOWING, "timeout"): S.EMERGENCY_LANDING,     # тайм-аут ділянки
    (S.WAYPOINT_REACHED, "done"): S.SELECT_WAYPOINT,
    (S.HOLD_BLOCKED, "stopped"): S.PLANNING,
    (S.HOLD_BLOCKED, "too_many_replans"): S.EMERGENCY_LANDING,
    (S.LANDING, "landed"): S.COMPLETED,
    (S.EMERGENCY_LANDING, "landed"): S.ABORTED,
}
AIRBORNE = {S.TAKEOFF, S.HOVERING, S.SELECT_WAYPOINT, S.PLANNING, S.FOLLOWING,
            S.WAYPOINT_REACHED, S.HOLD_BLOCKED, S.LANDING}
TERMINAL = {S.COMPLETED, S.ABORTED, S.FAILED_ON_GROUND}


class MissionFSM:
    def __init__(self):
        self.state = S.CHECK_READINESS

    def handle(self, event: str) -> bool:
        """Обробити подію; повертає True, якщо стан змінився."""
        new = TRANSITIONS.get((self.state, event))
        if self.state in AIRBORNE and event == "critical":  # аварія в повітрі (FR-12)
            new = S.EMERGENCY_LANDING
        if self.state not in TERMINAL and event == "disarmed":  # двигуни вимкнулися самі
            new = S.ABORTED if self.state in AIRBORNE | {S.EMERGENCY_LANDING} else S.FAILED_ON_GROUND
        if new is None or new == self.state:
            return False
        self.state = new
        return True

    @property
    def terminal(self) -> bool:
        return self.state in TERMINAL
