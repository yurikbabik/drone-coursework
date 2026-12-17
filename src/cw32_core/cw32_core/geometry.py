"""Геометрія на площині: цілі маршруту, відстані, курс, повороти."""
import math

Point = tuple[float, float]


def offsets_to_targets(origin: Point, offsets) -> list[Point]:
    """Зміщення (dx, dy) -> цілі: x = x0 - dx, y = y0 - dy (формули 3-4)."""
    return [(origin[0] - dx, origin[1] - dy) for dx, dy in offsets]


def distance(a: Point, b: Point) -> float:
    """Евклідова відстань; для фактичної й цільової точки — похибка (формула 8)."""
    return math.hypot(a[0] - b[0], a[1] - b[1])


def is_waypoint_reached(actual: Point, target: Point, tolerance: float) -> bool:
    """FR-8: точку досягнуто, якщо похибка не більша за допуск."""
    if tolerance <= 0:
        raise ValueError("допуск має бути додатним")
    return distance(actual, target) <= tolerance


def path_length(points) -> float:
    """Сума довжин сегментів ламаної."""
    return sum(distance(a, b) for a, b in zip(points[:-1], points[1:]))


def count_turns(points, angle_tol_deg: float = 1.0) -> int:
    """Кількість змін напрямку між сусідніми сегментами (табл. 7)."""
    turns = 0
    for a, b, c in zip(points[:-2], points[1:-1], points[2:]):
        h1 = math.atan2(b[1] - a[1], b[0] - a[0])
        h2 = math.atan2(c[1] - b[1], c[0] - b[0])
        if abs(math.degrees(math.remainder(h2 - h1, 2 * math.pi))) > angle_tol_deg:
            turns += 1
    return turns


def yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    """Курс (рад) з кватерніона."""
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def world_to_body(vx: float, vy: float, yaw: float) -> Point:
    """Поворот швидкості з кадру map у кадр корпусу base_link."""
    c, s = math.cos(yaw), math.sin(yaw)
    return c * vx + s * vy, -s * vx + c * vy


def transform_point(pose, p) -> Point:
    """Точку p з дочірнього кадру в батьківський; pose = (x, y, yaw) дочірнього в батьківському."""
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return pose[0] + c * p[0] - s * p[1], pose[1] + s * p[0] + c * p[1]


def inverse(pose):
    """Обернене перетворення: поза батьківського кадру в дочірньому."""
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return -c * pose[0] - s * pose[1], s * pose[0] - c * pose[1], -pose[2]


def compose(a, b):
    """Поза b (у кадрі A) через позу кадру A (у кадрі M) -> поза в кадрі M."""
    x, y = transform_point(a, b[:2])
    return x, y, a[2] + b[2]


def point_segment_distance(p: Point, a: Point, b: Point) -> float:
    """Відстань від точки p до відрізка ab."""
    dx, dy = b[0] - a[0], b[1] - a[1]
    length2 = dx * dx + dy * dy
    t = 0.0 if length2 == 0 else ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / length2
    t = min(1.0, max(0.0, t))
    return distance(p, (a[0] + t * dx, a[1] + t * dy))


def remaining_path(points, p: Point) -> list:
    """Непройдена частина шляху: від точки p до кінця, починаючи з найближчого до p відрізка."""
    if len(points) < 2:
        return [p] + list(points[1:])
    i = min(range(len(points) - 1), key=lambda k: point_segment_distance(p, points[k], points[k + 1]))
    return [p] + list(points[i + 1:])


def point_at_distance(points, s: float) -> Point:
    """Точка на ламаній на відстані s від її початку."""
    for a, b in zip(points[:-1], points[1:]):
        seg = distance(a, b)
        if 0 < seg and s <= seg:
            return a[0] + s / seg * (b[0] - a[0]), a[1] + s / seg * (b[1] - a[1])
        s -= seg
    return points[-1]
