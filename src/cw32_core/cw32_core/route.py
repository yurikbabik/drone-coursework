"""Завантаження маршруту з YAML (FR-4)."""
import yaml

MIN_WAYPOINTS = 4  # методичка: щонайменше чотири контрольні точки


def parse_route(data) -> list[tuple[float, float]]:
    """Перевіряє вміст YAML і повертає список зміщень (dx, dy)."""
    raw = data.get("waypoints_offset") if isinstance(data, dict) else None
    if not isinstance(raw, list):
        raise ValueError("у маршруті немає списку waypoints_offset")
    if len(raw) < MIN_WAYPOINTS:
        raise ValueError(f"потрібно щонайменше {MIN_WAYPOINTS} точки, є {len(raw)}")
    offsets = []
    for i, item in enumerate(raw, start=1):
        try:
            dx, dy = item
            offsets.append((float(dx), float(dy)))
        except (TypeError, ValueError) as exc:
            raise ValueError(f"P{i}: очікується пара чисел [dx, dy]") from exc
    return offsets


def load_route(path: str) -> list[tuple[float, float]]:
    with open(path, encoding="utf-8") as f:
        return parse_route(yaml.safe_load(f))
