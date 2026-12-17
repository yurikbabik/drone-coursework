"""Спільні фікстури: шлях до cw32_core і невеликі карти для тестів."""
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src" / "cw32_core"))

from cw32_core.grid import GridMap  # noqa: E402


def make_grid(rows, resolution=1.0, origin=(0.0, 0.0)) -> GridMap:
    """Карта з рядків: '.' вільно, '#' стіна, '?' невідомо. Перший рядок — нижній (y=0)."""
    codes = {".": 0, "#": 100, "?": -1}
    data = np.array([[codes[ch] for ch in row] for row in rows])
    return GridMap(resolution, origin[0], origin[1], data)


@pytest.fixture
def maze_sdf(tmp_path):
    """Світ 8x8 м: два коридори по 3,8 м, стіна x=0 від низу до y=1,5, прохід угорі."""
    sdf = """<sdf version="1.9"><world name="w"><model name="maze">
      <link name="L"><pose degrees="true">-4 -4 0 0 0 0</pose>
        <collision name="bottom"><pose>4 0 1 0 0 0</pose><geometry><box><size>8 0.2 2</size></box></geometry></collision>
        <collision name="top"><pose>4 8 1 0 0 0</pose><geometry><box><size>8 0.2 2</size></box></geometry></collision>
      </link>
      <link name="V"><pose degrees="true">-4 -4 0 0 0 90</pose>
        <collision name="left"><pose>4 0 1 0 0 0</pose><geometry><box><size>8 0.2 2</size></box></geometry></collision>
        <collision name="right"><pose>4 -8 1 0 0 0</pose><geometry><box><size>8 0.2 2</size></box></geometry></collision>
        <collision name="middle"><pose>2.75 -4 1 0 0 0</pose><geometry><box><size>5.5 0.2 2</size></box></geometry></collision>
        <visual name="v"><geometry><box><size>1 1 1</size></box></geometry></visual>
      </link>
    </model></world></sdf>"""
    path = tmp_path / "maze.sdf"
    path.write_text(sdf)
    return str(path)
