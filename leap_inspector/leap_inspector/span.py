"""Модель пролёта ЛЭП: четыре провода между одноимёнными изоляторами.

Пролёт не хранится как статический SDF: его длина и направление зависят от
положений двух опор. Функция build_span_model() строит готовую SDF-модель по
координатам опор, поэтому один и тот же код работает для любой генерации мира.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from .geometry import Point, cylinder_pose, fmt, local_to_world

# Локальные координаты нижнего конца подвесного изолятора относительно центра
# основания опоры. Ось +X опоры направлена на лицевую сторону (синяя табличка),
# ось +Y — вправо, если смотреть на лицевую сторону.
INSULATOR_BOTTOM = {
    1: (0.0, 0.6, 1.05),   # верхний правый
    2: (0.0, -0.6, 1.05),  # верхний левый
    3: (0.0, -0.6, 0.75),  # нижний левый
    4: (0.0, 0.6, 0.75),   # нижний правый
}

INSULATOR_TOP_Z = {
    1: 1.2,
    2: 1.2,
    3: 0.9,
    4: 0.9,
}

WIRE_RADIUS = 0.006
WIRE_COLOR = "0.18 0.18 0.18 1"
WIRE_SEGMENTS = 8
SAG_RATIO = 0.03


@dataclass(frozen=True)
class TowerPose:
    """Положение опоры в мире."""

    tower_id: str
    x: float
    y: float
    yaw: float

    def point(self, local_x: float, local_y: float, local_z: float) -> Point:
        return local_to_world(self.x, self.y, self.yaw, local_x, local_y, local_z)


def insulator_top_point(tower: TowerPose, number: int) -> Point:
    """Точка крепления изолятора к консоли (верх изолятора)."""
    x, y, _ = INSULATOR_BOTTOM[number]
    return tower.point(x, y, INSULATOR_TOP_Z[number])


def insulator_bottom_point(tower: TowerPose, number: int) -> Point:
    """Нижний конец изолятора — к нему крепится провод."""
    x, y, z = INSULATOR_BOTTOM[number]
    return tower.point(x, y, z)


def sag_points(
    start: Point,
    end: Point,
    segments: int,
    sag_ratio: float,
) -> list[Point]:
    """Точки провисающего провода (парабола)."""
    span = math.hypot(end.x - start.x, end.y - start.y)
    sag = max(0.02, min(0.25, span * sag_ratio))
    points = []
    for index in range(segments + 1):
        t = index / segments
        x = start.x + (end.x - start.x) * t
        y = start.y + (end.y - start.y) * t
        z = start.z + (end.z - start.z) * t - sag * 4.0 * t * (1.0 - t)
        points.append(Point(x, y, z))
    return points


def _wire_visuals(name: str, start: Point, end: Point) -> str:
    """Визуальные сегменты одного провода (WIRE_SEGMENTS штук)."""
    visuals = []
    points = sag_points(start, end, WIRE_SEGMENTS, SAG_RATIO)
    for index in range(len(points) - 1):
        x, y, z, roll, pitch, yaw, length = cylinder_pose(points[index], points[index + 1])
        visuals.append(
            f"""      <visual name="{name}_seg_{index}">
        <pose>{fmt(x)} {fmt(y)} {fmt(z)} {fmt(roll)} {fmt(pitch)} {fmt(yaw)}</pose>
        <geometry><cylinder><radius>{fmt(WIRE_RADIUS, 4)}</radius><length>{fmt(length)}</length></cylinder></geometry>
        <material><ambient>{WIRE_COLOR}</ambient><diffuse>{WIRE_COLOR}</diffuse><specular>0.1 0.1 0.1 1</specular></material>
      </visual>"""
        )
    return "\n".join(visuals)


def build_span_model(name: str, tower_a: TowerPose, tower_b: TowerPose) -> str:
    """Возвращает SDF-модель пролёта из четырёх проводов.

    Провода соединяют нижние концы изоляторов с одинаковыми номерами,
    поэтому пролёт автоматически повторяет направление линии.
    """
    wires = []
    for number in (1, 2, 3, 4):
        start = insulator_bottom_point(tower_a, number)
        end = insulator_bottom_point(tower_b, number)
        wires.append(_wire_visuals(f"wire_{number}", start, end))
    body = "\n".join(wires)
    return f"""<?xml version="1.0" ?>
<sdf version="1.9">
  <model name="{name}">
    <static>true</static>
    <link name="link">
{body}
    </link>
  </model>
</sdf>
"""


