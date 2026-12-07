"""Небольшая геометрическая библиотека для генерации SDF.

Модуль не зависит от ROS: его можно запускать и проверять отдельно.
"""

from __future__ import annotations

import math
from dataclasses import dataclass


@dataclass(frozen=True)
class Point:
    """Точка в трёхмерном пространстве."""

    x: float
    y: float
    z: float

    def as_tuple(self) -> tuple[float, float, float]:
        return (self.x, self.y, self.z)


def wrap_angle(angle: float) -> float:
    """Приводит угол к диапазону (-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


def rotate_z(x: float, y: float, yaw: float) -> tuple[float, float]:
    """Поворачивает точку вокруг оси Z."""
    c = math.cos(yaw)
    s = math.sin(yaw)
    return (c * x - s * y, s * x + c * y)


def local_to_world(
    origin_x: float,
    origin_y: float,
    yaw: float,
    local_x: float,
    local_y: float,
    local_z: float,
) -> Point:
    """Переводит локальную точку опоры в мировые координаты."""
    dx, dy = rotate_z(local_x, local_y, yaw)
    return Point(origin_x + dx, origin_y + dy, local_z)


def distance_xy(a: Point, b: Point) -> float:
    """Горизонтальное расстояние между точками."""
    return math.hypot(a.x - b.x, a.y - b.y)


def cylinder_pose(p1: Point, p2: Point) -> tuple[float, float, float, float, float, float, float]:
    """Считает позу цилиндра, соединяющего две точки.

    Возвращает (x, y, z, roll, pitch, yaw, length) в формате SDF:
    ось цилиндра в SDF совпадает с +Z, поэтому нужен поворот.
    """
    dx = p2.x - p1.x
    dy = p2.y - p1.y
    dz = p2.z - p1.z
    length = math.sqrt(dx * dx + dy * dy + dz * dz)
    if length < 1e-9:
        raise ValueError("Точки цилиндра совпадают")
    x = (p1.x + p2.x) / 2.0
    y = (p1.y + p2.y) / 2.0
    z = (p1.z + p2.z) / 2.0
    pitch = math.acos(max(-1.0, min(1.0, dz / length)))
    yaw = math.atan2(dy, dx)
    return (x, y, z, 0.0, pitch, yaw, length)


def fmt(value: float, digits: int = 5) -> str:
    """Форматирует число с точкой в качестве разделителя."""
    return f"{value:.{digits}f}"
