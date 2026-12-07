"""Компьютерное зрение миссии: синяя табличка и изоляторы.

Модуль не зависит от ROS: на вход подаются BGR-изображения (numpy), матрица
камеры и матрица перехода map -> front_camera_link.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import cv2
import numpy as np


@dataclass
class PlateDetection:
    """Найденная синяя табличка на изображении."""

    corners: np.ndarray  # 4x2, порядок TL, TR, BR, BL
    area: float
    center: tuple[float, float]


@dataclass
class VisionConfig:
    """Пороги распознавания (подбираются под освещение сцены)."""

    hue_min: int = 100
    hue_max: int = 140
    sat_min: int = 110
    val_min: int = 70
    min_area: float = 100.0
    min_side: float = 7.0
    patch_half_size: int = 13
    min_color_pixels: int = 12
    # Граница «красный / коричневый» — ровно посередине между тонами
    # материалов самого генератора (diffuse в model.sdf изоляторов):
    #   red   0.88 0.06 0.06  -> H=0,  S=238
    #   brown 0.45 0.24 0.10  -> H=12, S=198
    #   black 0.04 0.04 0.04  -> V=10
    # Было red_h_max=9 / brown_h_min=10: до красного 9 единиц, а до
    # коричневого только 3 — сдвиг тона на 3 единицы уводит коричневый
    # в красный. Сейчас граница на 6: запас 5-6 единиц в обе стороны.
    #
    # Разделяем именно по тону, а не по яркости: тон не зависит от
    # освещённости (проверено: H=0 и H=12 держатся при яркости от 0.4
    # до 1.6 номинала), а порог по V ломается уже при ±40 %: тёмный
    # красный становится коричневым, яркий коричневый — красным.
    # Яркость остаётся только нижним порогом и признаком чёрного.
    red_h_max: int = 5
    red_h_min: int = 174
    red_s_min: int = 120
    red_v_min: int = 90
    brown_h_min: int = 6
    brown_h_max: int = 32
    brown_s_min: int = 60
    brown_v_min: int = 35
    black_v_max: int = 60


def camera_intrinsics(camera_info) -> tuple[np.ndarray, np.ndarray]:
    """Достаёт матрицу камеры и коэффициенты дисторсии из CameraInfo."""
    k = np.array(camera_info.k, dtype=np.float64).reshape(3, 3)
    d = np.array(camera_info.d, dtype=np.float64)
    if d.size == 0:
        d = np.zeros((5, 1), dtype=np.float64)
    return k, d


def _order_corners(points: np.ndarray) -> np.ndarray:
    """Упорядочивает углы квадрата: TL, TR, BR, BL."""
    pts = points.reshape(4, 2)
    by_y = pts[np.argsort(pts[:, 1])]
    top = by_y[:2]
    bottom = by_y[2:]
    top = top[np.argsort(top[:, 0])]
    bottom = bottom[np.argsort(bottom[:, 0])]
    return np.array([top[0], top[1], bottom[1], bottom[0]], dtype=np.float32)


def detect_plate(image: np.ndarray, cfg: VisionConfig) -> PlateDetection | None:
    """Ищет самую большую синюю четырёхугольную область."""
    if image is None or image.size == 0:
        return None

    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(
        hsv,
        np.array([cfg.hue_min, cfg.sat_min, cfg.val_min], dtype=np.uint8),
        np.array([cfg.hue_max, 255, 255], dtype=np.uint8),
    )
    kernel = np.ones((5, 5), np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)

    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        return None

    best = max(contours, key=cv2.contourArea)
    area = float(cv2.contourArea(best))
    if area < cfg.min_area:
        return None

    rect = cv2.minAreaRect(best)
    if min(rect[1]) < cfg.min_side:
        return None

    # Углы берём с самого контура, а не из minAreaRect: табличку почти всегда
    # видно под углом, и её проекция — трапеция, которую прямоугольник
    # minAreaRect описать не может. Для PnP это систематический сдвиг позы,
    # а при ракурсе в 30-40° он доходит до десятков сантиметров. Прямоугольник
    # остаётся запасным вариантом, если контур не сводится к четырёхугольнику.
    quad = None
    perimeter = cv2.arcLength(best, True)
    for epsilon in (0.02, 0.04, 0.06, 0.08):
        approx = cv2.approxPolyDP(best, epsilon * perimeter, True)
        if len(approx) == 4 and cv2.isContourConvex(approx):
            quad = approx.reshape(4, 2).astype(np.float32)
            break
    if quad is None:
        quad = cv2.boxPoints(rect).astype(np.float32)
    corners = _order_corners(quad)
    center = (float(corners[:, 0].mean()), float(corners[:, 1].mean()))
    return PlateDetection(corners=corners, area=area, center=center)


def solve_plate_pose(
    detection: PlateDetection,
    camera_matrix: np.ndarray,
    dist_coeffs: np.ndarray,
    plate_size: float,
) -> tuple[np.ndarray, np.ndarray] | None:
    """Оценивает позу таблички относительно камеры (IPPE для квадрата)."""
    half = plate_size / 2.0
    # Порядок точек для SOLVEPNP_IPPE_SQUARE задан документацией OpenCV:
    #   0 (-s/2, +s/2, 0), 1 (+s/2, +s/2, 0), 2 (+s/2, -s/2, 0), 3 (-s/2, -s/2, 0)
    # то есть ось Y модели направлена ВВЕРХ, а углы изображения идут
    # TL, TR, BR, BL — как их и отдаёт _order_corners.
    #
    # Было с обратным знаком Y: получалось зеркальное соответствие, и IPPE
    # выдавал решение с tvec.z = 0 (проверено на кадре: та же табличка даёт
    # ошибку основания 0.694 м против 0.003 м при правильном порядке),
    # а дальше solve_plate_pose отбраковывал его по tvec[2] <= 0.05.
    object_points = np.array(
        [
            [-half, half, 0.0],
            [half, half, 0.0],
            [half, -half, 0.0],
            [-half, -half, 0.0],
        ],
        dtype=np.float32,
    )
    try:
        success, rvec, tvec = cv2.solvePnP(
            object_points,
            detection.corners,
            camera_matrix,
            dist_coeffs,
            flags=cv2.SOLVEPNP_IPPE_SQUARE,
        )
    except cv2.error:
        return None
    if not success or tvec[2] <= 0.05:
        return None
    return rvec, tvec


def plate_frame(
    rvec: np.ndarray, tvec: np.ndarray
) -> tuple[np.ndarray, np.ndarray, np.ndarray] | None:
    """Возвращает (normal, right, up) таблички в системе камеры.

    normal направлена от таблички к камере (табличка всегда смотрит на дрон),
    right — вправо для наблюдателя перед табличкой, up — вверх.
    """
    rotation, _ = cv2.Rodrigues(rvec)
    normal = rotation[:, 2].copy()
    center = tvec.reshape(3)
    if float(np.dot(normal, -center)) < 0.0:
        normal = -normal

    right = rotation[:, 0].copy()
    right = right - normal * float(np.dot(right, normal))
    norm = float(np.linalg.norm(right))
    if norm < 1e-6:
        return None
    right /= norm

    # Разрешаем неоднозначность знака по вертикали.
    #
    # Было: `if up[2] < 0.0`. up[2] — составляющая оси «вверх» таблички вдоль
    # оптической оси камеры. Для вертикальной таблички, снятой «в лицо», она
    # равна нулю по построению, а её знак задаётся тангажом камеры: разница
    # в полградуса на висении инвертирует `right`, то есть зеркалит нумерацию
    # изоляторов (1↔2, 4↔3). В системе камеры ось Y смотрит вниз, поэтому
    # «вверх» — это up[1] < 0; этот признак устойчив.
    up = np.cross(normal, right)
    if up[1] > 0.0:
        right = -right
        up = -up
    up = np.cross(normal, right)
    up_norm = float(np.linalg.norm(up))
    if up_norm < 1e-6:
        return None
    up /= up_norm
    return normal, right, up


def quaternion_matrix(x: float, y: float, z: float, w: float) -> np.ndarray:
    """Матрица поворота из кватерниона (без внешних зависимостей)."""
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if norm < 1e-9:
        return np.eye(3)
    x, y, z, w = x / norm, y / norm, z / norm, w / norm
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ],
        dtype=np.float64,
    )


def transform_to_matrix(transform) -> tuple[np.ndarray, np.ndarray]:
    """Переводит TransformStamped в (R, t)."""
    translation = transform.transform.translation
    rotation = transform.transform.rotation
    rotation_matrix = quaternion_matrix(rotation.x, rotation.y, rotation.z, rotation.w)
    t = np.array([translation.x, translation.y, translation.z], dtype=np.float64)
    return rotation_matrix, t


def project_point(
    point_camera: np.ndarray, camera_matrix: np.ndarray
) -> tuple[float, float] | None:
    """Проекция точки камеры на изображение."""
    z = float(point_camera[2])
    if z <= 0.05:
        return None
    fx = float(camera_matrix[0, 0])
    fy = float(camera_matrix[1, 1])
    cx = float(camera_matrix[0, 2])
    cy = float(camera_matrix[1, 2])
    return (fx * float(point_camera[0]) / z + cx, fy * float(point_camera[1]) / z + cy)


def classify_color(
    image: np.ndarray,
    u: float,
    v: float,
    cfg: VisionConfig,
) -> tuple[str | None, int]:
    """Определяет цвет изолятора в окне вокруг пикселя (u, v)."""
    height, width = image.shape[:2]
    half = cfg.patch_half_size
    x0 = max(0, int(round(u)) - half)
    x1 = min(width, int(round(u)) + half + 1)
    y0 = max(0, int(round(v)) - half)
    y1 = min(height, int(round(v)) + half + 1)
    if x1 - x0 < 3 or y1 - y0 < 3:
        return None, 0

    patch = image[y0:y1, x0:x1]
    hsv = cv2.cvtColor(patch, cv2.COLOR_BGR2HSV)
    hue = hsv[..., 0].astype(np.int16)
    sat = hsv[..., 1].astype(np.int16)
    val = hsv[..., 2].astype(np.int16)

    red = (
        ((hue <= cfg.red_h_max) | (hue >= cfg.red_h_min))
        & (sat >= cfg.red_s_min)
        & (val >= cfg.red_v_min)
    )
    brown = (
        (hue >= cfg.brown_h_min)
        & (hue <= cfg.brown_h_max)
        & (sat >= cfg.brown_s_min)
        & (val >= cfg.brown_v_min)
    )
    black = val <= cfg.black_v_max

    counts = {
        "red": int(np.count_nonzero(red)),
        "brown": int(np.count_nonzero(brown)),
        "black": int(np.count_nonzero(black)),
    }
    color = max(counts, key=counts.get)
    if counts[color] < cfg.min_color_pixels:
        return None, counts[color]
    return color, counts[color]

