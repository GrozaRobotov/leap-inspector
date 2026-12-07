#!/usr/bin/env python3
"""Генерация случайного мира ЛЭП, расширенной карты ArUco и эталона.

Скрипт создаёт:
  * worlds/clover2_aruco.sdf            — мир Gazebo;
  * models/aruco_field/              — модель поля маркеров и текстуры;
  * models/span_<i>_<j>/             — модели пролётов из четырёх проводов;
  * map/clover2_aruco_map.yaml/.json    — описание карты для clover2_map и веб-приложения;
  * reference/ground_truth.json      — эталон для проверки (не читается ROS-нодой);
  * world/world_layout.json          — схема проводов и границы поля для веб-приложения.

Запуск (после сборки workspace):
    ros2 run leap_inspector generate_world --seed 42
"""

from __future__ import annotations

import argparse
import json
import math
import random
from pathlib import Path

from .geometry import fmt, local_to_world
from .span import (
    INSULATOR_BOTTOM,
    TowerPose,
    build_span_model,
    insulator_bottom_point,
    insulator_top_point,
    sag_points,
)

COLOR_TO_STATE = {"black": "ok", "brown": "wear", "red": "defect"}
COLORS = ("black", "brown", "red")
# Разворот маркера в системе карты. Было +pi/2, но текстуры, которые
# строит _write_marker_field, ложатся на верхнюю грань коробки так, что
# ось +X маркера смотрит в сторону -Y мира, то есть -pi/2.
# Измерено по кадру нижней камеры: 11 маркеров дали -90.0°
# (разброс 1.3°) при координатах, совпадающих с картой с точностью 1.3 мм.
# Ошибка в 180° отражала решение PnP через центр каждого маркера,
# поэтому каждый маркер давал свой ответ и локализация расходилась.
MARKER_YAW = -math.pi / 2.0
MARKER_DICT = "4X4_1000"

WORLD_HEADER = """<?xml version="1.0" encoding="UTF-8" ?>
<sdf version="1.9">
  <world name="{world_name}">

  <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics" />
  <plugin
            filename="gz-sim-user-commands-system"
            name="gz::sim::systems::UserCommands"
        />
  <plugin
            filename="gz-sim-scene-broadcaster-system"
            name="gz::sim::systems::SceneBroadcaster"
        />
  <plugin filename="gz-sim-contact-system" name="gz::sim::systems::Contact" />
  <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu" />
  <plugin
            filename="gz-sim-air-pressure-system"
            name="gz::sim::systems::AirPressure"
        />
  <plugin
            filename="gz-sim-air-speed-system"
            name="gz::sim::systems::AirSpeed"
        />
  <plugin
            filename="gz-sim-apply-link-wrench-system"
            name="gz::sim::systems::ApplyLinkWrench"
        />
  <plugin filename="gz-sim-navsat-system" name="gz::sim::systems::NavSat" />
  <plugin
            filename="gz-sim-magnetometer-system"
            name="gz::sim::systems::Magnetometer"
        />
  <plugin
            filename="gz-sim-sensors-system"
            name="gz::sim::systems::Sensors">
    <render_engine>ogre2</render_engine>
  </plugin>

    <physics type="ignored">
      <max_step_size>0.004</max_step_size>
      <real_time_factor>1.0</real_time_factor>
      <real_time_update_rate>250</real_time_update_rate>
      <dart>
        <collision_detector>bullet</collision_detector>
      </dart>
    </physics>
    <gravity>0 0 -9.8</gravity>
    <magnetic_field>6e-06 2.3e-05 -4.2e-05</magnetic_field>
    <atmosphere type="adiabatic" />
    <scene>
      <grid>false</grid>
      <ambient>0.4 0.4 0.4 1</ambient>
      <background>0.7 0.7 0.7 1</background>
      <shadows>true</shadows>
    </scene>
    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <pose>0 0 -0.05 0 0 0</pose>
          <geometry>
            <box><size>100 100 0.1</size></box>
          </geometry>
          <surface>
            <friction />
            <bounce />
            <contact />
          </surface>
        </collision>
        <visual name="ground_visual">
          <pose>0 0 -0.001 0 0 0</pose>
          <geometry>
            <plane><normal>0 0 1</normal><size>60 60</size></plane>
          </geometry>
          <material>
            <ambient>0.55 0.57 0.55 1</ambient>
            <diffuse>0.55 0.57 0.55 1</diffuse>
            <specular>0.05 0.05 0.05 1</specular>
          </material>
        </visual>
      </link>
      <pose>0 0 0 0 0 0</pose>
      <self_collide>false</self_collide>
    </model>
    <light name="sunUTC" type="directional">
      <pose>0 0 500 0 0 0</pose>
      <cast_shadows>true</cast_shadows>
      <intensity>1</intensity>
      <direction>0.001 0.625 -0.78</direction>
      <diffuse>0.904 0.904 0.904 1</diffuse>
      <specular>0.271 0.271 0.271 1</specular>
      <attenuation>
        <range>2000</range>
        <linear>0</linear>
        <constant>1</constant>
        <quadratic>0</quadratic>
      </attenuation>
      <spot>
        <inner_angle>0</inner_angle>
        <outer_angle>0</outer_angle>
        <falloff>0</falloff>
      </spot>
    </light>
    <spherical_coordinates>
      <surface_model>EARTH_WGS84</surface_model>
      <world_frame_orientation>ENU</world_frame_orientation>
      <latitude_deg>47.397971057728974</latitude_deg>
      <longitude_deg>8.546163739800146</longitude_deg>
      <elevation>0</elevation>
    </spherical_coordinates>

"""

WORLD_FOOTER = """  </world>
</sdf>
"""


def _include(uri: str, name: str, pose: tuple[float, float, float, float, float, float]) -> str:
    x, y, z, roll, pitch, yaw = pose
    return f"""    <include>
      <uri>model://{uri}</uri>
      <name>{name}</name>
      <pose>{fmt(x)} {fmt(y)} {fmt(z)} {fmt(roll)} {fmt(pitch)} {fmt(yaw)}</pose>
    </include>
"""


def _model_config(name: str, description: str) -> str:
    return f"""<?xml version="1.0" ?>
<model>
  <name>{name}</name>
  <version>1.0</version>
  <sdf version="1.9">model.sdf</sdf>
  <author>
    <name>NTO LEP Inspector</name>
    <email>team@example.com</email>
  </author>
  <description>{description}</description>
</model>
"""


def _resolve_share(package: str, explicit: str | None) -> Path:
    if explicit:
        return Path(explicit).expanduser().resolve()
    try:
        from ament_index_python.packages import get_package_share_directory
    except ImportError as exc:  # pragma: no cover - depends on environment
        raise SystemExit(
            "Не найден ament_index_python. Запустите скрипт после "
            "'source install/setup.bash' или укажите пути явно."
        ) from exc
    try:
        return Path(get_package_share_directory(package))
    except Exception as exc:  # pragma: no cover - depends on environment
        raise SystemExit(
            f"Пакет {package} не найден. Соберите workspace и выполните "
            "'source install/setup.bash'."
        ) from exc


def _generate_marker_image(cv2, np, dictionary, marker_id: int, side: int = 300):
    """Рисует маркер и добавляет белое поле вокруг чёрного квадрата."""
    if hasattr(cv2.aruco, "generateImageMarker"):
        image = cv2.aruco.generateImageMarker(dictionary, marker_id, side)
    else:  # OpenCV < 4.7
        image = cv2.aruco.drawMarker(dictionary, marker_id, side)
    if image.ndim == 3:
        image = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)

    dark = image < 100
    ys, xs = np.where(dark)
    if len(xs) == 0:
        raise RuntimeError(f"Не удалось нарисовать маркер {marker_id}")
    x0, x1 = int(xs.min()), int(xs.max())
    y0, y1 = int(ys.min()), int(ys.max())
    marker = image[y0 : y1 + 1, x0 : x1 + 1]

    height, width = marker.shape
    if height != width:
        side_px = max(height, width)
        square = np.full((side_px, side_px), 255, np.uint8)
        oy = (side_px - height) // 2
        ox = (side_px - width) // 2
        square[oy : oy + height, ox : ox + width] = marker
        marker = square
        height = width = side_px

    margin = max(1, int(round(width * 0.25)))
    canvas = np.full((height + 2 * margin, width + 2 * margin), 255, np.uint8)
    canvas[margin : margin + height, margin : margin + width] = marker
    return canvas, width


def _write_marker_field(models_dir: Path, markers: list[dict], marker_size: float) -> float:
    """Создаёт модель aruco_field с индивидуальной текстурой каждого маркера.

    Возвращает физический размер плоскости маркера (с белым полем).
    """
    try:
        import cv2
        import numpy as np
    except ImportError as exc:  # pragma: no cover - depends on environment
        raise SystemExit(
            "Для генерации текстур маркеров нужен python3-opencv (cv2). "
            "Установите его командой: sudo apt install python3-opencv"
        ) from exc

    field_dir = models_dir / "aruco_field"
    textures_dir = field_dir / "textures"
    textures_dir.mkdir(parents=True, exist_ok=True)

    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_1000)
    visuals = []
    plane_size = marker_size * 2.0

    for marker in markers:
        marker_id = int(marker["id"])
        if marker_id >= 1000:
            raise SystemExit("Словарь 4X4_1000 вмещает не более 1000 маркеров")
        image, black_side = _generate_marker_image(cv2, np, dictionary, marker_id)
        plane_size = marker_size * image.shape[1] / black_side
        filename = f"marker_{marker_id:04d}.png"
        if not cv2.imwrite(str(textures_dir / filename), image):
            raise SystemExit(f"Не удалось сохранить {textures_dir / filename}")
        visuals.append(
            f"""      <visual name="marker_{marker_id}">
        <pose>{fmt(marker['x'])} {fmt(marker['y'])} 0.003 0 0 0</pose>
        <geometry><box><size>{fmt(plane_size)} {fmt(plane_size)} 0.004</size></box></geometry>
        <material>
          <ambient>1 1 1 1</ambient>
          <diffuse>1 1 1 1</diffuse>
          <specular>0 0 0 1</specular>
          <pbr><metal><albedo_map>model://aruco_field/textures/{filename}</albedo_map><metalness>0</metalness><roughness>1</roughness></metal></pbr>
        </material>
      </visual>"""
        )

    sdf = f"""<?xml version="1.0" ?>
<sdf version="1.9">
  <model name="aruco_field">
    <static>true</static>
    <link name="link">
{chr(10).join(visuals)}
    </link>
  </model>
</sdf>
"""
    (field_dir / "model.sdf").write_text(sdf, encoding="utf-8")
    (field_dir / "model.config").write_text(
        _model_config("aruco_field", "Расширенное поле ArUco-маркеров под макет ЛЭП."),
        encoding="utf-8",
    )
    return plane_size


def _write_span_models(models_dir: Path, towers: list[TowerPose]) -> list[tuple[int, int]]:
    spans = []
    for index in range(len(towers) - 1):
        first = towers[index]
        second = towers[index + 1]
        name = f"span_{index + 1}_{index + 2}"
        model_dir = models_dir / name
        model_dir.mkdir(parents=True, exist_ok=True)
        (model_dir / "model.sdf").write_text(
            build_span_model(name, first, second), encoding="utf-8"
        )
        (model_dir / "model.config").write_text(
            _model_config(
                name,
                f"Пролёт из четырёх проводов {first.tower_id}–{second.tower_id}.",
            ),
            encoding="utf-8",
        )
        spans.append((index + 1, index + 2))
    return spans


def _build_markers(
    min_x: float,
    min_y: float,
    max_x: float,
    max_y: float,
    spacing: float,
    marker_size: float,
) -> tuple[list[dict], list[float], float, float]:
    x0 = math.floor(min_x / spacing) * spacing
    y0 = math.floor(min_y / spacing) * spacing
    x1 = math.ceil(max_x / spacing) * spacing
    y1 = math.ceil(max_y / spacing) * spacing
    nx = int(round((x1 - x0) / spacing)) + 1
    ny = int(round((y1 - y0) / spacing)) + 1
    if nx * ny > 1000:
        raise SystemExit(
            f"Слишком большое поле: {nx}x{ny} = {nx * ny} маркеров, "
            "а словарь 4X4_1000 вмещает 1000"
        )
    markers = []
    marker_id = 0
    for j in range(ny):
        for i in range(nx):
            markers.append(
                {
                    "id": marker_id,
                    "x": x0 + i * spacing,
                    "y": y0 + j * spacing,
                    "size": marker_size,
                }
            )
            marker_id += 1
    bounds = [x0, y0, x0 + (nx - 1) * spacing, y0 + (ny - 1) * spacing]
    return markers, bounds, nx, ny


def _make_towers(
    direction_deg: float,
    total: float,
    first_span: float,
    tower1: tuple[float, float],
) -> list[TowerPose]:
    angle = math.radians(direction_deg)
    dir_x = math.cos(angle)
    dir_y = math.sin(angle)
    second_span = total - first_span

    poses = []
    x, y = tower1
    # Опоры обращены лицевой стороной к точке старта, поэтому +X опоры
    # направлен против направления линии.
    yaw = angle + math.pi
    poses.append(TowerPose("tower_1", x, y, yaw))

    x += dir_x * first_span
    y += dir_y * first_span
    poses.append(TowerPose("tower_2", x, y, yaw))

    x += dir_x * second_span
    y += dir_y * second_span
    poses.append(TowerPose("tower_3", x, y, yaw))
    return poses


def _make_colors(rng: random.Random, count: int) -> list[str]:
    colors = list(COLORS)
    while len(colors) < count:
        colors.append(rng.choice(COLORS))
    rng.shuffle(colors)
    return colors


def _write_map_yaml(
    path: Path,
    name: str,
    markers: list[dict],
    marker_size: float,
) -> None:
    lines = [
        f"name: {name}",
        "frame_id: map",
        f"dict: {MARKER_DICT}",
        f"default_size: {fmt(marker_size, 4)}",
        "markers:",
    ]
    for marker in markers:
        lines.extend(
            [
                f"  - id: {marker['id']}",
                f"    size: {fmt(marker['size'], 4)}",
                "    pose:",
                f"      x: {fmt(marker['x'])}",
                f"      y: {fmt(marker['y'])}",
                "      z: 0.0",
                "      rot:",
                f"        yaw: {fmt(MARKER_YAW, 10)}",
                # Штатный clover2_map ожидает имя кадра у каждого маркера
                # (см. clover2_map/map/simulation.yaml). Без него кадры
                # map_aruco_* уходят в /tf со штампом 0 и TF их отбрасывает
                # («TF_OLD_DATA ... at time 0.000000»), локализация не встаёт.
                f"    frame_id: map_aruco_{marker['id']}",
            ]
        )
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def _write_map_json(
    path: Path,
    name: str,
    markers: list[dict],
    marker_size: float,
    spacing: float,
    bounds: list[float],
) -> None:
    payload = {
        "name": name,
        "frame_id": "map",
        "dict": MARKER_DICT,
        "default_size": marker_size,
        "spacing": spacing,
        "bounds": bounds,
        "markers": [
            {
                "id": marker["id"],
                "x": round(marker["x"], 4),
                "y": round(marker["y"], 4),
                "size": marker["size"],
            }
            for marker in markers
        ],
    }
    path.write_text(
        json.dumps(payload, ensure_ascii=False, indent=2) + "\n", encoding="utf-8"
    )


def _write_world(
    path: Path,
    world_name: str,
    towers: list[TowerPose],
    colors: list[list[str]],
    spans: list[tuple[int, int]],
) -> None:
    parts = [WORLD_HEADER.format(world_name=world_name)]
    parts.append(_include("aruco_field", "aruco_field", (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)))

    for index, tower in enumerate(towers):
        parts.append(
            _include(
                "leap_tower",
                tower.tower_id,
                (tower.x, tower.y, 0.0, 0.0, 0.0, tower.yaw),
            )
        )
        for number in (1, 2, 3, 4):
            attachment = insulator_top_point(tower, number)
            color = colors[index][number - 1]
            parts.append(
                _include(
                    f"leap_insulator_{color}",
                    f"ins_{index + 1}_{number}",
                    (
                        attachment.x,
                        attachment.y,
                        attachment.z,
                        0.0,
                        0.0,
                        tower.yaw,
                    ),
                )
            )

    for first, second in spans:
        parts.append(
            _include(f"span_{first}_{second}", f"span_{first}_{second}", (0.0, 0.0, 0.0, 0.0, 0.0, 0.0))
        )

    parts.append(WORLD_FOOTER)
    path.write_text("".join(parts), encoding="utf-8")


def _write_reference(
    path: Path,
    seed: int,
    towers: list[TowerPose],
    colors: list[list[str]],
    marker_size: float,
    spacing: float,
    world_name: str,
) -> None:
    payload = {
        "seed": seed,
        "world": world_name,
        "frame_id": "map",
        "marker_size": marker_size,
        "marker_spacing": spacing,
        "takeoff": {"x": 0.0, "y": 0.0},
        "towers": [],
    }
    for index, tower in enumerate(towers):
        insulators = []
        for number in (1, 2, 3, 4):
            top = insulator_top_point(tower, number)
            bottom_x, bottom_y, bottom_z = INSULATOR_BOTTOM[number]
            bottom = local_to_world(
                tower.x, tower.y, tower.yaw, bottom_x, bottom_y, bottom_z
            )
            color = colors[index][number - 1]
            insulators.append(
                {
                    "number": number,
                    "color": color,
                    "state": COLOR_TO_STATE[color],
                    "top": [round(top.x, 4), round(top.y, 4), round(top.z, 4)],
                    "bottom": [
                        round(bottom.x, 4),
                        round(bottom.y, 4),
                        round(bottom.z, 4),
                    ],
                }
            )
        payload["towers"].append(
            {
                "id": tower.tower_id,
                "x": round(tower.x, 4),
                "y": round(tower.y, 4),
                "yaw": round(tower.yaw, 6),
                "insulators": insulators,
            }
        )
    path.write_text(
        json.dumps(payload, ensure_ascii=False, indent=2) + "\n", encoding="utf-8"
    )


def _write_layout(
    path: Path,
    seed: int,
    towers: list[TowerPose],
    bounds: list[float],
    world_name: str,
    spacing: float,
    marker_size: float,
) -> None:
    spans = []
    for index in range(len(towers) - 1):
        first = towers[index]
        second = towers[index + 1]
        wires = []
        for number in (1, 2, 3, 4):
            start = insulator_bottom_point(first, number)
            end = insulator_bottom_point(second, number)
            points = sag_points(start, end, 8, 0.03)
            wires.append(
                {
                    "number": number,
                    "points": [
                        [round(point.x, 4), round(point.y, 4), round(point.z, 4)]
                        for point in points
                    ],
                }
            )
        spans.append(
            {
                "from": first.tower_id,
                "to": second.tower_id,
                "wires": wires,
            }
        )
    payload = {
        "seed": seed,
        "world": world_name,
        "frame_id": "map",
        "bounds": bounds,
        "takeoff": {"x": 0.0, "y": 0.0},
        "marker_size": marker_size,
        "marker_spacing": spacing,
        "spans": spans,
    }
    path.write_text(
        json.dumps(payload, ensure_ascii=False, indent=2) + "\n", encoding="utf-8"
    )


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Генерация мира ЛЭП и карты ArUco")
    parser.add_argument("--seed", type=int, default=None, help="Зерно генератора")
    parser.add_argument("--world-name", default="clover2_aruco")
    parser.add_argument("--marker-size", type=float, default=0.36)
    parser.add_argument("--spacing", type=float, default=1.0)
    parser.add_argument("--margin", type=float, default=2.5)
    parser.add_argument("--tower1-x", type=float, default=2.0)
    parser.add_argument("--tower1-y", type=float, default=0.0)
    parser.add_argument("--min-span", type=float, default=2.5)
    parser.add_argument("--min-total", type=float, default=5.0)
    parser.add_argument("--max-total", type=float, default=9.0)
    parser.add_argument("--direction-min", type=float, default=15.0)
    parser.add_argument("--direction-max", type=float, default=75.0)
    parser.add_argument("--leap-share", default=None, help="share/leap_inspector")
    parser.add_argument("--gz-share", default=None, help="share/clover2_gz_sim")
    parser.add_argument("--models-dir", default=None)
    parser.add_argument("--worlds-dir", default=None)
    return parser.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    args = parse_args(argv)
    seed = args.seed
    if seed is None:
        seed = random.SystemRandom().randrange(1, 2**31 - 1)
    rng = random.Random(seed)

    if args.max_total <= args.min_total:
        raise SystemExit("max-total должен быть больше min-total")
    total = rng.uniform(args.min_total, args.max_total)
    first_span = rng.uniform(args.min_span, total - args.min_span)
    direction = rng.uniform(args.direction_min, args.direction_max)

    towers = _make_towers(direction, total, first_span, (args.tower1_x, args.tower1_y))
    colors = [_make_colors(rng, 4) for _ in towers]

    leap_share = _resolve_share("leap_inspector", args.leap_share)
    gz_share = _resolve_share("clover2_gz_sim", args.gz_share)
    models_dir = Path(args.models_dir) if args.models_dir else leap_share / "models"
    worlds_dir = Path(args.worlds_dir) if args.worlds_dir else gz_share / "worlds"
    map_dir = leap_share / "map"
    reference_dir = leap_share / "reference"
    layout_dir = leap_share / "world"
    for directory in (models_dir, worlds_dir, map_dir, reference_dir, layout_dir):
        directory.mkdir(parents=True, exist_ok=True)

    # Границы поля: опоры, точка старта и запас на обходной маршрут.
    xs = [0.0] + [tower.x for tower in towers]
    ys = [0.0] + [tower.y for tower in towers]
    min_x = min(xs) - args.margin
    max_x = max(xs) + args.margin
    min_y = min(ys) - args.margin
    max_y = max(ys) + args.margin

    markers, bounds, nx, ny = _build_markers(
        min_x, min_y, max_x, max_y, args.spacing, args.marker_size
    )

    spans = _write_span_models(models_dir, towers)
    plane_size = _write_marker_field(models_dir, markers, args.marker_size)

    world_path = worlds_dir / f"{args.world_name}.sdf"
    _write_world(world_path, args.world_name, towers, colors, spans)

    map_yaml = map_dir / f"{args.world_name}_map.yaml"
    map_json = map_dir / f"{args.world_name}_map.json"
    _write_map_yaml(map_yaml, args.world_name, markers, args.marker_size)
    _write_map_json(
        map_json,
        args.world_name,
        markers,
        args.marker_size,
        args.spacing,
        bounds,
    )

    reference_path = reference_dir / "ground_truth.json"
    _write_reference(
        reference_path,
        seed,
        towers,
        colors,
        args.marker_size,
        args.spacing,
        args.world_name,
    )

    layout_path = layout_dir / "world_layout.json"
    _write_layout(
        layout_path,
        seed,
        towers,
        bounds,
        args.world_name,
        args.spacing,
        args.marker_size,
    )

    print(f"seed: {seed}")
    print(f"мир: {world_path}")
    print(f"карта: {map_yaml} ({len(markers)} маркеров, {nx}x{ny})")
    print(f"поле маркеров: {min_x:.2f}..{max_x:.2f} x {min_y:.2f}..{max_y:.2f} м")
    print(f"плоскость маркера: {plane_size:.3f} м (чёрный квадрат {args.marker_size} м)")
    print("опоры:")
    for tower, tower_colors in zip(towers, colors):
        print(
            f"  {tower.tower_id}: ({tower.x:.2f}, {tower.y:.2f}) "
            f"yaw={math.degrees(tower.yaw):.1f}°"
        )
        print(
            "    изоляторы: "
            + ", ".join(
                f"{number}:{color}" for number, color in enumerate(tower_colors, 1)
            )
        )
    print(f"эталон: {reference_path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())


