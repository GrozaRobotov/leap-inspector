#!/usr/bin/env python3
"""Проверка результатов обследования по эталону.

Считает баллы по пунктам 5.2 (координаты опор) и 5.3 (изоляторы) правилами
из условия: взаимно однозначное сопоставление опор в пределах 0.2 м, затем
сравнение пары «опора + номер изолятора».

Пример:
    ros2 run leap_inspector check_results --results results.json
"""

from __future__ import annotations

import argparse
import itertools
import json
import math
import sys
from pathlib import Path

MAX_DISTANCE = 0.2
TOWER_POINT = 1.0
INSULATOR_POINT = 0.75


def _default_reference() -> Path:
    try:
        from ament_index_python.packages import get_package_share_directory

        return (
            Path(get_package_share_directory("leap_inspector"))
            / "reference"
            / "ground_truth.json"
        )
    except Exception:  # noqa: BLE001
        return Path("reference/ground_truth.json")


def _load_json(path: Path) -> dict:
    with path.open(encoding="utf-8") as handle:
        return json.load(handle)


def _group_towers(insulators: list[dict]) -> dict[str, dict]:
    towers: dict[str, dict] = {}
    for item in insulators:
        tower_id = str(item.get("tower_id", ""))
        if not tower_id:
            continue
        tower = towers.setdefault(
            tower_id,
            {
                "id": tower_id,
                "x": float(item.get("x", math.nan)),
                "y": float(item.get("y", math.nan)),
                "items": {},
            },
        )
        number = int(item.get("number", 0))
        if number in (1, 2, 3, 4):
            tower["items"][number] = {
                "color": str(item.get("color", "")),
                "state": str(item.get("state", "")),
            }
    return towers


def _match_towers(
    detected: list[dict], reference: list[dict], max_distance: float
) -> tuple[list[tuple[int, int, float]], int, float]:
    """Ищет назначение обнаруженных опор эталонным.

    Максимизирует число пар в пределах допуска, затем минимизирует сумму
    расстояний (как в правиле дискретной оценки).
    """
    if not detected or not reference:
        return [], 0, 0.0

    distances = [
        [
            math.hypot(d["x"] - r["x"], d["y"] - r["y"])
            for r in reference
        ]
        for d in detected
    ]

    best_pairs: list[tuple[int, int, float]] = []
    best_key = (-1, 0.0)
    for assignment in itertools.product(range(-1, len(reference)), repeat=len(detected)):
        used = [index for index in assignment if index >= 0]
        if len(used) != len(set(used)):
            continue
        pairs = []
        for detected_index, reference_index in enumerate(assignment):
            if reference_index < 0:
                continue
            distance = distances[detected_index][reference_index]
            if distance <= max_distance + 1e-9:
                pairs.append((detected_index, reference_index, distance))
        key = (len(pairs), -sum(pair[2] for pair in pairs))
        if key > best_key:
            best_key = key
            best_pairs = pairs
    return best_pairs, best_key[0], -best_key[1]


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Проверка результатов миссии")
    parser.add_argument("--results", required=True, help="JSON из /api/export")
    parser.add_argument("--reference", default=None, help="ground_truth.json")
    parser.add_argument("--max-distance", type=float, default=MAX_DISTANCE)
    args, _unknown = parser.parse_known_args(argv)

    results_path = Path(args.results).expanduser()
    reference_path = (
        Path(args.reference).expanduser()
        if args.reference
        else _default_reference()
    )

    try:
        results = _load_json(results_path)
        reference = _load_json(reference_path)
    except OSError as exc:
        print(f"Не удалось открыть файл: {exc}", file=sys.stderr)
        return 2
    except json.JSONDecodeError as exc:
        print(f"Некорректный JSON: {exc}", file=sys.stderr)
        return 2

    insulators = results.get("insulators", results) if isinstance(results, dict) else results
    if not isinstance(insulators, list):
        print("В результатах нет списка insulators", file=sys.stderr)
        return 2

    detected_towers = _group_towers(insulators)
    reference_towers = reference.get("towers", [])

    # Проверка согласованности координат одной опоры.
    first_positions: dict[str, tuple[float, float]] = {}
    inconsistent = 0
    for item in insulators:
        tower_id = str(item.get("tower_id", ""))
        if tower_id not in first_positions:
            first_positions[tower_id] = (float(item["x"]), float(item["y"]))
        else:
            fx, fy = first_positions[tower_id]
            if math.hypot(float(item["x"]) - fx, float(item["y"]) - fy) > 1e-6:
                inconsistent += 1

    detected_list = list(detected_towers.values())
    pairs, _count, total_distance = _match_towers(
        detected_list, reference_towers, args.max_distance
    )
    pair_by_detected = {detected_index: reference_index for detected_index, reference_index, _ in pairs}

    print("=== Проверка результатов ===")
    print(f"Обнаружено опор: {len(detected_list)}")
    print(f"Обнаружено изоляторов: {len(insulators)}")
    print(
        f"Сопоставлено опор: {len(pairs)} "
        f"(сумма расстояний {total_distance:.3f} м)"
    )
    if inconsistent:
        print(
            f"ВНИМАНИЕ: у {inconsistent} записей координаты опоры расходятся "
            "с остальными записями этой опоры"
        )

    print("\nСопоставление опор:")
    for detected_index, reference_index, distance in pairs:
        detected = detected_list[detected_index]
        matched = reference_towers[reference_index]
        print(
            f"  {detected['id']} -> {matched['id']}: "
            f"{distance:.3f} м (допуск {args.max_distance:.2f})"
        )

    correct_insulators = 0
    total_insulators = sum(len(tower.get("insulators", [])) for tower in reference_towers)
    print("\nИзоляторы:")
    for detected_index, reference_index, _distance in pairs:
        detected = detected_list[detected_index]
        matched = reference_towers[reference_index]
        reference_items = {
            int(item["number"]): item for item in matched.get("insulators", [])
        }
        for number in (1, 2, 3, 4):
            expected = reference_items.get(number)
            actual = detected["items"].get(number)
            if expected is None:
                continue
            if actual is None:
                print(f"  {detected['id']}/{number}: пропущен")
                continue
            ok = (
                actual["color"] == expected["color"]
                and actual["state"] == expected["state"]
            )
            if ok:
                correct_insulators += 1
                print(
                    f"  {detected['id']}/{number}: {actual['color']}/"
                    f"{actual['state']} — верно"
                )
            else:
                print(
                    f"  {detected['id']}/{number}: {actual['color']}/"
                    f"{actual['state']} — ожидалось "
                    f"{expected['color']}/{expected['state']}"
                )

    tower_points = len(pairs) * TOWER_POINT
    insulator_points = correct_insulators * INSULATOR_POINT
    maximum = 3 * TOWER_POINT + total_insulators * INSULATOR_POINT

    print("\nИтог:")
    print(f"  5.2 координаты опор: {len(pairs)}/3 = {tower_points:.2f} балла")
    print(
        f"  5.3 изоляторы: {correct_insulators}/{total_insulators} = "
        f"{insulator_points:.2f} балла"
    )
    print(f"  сумма 5.2+5.3: {tower_points + insulator_points:.2f} из {maximum:.2f}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
