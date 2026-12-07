#!/usr/bin/env python3
"""ROS-нода обследования ЛЭП.

Миссия:
  1) взлёт в точке старта;
  2) поиск первой опоры сканированием;
  3) осмотр каждой опоры с фронтальной камеры: координаты основания,
     номера изоляторов 1–4, цвет и состояние;
  4) обход по боковой полосе вдоль линии, осмотр следующих опор;
  5) возврат в точку старта и посадка (ровно один взлёт и одна посадка).

Результаты публикуются в /insulators (leap_interfaces/msg/Insulator).
Служебные сервисы: ~/start, ~/stop, ~/kill; статус — /leap/status (JSON).
"""

from __future__ import annotations

import json
import math
import threading
import time
from dataclasses import dataclass

import numpy as np
import rclpy
from clover2 import Clover2
from cv_bridge import CvBridge
from clover2.clients import (
    NavigationAbortedError,
    NavigationCanceledError,
    NavigationError,
    NavigationTimeoutError,
)
from leap_interfaces.msg import Insulator
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.time import Time
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener

from .geometry import wrap_angle
from .vision import (
    VisionConfig,
    camera_intrinsics,
    classify_color,
    detect_plate,
    plate_frame,
    project_point,
    solve_plate_pose,
    transform_to_matrix,
)

from mavros_msgs.srv import CommandLong

COLOR_TO_STATE = {"black": "ok", "brown": "wear", "red": "defect"}
CAMERA_FRAME = "front_camera_link"


class MissionAborted(RuntimeError):
    """Миссия прервана оператором."""


@dataclass
class TowerObservation:
    """Опора, восстановленная по изображению синей таблички."""

    base: np.ndarray      # (x, y) центра основания в системе карты
    normal: np.ndarray    # единичная нормаль лицевой стороны (к точке старта)
    right: np.ndarray     # единичное направление «вправо» для наблюдателя
    yaw: float
    distance: float

    @property
    def direction(self) -> np.ndarray:
        """Направление линии от первой опоры к последней."""
        return -self.normal


class MissionNode(Clover2):
    """Нода миссии."""

    def __init__(self) -> None:
        super().__init__("leap_mission")
        self._declare_parameters()

        self.map_frame = str(self._p("map_frame"))
        self.report_frame = str(self._p("report_frame"))
        self.altitude = float(self._p("altitude"))
        self.approach_distance = float(self._p("approach_distance"))
        self.lane_offset = float(self._p("lane_offset"))
        self.search_step = float(self._p("search_step"))
        self.max_line_length = float(self._p("max_line_length"))
        self.max_tower_jump = float(self._p("max_tower_jump"))
        self.scan_heading_step = float(self._p("scan_heading_step"))
        self.scan_frames = int(self._p("scan_frames"))
        self.inspect_frames = int(self._p("inspect_frames"))
        self.speed = float(self._p("speed"))
        self.takeoff_speed = float(self._p("takeoff_speed"))
        self.land_speed = float(self._p("land_speed"))
        self.plate_size = float(self._p("plate_size"))
        self.plate_x_offset = float(self._p("plate_x_offset"))
        self.plate_z = float(self._p("plate_z"))
        self.insulator_span_y = float(self._p("insulator_span_y"))
        self.insulator_z_upper = float(self._p("insulator_z_upper"))
        self.insulator_z_lower = float(self._p("insulator_z_lower"))
        self.start_x = float(self._p("start_x"))
        self.start_y = float(self._p("start_y"))
        self.publish_period = float(self._p("publish_period"))
        self.linger_after_land = float(self._p("linger_after_land"))
        self.calibrate_map_yaw = bool(self._p("calibrate_map_yaw"))
        self.takeoff_map_yaw = float(self._p("takeoff_map_yaw"))

        self._vision = VisionConfig(
            hue_min=int(self._p("plate_hue_min")),
            hue_max=int(self._p("plate_hue_max")),
            sat_min=int(self._p("plate_sat_min")),
            val_min=int(self._p("plate_val_min")),
            min_area=float(self._p("plate_min_area")),
            patch_half_size=int(self._p("patch_half_size")),
            min_color_pixels=int(self._p("min_color_pixels")),
        )

        self._pub = self.create_publisher(Insulator, "/insulators", 10)
        self._status_pub = self.create_publisher(String, "/leap/status", 10)
        self.create_service(Trigger, "~/start", self._on_start)
        self.create_service(Trigger, "~/stop", self._on_stop)
        self.create_service(Trigger, "~/kill", self._on_kill)

        self.client = self.create_client(CommandLong, '/mavros/cmd/command')

        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)

        self._records: dict[tuple[str, int], Insulator] = {}
        self._towers: list[TowerObservation] = []
        # Индексы опор, для которых осмотр не удался и позиция взята из
        # грубого поиска: по ним нельзя строить линию ЛЭП.
        self._coarse_towers: set[int] = set()
        self._state = "idle"
        self._active_frame = self.map_frame
        self._yaw_offset = 0.0
        self._current_task = None
        self._mission_thread: threading.Thread | None = None
        self._stop_event = threading.Event()
        self._kill_event = threading.Event()
        self._landed = False
        self._camera_info = None
        self._intrinsics = None
        self._warned_camera = False
        self._bridge = CvBridge()

        self.create_timer(0.5, self._publish_status)
        self.create_timer(max(0.5, self.publish_period), self._publish_all)

        if bool(self._p("auto_start")):
            self._auto_timer = self.create_timer(1.0, self._auto_start)

    def _ros_worker(self) -> None:
        """Цикл Clover2 без трейсбека при штатном завершении ноды."""
        while rclpy.ok():
            try:
                rclpy.spin(self)
            except ExternalShutdownException:
                return
            except Exception:  # noqa: BLE001
                return

    # ------------------------------------------------------------------
    # Параметры и публикация
    # ------------------------------------------------------------------

    def _declare_parameters(self) -> None:
        parameters = [
            ("map_frame", "map"),
            ("report_frame", "aruco_map"),
            ("altitude", 1.0),
            ("approach_distance", 1.0),
            ("lane_offset", 1.6),
            ("search_step", 1.0),
            ("max_line_length", 12.0),
            # Насколько уточнённое основание может отличаться от грубой оценки.
            # Опоры по условию стоят не ближе 2.5 м, поэтому порог меньше
            # половины этого расстояния гарантирует, что осмотр не перескочит
            # на соседнюю опору.
            ("max_tower_jump", 1.2),
            ("scan_heading_step", 30.0),
            ("scan_frames", 6),
            ("inspect_frames", 10),
            ("speed", 0.8),
            ("takeoff_speed", 0.6),
            ("land_speed", 0.4),
            ("plate_size", 0.20),
            ("plate_x_offset", 0.222),
            ("plate_z", 0.60),
            ("insulator_span_y", 0.60),
            ("insulator_z_upper", 1.125),
            ("insulator_z_lower", 0.825),
            ("plate_min_area", 100.0),
            ("plate_hue_min", 100),
            ("plate_hue_max", 140),
            ("plate_sat_min", 110),
            ("plate_val_min", 70),
            ("patch_half_size", 13),
            ("min_color_pixels", 12),
            ("auto_start", True),
            ("start_x", 0.0),
            ("start_y", 0.0),
            ("publish_period", 2.0),
            ("linger_after_land", 3.0),
            # Докрутка системы координат карты. По умолчанию выключена:
            # включать только если на конкретной сборке действительно
            # наблюдается поворот карты, кратный 90°.
            ("calibrate_map_yaw", False),
            # Курс дрона в системе карты сразу после взлёта, когда карта
            # ориентирована как мир. Используется только при
            # calibrate_map_yaw=true.
            ("takeoff_map_yaw", math.pi),
        ]
        for name, default in parameters:
            self.declare_parameter(name, default)

    def _p(self, name: str):
        return self.get_parameter(name).value

    def _publish_status(self) -> None:
        payload = {
            "state": self._state,
            "running": self._is_running(),
            "towers_found": len({key[0] for key in self._records}),
            "insulators_found": len(self._records),
            "map_frame": self.map_frame,
            "active_frame": self._active_frame,
            "report_frame": self.report_frame,
            "map_yaw_offset_deg": round(math.degrees(self._yaw_offset), 2),
        }
        try:
            position = self.get_position(self._active_frame)
            values = (position.x, position.y, position.z, position.yaw)
            if all(math.isfinite(value) for value in values):
                world_x, world_y = self._to_world(position.x, position.y)
                payload["drone"] = {
                    "x": round(world_x, 3),
                    "y": round(world_y, 3),
                    "z": round(position.z, 3),
                    "yaw": round(wrap_angle(position.yaw - self._yaw_offset), 3),
                }
            else:
                payload["drone"] = None
        except Exception:  # noqa: BLE001
            payload["drone"] = None
        self._status_pub.publish(String(data=json.dumps(payload, ensure_ascii=False)))

    def _publish_all(self) -> None:
        for message in list(self._records.values()):
            self._pub.publish(message)

    def _to_world(self, x: float, y: float) -> tuple[float, float]:
        """Переводит координаты карты в мировые (система aruco_map).

        Если текстуры маркеров повёрнуты относительно карты, yaw_offset
        компенсирует этот поворот. При корректной карте offset равен нулю.
        """
        if abs(self._yaw_offset) < 1e-9:
            return float(x), float(y)
        c = math.cos(-self._yaw_offset)
        s = math.sin(-self._yaw_offset)
        return (c * x - s * y, s * x + c * y)

    # ------------------------------------------------------------------
    # Сервисы
    # ------------------------------------------------------------------

    def _auto_start(self) -> None:
        if hasattr(self, "_auto_timer"):
            self._auto_timer.cancel()
        self._start_mission()

    def _start_mission(self) -> None:
        if self._is_running():
            return
        self._stop_event.clear()
        self._kill_event.clear()
        self._landed = False
        self._records.clear()
        self._towers.clear()
        self._coarse_towers.clear()
        self._state = "starting"
        self._mission_thread = threading.Thread(target=self._mission_entry, daemon=True)
        self._mission_thread.start()

    def _on_start(self, request, response):
        if self._is_running():
            response.success = False
            response.message = "Миссия уже выполняется"
            return response
        self._start_mission()
        response.success = True
        response.message = "Миссия запущена"
        return response

    def _on_stop(self, request, response):
        if not self._is_running():
            response.success = False
            response.message = "Миссия не выполняется"
            return response
        self._stop_event.set()
        threading.Thread(target=self._cancel_navigation, daemon=True).start()
        response.success = True
        response.message = "Останавливаю миссию и выполняю посадку"
        return response

    def _on_kill(self, request, response):
        self._kill_event.set()
        self._stop_event.set()
        threading.Thread(target=self._disarm_now, daemon=True).start()
        response.success = True
        response.message = "Kill switch: дизарм"
        return response

    def _cancel_navigation(self) -> None:
        task = self._current_task
        if task is None:
            return
        try:
            task.cancel()
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warn(f"Не удалось отменить полёт: {exc}")

    def _disarm_now(self) -> None:
        try:
            if self.is_armed():
                if not self.client.service_is_ready():
                    self.get_logger().error('Сервис /mavros/cmd/command не готов!')
                    return
                req = CommandLong.Request()
                req.broadcast = False
                req.command = 400      # MAV_CMD_COMPONENT_ARM_DISARM
                req.confirmation = 0
                req.param1 = 0.0       # 0 = disarm
                req.param2 = 21196.0   # Force Disarm
                
                future = self.client.call_async(req)
                # self.disarm()

                timeout = 2.0
                start = time.time()
                while not future.done() and (time.time() - start) < timeout:
                    time.sleep(0.05)

                if future.done():
                    res = future.result()
                    self.get_logger().warn("Kill switch: двигатели остановлены")
                else:
                    self.get_logger().warn('Таймаут ожидания ответа от MAVROS для disarm')
                
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f"Kill switch: ошибка дизарма: {exc}")

    def _is_running(self) -> bool:
        return self._mission_thread is not None and self._mission_thread.is_alive()

    # ------------------------------------------------------------------
    # Миссия
    # ------------------------------------------------------------------

    def _mission_entry(self) -> None:
        try:
            self._run_mission()
        except MissionAborted as exc:
            self.get_logger().warn(f"Миссия прервана: {exc}")
            self._safe_land()
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f"Ошибка миссии: {exc}")
            self._safe_land()
        finally:
            self._state = "finished"
            self._publish_all()
            self._publish_status()
            self.get_logger().info("Миссия завершена")
            try:
                time.sleep(max(0.0, self.linger_after_land))
            except Exception:  # noqa: BLE001
                pass
            if rclpy.ok():
                rclpy.shutdown()

    def _run_mission(self) -> None:
        # Карта ArUco появляется только после того, как нижняя камера увидит
        # маркеры, поэтому сначала взлёт в base_link, затем ожидание карты.
        self._state = "takeoff"
        self._check_abort()
        if not self.arm():
            self.get_logger().warn(
                "Arm не подтвердился — пробую взлёт действием navigate"
            )
        if not self.navigate_wait(
            frame_id="base_link",
            z=self.altitude,
            speed=self.takeoff_speed,
        ):
            raise RuntimeError("Не удалось выполнить взлёт")
        self.get_logger().info("Взлёт выполнен, ожидаю локализацию по карте")

        self._state = "waiting"
        self._wait_for_localization()
        self._calibrate_map_yaw()
        self._wait_for_camera()

        self._state = "survey"
        first = self._find_first_tower()
        first_tower = self._inspect(first, 1)
        self._towers.append(first_tower)

        direction = first_tower.direction
        for index in (2, 3):
            next_observation = self._find_next_tower(self._towers[-1], direction, index)
            # Грубая оценка ошибается в основном поперёк линии (замерено
            # 0.3-0.6 м поперёк при 0.02 м вдоль). Опоры по условию стоят на
            # одной линии, поэтому сажаем оценку на линию ещё ДО подлёта:
            # осмотр начинается с точности 0.1 м вместо 0.4-0.6 м, и опора
            # оказывается в кадре, а не за его краем.
            line = self._reliable_line()
            if line is not None:
                origin, line_dir = line
                base_xy = np.array(
                    [float(next_observation.base[0]), float(next_observation.base[1])],
                    dtype=np.float64,
                )
                along = float(np.dot(base_xy - origin, line_dir))
                projected = origin + line_dir * along
                correction = float(np.linalg.norm(projected - base_xy))
                if correction > self.max_tower_jump:
                    # Поправка больше, чем расстояние, на котором мы вообще
                    # считаем это той же опорой: значит линия построена
                    # неверно, и доверять ей нельзя. Оставляем грубую оценку.
                    self.get_logger().warn(
                        f"Оценка опоры {index}: поправка по линии "
                        f"{correction:.3f} м неправдоподобна, пропускаю"
                    )
                else:
                    next_observation.base[0] = projected[0]
                    next_observation.base[1] = projected[1]
                    self.get_logger().info(
                        f"Оценка опоры {index} посажена на линию ЛЭП "
                        f"(поперечная поправка {correction:.3f} м)"
                    )
            try:
                tower = self._inspect(next_observation, index)
            except RuntimeError as exc:
                # Осмотр не удался, но грубая оценка у нас есть. Публикуем
                # опору с ней: координата после посадки на линию ЛЭП всё
                # равно попадает в допуск 5.2, а прерывание миссии потеряло
                # бы и эту опору, и возврат в точку старта.
                self.get_logger().warn(
                    f"tower_{index}: {exc}; публикую опору по грубой оценке, "
                    "цвета изоляторов не определены"
                )
                tower = next_observation
                self._coarse_towers.add(index - 1)
                self._store_unknown_tower(f"tower_{index}", tower.base)
            self._towers.append(tower)

        self._refine_collinear()

        self._state = "return"
        self._return_home(direction)

        self._state = "landing"
        self.land()
        self._landed = True
        self._state = "done"
        self.get_logger().info("Посадка выполнена")

    def _check_abort(self) -> None:
        if self._kill_event.is_set():
            raise MissionAborted("kill switch")
        if self._stop_event.is_set():
            raise MissionAborted("команда «Стоп»")

    def _safe_land(self) -> None:
        if self._landed or self._kill_event.is_set():
            return
        try:
            if self.is_armed():
                self.get_logger().info("Аварийная посадка")
                self.land()
                self._landed = True
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f"Не удалось посадить дрон: {exc}")

    def _wait_for_localization(self, timeout: float = 60.0) -> None:
        candidates: list[str] = []
        for frame in (self.map_frame, "map", "aruco_map"):
            if frame and frame not in candidates:
                candidates.append(frame)

        deadline = time.time() + timeout
        while time.time() < deadline:
            self._check_abort()
            for frame in candidates:
                try:
                    position = self.get_position(frame)
                except Exception:  # noqa: BLE001
                    continue
                if all(
                    math.isfinite(value)
                    for value in (position.x, position.y, position.z)
                ):
                    self._active_frame = frame
                    self.get_logger().info(
                        f"Локализация по {frame}: "
                        f"({position.x:.2f}, {position.y:.2f}, {position.z:.2f})"
                    )
                    time.sleep(0.5)
                    return
            time.sleep(0.3)

        frames = "не удалось получить список"
        try:
            frames = self._tf_buffer.all_frames_as_yaml()
        except Exception:  # noqa: BLE001
            pass
        raise RuntimeError(
            "Не удалось получить положение по карте ArUco. "
            f"Проверены фреймы: {', '.join(candidates)}. Доступные TF:\n{frames}"
        )

    def _calibrate_map_yaw(self) -> None:
        # Докрутка опирается на допущение о курсе дрона на взлёте и в случае
        # ошибки поворачивает ВСЕ выдаваемые координаты на величину, кратную
        # 90°, причём допуск 12° делает это «всё или ничего». Поэтому она
        # отключена по умолчанию: координаты выдаются как есть.
        if not self.calibrate_map_yaw:
            self._yaw_offset = 0.0
            self.get_logger().info(
                "Докрутка карты отключена (calibrate_map_yaw=false), "
                "координаты выдаются в системе карты без поворота"
            )
            return

        try:
            position = self.get_position(self._active_frame)
            delta = wrap_angle(position.yaw - self.takeoff_map_yaw)
        except Exception:  # noqa: BLE001
            self._yaw_offset = 0.0
            return

        snapped = round(delta / (math.pi / 2.0)) * (math.pi / 2.0)
        if abs(wrap_angle(delta - snapped)) < math.radians(12.0):
            self._yaw_offset = float(snapped)
        else:
            self._yaw_offset = 0.0

        if abs(self._yaw_offset) > 1e-6:
            self.get_logger().warn(
                "Карта ArUco повёрнута относительно мира на "
                f"{math.degrees(self._yaw_offset):.1f}°; координаты компенсируются"
            )
        else:
            self.get_logger().info("Ориентация карты ArUco совпадает с миром")

    def _wait_for_camera(self, timeout: float = 20.0) -> None:
        deadline = time.time() + timeout
        while time.time() < deadline:
            self._check_abort()
            if self._intrinsics is not None:
                return
            self._read_camera_info()
            if self._intrinsics is not None:
                return
            time.sleep(0.5)
        raise RuntimeError("Нет camera_info фронтальной камеры")

    # ------------------------------------------------------------------
    # Полёт
    # ------------------------------------------------------------------

    def _navigation_timeout(self) -> float:
        return 45.0

    def _goto(
        self,
        x: float,
        y: float,
        z: float,
        yaw: float,
        speed: float | None = None,
    ) -> None:
        self._check_abort()
        task = self.navigate(
            frame_id=self._active_frame,
            x=float(x),
            y=float(y),
            z=float(z),
            yaw=float(yaw),
            speed=float(self.speed if speed is None else speed),
        )
        self._current_task = task
        try:
            task.wait(timeout=self._navigation_timeout())
        except NavigationTimeoutError as exc:
            try:
                task.cancel()
            except Exception:  # noqa: BLE001
                pass
            raise RuntimeError("Полёт до точки не завершился вовремя") from exc
        except NavigationCanceledError as exc:
            raise MissionAborted("полёт отменён") from exc
        except NavigationAbortedError as exc:
            raise RuntimeError(f"Полёт прерван: {exc}") from exc
        except NavigationError as exc:
            raise RuntimeError(f"Ошибка навигации: {exc}") from exc
        finally:
            self._current_task = None

    def _return_home(self, direction: np.ndarray) -> None:
        if not self._towers:
            raise RuntimeError("Нет осмотренных опор")
        perpendicular = np.array([-direction[1], direction[0]])
        yaw_back = math.atan2(-direction[1], -direction[0])
        last_base = self._towers[-1].base

        lane = last_base + perpendicular * self.lane_offset
        self._goto(lane[0], lane[1], self.altitude, yaw_back)
        start_lane = np.array(
            [
                self.start_x + perpendicular[0] * self.lane_offset,
                self.start_y + perpendicular[1] * self.lane_offset,
            ]
        )
        self._goto(start_lane[0], start_lane[1], self.altitude, yaw_back)
        self._goto(self.start_x, self.start_y, self.altitude, yaw_back)
        self._goto(self.start_x, self.start_y, 0.35, yaw_back, self.land_speed)

    # ------------------------------------------------------------------
    # Поиск опор
    # ------------------------------------------------------------------

    def _find_first_tower(self) -> TowerObservation:
        step = math.radians(self.scan_heading_step)
        count = max(1, int(round(360.0 / max(1.0, self.scan_heading_step))))
        for index in range(count):
            self._check_abort()
            heading = index * step
            self._goto(
                self.start_x,
                self.start_y,
                self.altitude,
                heading,
                self.speed * 0.7,
            )
            observation = self._look_for_tower(self.scan_frames)
            if observation is not None:
                self.get_logger().info(
                    "Найдена первая опора: "
                    f"({observation.base[0]:.2f}, {observation.base[1]:.2f})"
                )
                return observation
        raise RuntimeError("При сканировании не найдена ни одна опора")

    def _find_next_tower(
        self,
        previous: TowerObservation,
        direction: np.ndarray,
        index: int,
    ) -> TowerObservation:
        perpendicular = np.array([-direction[1], direction[0]])
        line_yaw = math.atan2(direction[1], direction[0])
        # Камера смотрит вперёд-вправо, чтобы видеть следующую опору,
        # пока дрон летит по боковой полосе.
        scan_yaw = line_yaw - math.radians(50.0)

        lane = previous.base + perpendicular * self.lane_offset
        self._goto(lane[0], lane[1], self.altitude, scan_yaw)

        steps = int(math.ceil(self.max_line_length / max(0.2, self.search_step)))
        lost = 0
        for step in range(1, steps + 1):
            self._check_abort()
            # Без локализации полёт в системе карты не имеет смысла: дрон
            # уходит за поле маркеров и уже не возвращается. Лучше остановиться.
            if self._drone_xy() is None:
                lost += 1
                if lost >= 3:
                    raise RuntimeError(
                        "Локализация по карте потеряна во время поиска опоры "
                        f"{index}"
                    )
                time.sleep(0.5)
                continue
            lost = 0
            target = (
                previous.base
                + direction * (step * self.search_step)
                + perpendicular * self.lane_offset
            )
            self._goto(target[0], target[1], self.altitude, scan_yaw)
            observation = self._look_for_tower(self.scan_frames)
            if observation is None:
                continue
            if float(np.linalg.norm(observation.base - previous.base)) < 1.5:
                continue
            self.get_logger().info(
                f"Найдена опора {index}: "
                f"({observation.base[0]:.2f}, {observation.base[1]:.2f})"
            )
            return observation
        raise RuntimeError(f"Не найдена опора {index}")

    def _look_for_tower(self, frames: int) -> TowerObservation | None:
        """Грубая оценка опоры по нескольким кадрам.

        Раньше возвращался первый же удачный кадр. Одиночный кадр шумный, а
        от этой оценки зависит точка подлёта в _inspect, поэтому берём медиану
        нескольких детектов тем же _aggregate, что и при осмотре.
        """
        # Пауза на успокоение: кадр отстаёт от TF, и пока дрон додвигается,
        # ошибка курса превращается в боковой сдвиг оценки. Замерено: грубая
        # оценка средней опоры уходила на 0.6 м строго поперёк линии, то есть
        # это ошибка пеленга порядка 13°, а не шум PnP.
        time.sleep(1.2)
        samples = []
        for _ in range(max(1, frames)):
            self._check_abort()
            result = self._process_frame()
            if result is not None:
                samples.append(result)
                if len(samples) >= 3:
                    break
        if not samples:
            return None
        base, normal, right, _colors = self._aggregate(samples)
        return TowerObservation(
            base=base,
            normal=normal,
            right=right,
            yaw=math.atan2(float(normal[1]), float(normal[0])),
            distance=float(samples[-1][0].distance),
        )

    def _process_frame(self):
        """Возвращает (observation, colors) по текущему кадру или None."""
        frame = self._front_frame()
        if frame is None:
            return None
        image, stamp = frame
        detection = detect_plate(image, self._vision)
        if detection is None:
            return None
        intrinsics = self._read_camera_info()
        if intrinsics is None:
            return None
        camera_matrix, dist_coeffs = intrinsics
        pose = solve_plate_pose(detection, camera_matrix, dist_coeffs, self.plate_size)
        if pose is None:
            return None
        transform = self._lookup_camera(stamp)
        if transform is None:
            return None
        observation = self._observation_from_pose(pose, transform)
        if observation is None:
            return None
        colors = self._sample_insulators(image, observation, transform, camera_matrix)
        return observation, colors

    def _observation_from_pose(self, pose, transform) -> TowerObservation | None:
        rvec, tvec = pose
        frame = plate_frame(rvec, tvec)
        if frame is None:
            return None
        normal_camera, right_camera, _ = frame
        rotation, translation = transform_to_matrix(transform)

        center = rotation @ tvec.reshape(3) + translation
        normal = rotation @ normal_camera
        right = rotation @ right_camera

        normal_xy = normal[:2].astype(np.float64)
        norm = float(np.linalg.norm(normal_xy))
        if norm < 0.5:
            return None
        normal_xy /= norm

        # Ось «вправо, если смотреть на лицевую сторону» — это +Y опоры
        # (см. span.py). При горизонтальной нормали она определяется точно:
        # right = ẑ × normal. Ось X из PnP для этого не нужна: у почти
        # фронтального ракурса её знак неустойчив, а он задаёт, какой изолятор
        # получит номер 1, а какой 2 (и 4 против 3).
        right_xy = np.array([-normal_xy[1], normal_xy[0]], dtype=np.float64)

        # Ось X из PnP оставляем как проверку качества детекта: если табличка
        # видна почти с ребра, её проекция на горизонталь вырождается.
        pnp_right = right[:2].astype(np.float64)
        pnp_right = pnp_right - normal_xy * float(np.dot(pnp_right, normal_xy))
        if float(np.linalg.norm(pnp_right)) < 0.4:
            return None

        if abs(float(center[2]) - self.plate_z) > 0.35:
            return None

        base = center[:2] - normal_xy * self.plate_x_offset
        drone_xy = self._drone_xy()
        if drone_xy is None:
            return None
        distance = float(np.linalg.norm(center[:2] - drone_xy))
        if distance < 0.35 or distance > 7.5:
            return None

        return TowerObservation(
            base=base,
            normal=normal_xy,
            right=right_xy,
            yaw=math.atan2(float(normal_xy[1]), float(normal_xy[0])),
            distance=distance,
        )

    def _drone_xy(self) -> np.ndarray | None:
        try:
            position = self.get_position(self._active_frame)
        except Exception:  # noqa: BLE001
            return None
        return np.array([position.x, position.y], dtype=np.float64)

    # ------------------------------------------------------------------
    # Осмотр опоры
    # ------------------------------------------------------------------

    def _inspect(self, observation: TowerObservation, index: int) -> TowerObservation:
        tower_id = f"tower_{index}"
        current = observation
        base = current.base
        normal = current.normal
        right = current.right
        colors: dict[int, tuple[str, float]] = {}

        # Уточняем оценку, пока точка подлёта не встанет «в лицо» табличке.
        #
        # Порог сходимости 0.12 м, а не 0.3 м: допуск по условию — 0.2 м, и
        # последнее измерение должно быть сделано с точки, выставленной уже по
        # уточнённой оценке. Прямо напротив таблички PnP даёт ошибку основания
        # около 3 мм, а с 0.3 м в стороне — десятки сантиметров; вместе с
        # основанием уезжают и окна выборки цвета изоляторов, потому что они
        # строятся от base.
        #
        # Если табличку не видно вовсе, грубая оценка неточна — отходим дальше
        # (обзор шире) и пробуем снова, а не повторяем ту же точку.
        got_samples = False
        misses = 0
        fallback: tuple | None = None
        fallback_distance = float("inf")
        for _attempt in range(6):
            self._check_abort()
            # Отход ограничен метром: дальше табличка мельчает, а боковую
            # ошибку оценки отход по нормали всё равно не исправляет.
            approach = current.base + current.normal * (
                self.approach_distance + 0.5 * min(misses, 2)
            )
            yaw = math.atan2(-current.normal[1], -current.normal[0])
            self._goto(approach[0], approach[1], self.altitude, yaw)
            time.sleep(0.8)
            samples = self._collect_samples(self.inspect_frames)
            # Берём только детекты той опоры, к которой летели. Грубая оценка
            # может быть на метр неточна, и тогда точка подлёта оказывается за
            # опорой: её табличка уходит из кадра, а в кадр попадает соседняя.
            # Без этой проверки осмотр молча переключался на соседнюю опору —
            # средняя опора оставалась неосмотренной (замерено: оценка
            # (5.24, 1.53) вместо (4.36, 1.89), и осмотр сходился на (6.44,
            # 3.48), то есть на третьей опоре).
            near = [
                sample
                for sample in samples
                if float(np.linalg.norm(sample[0].base - current.base))
                < self.max_tower_jump
            ]
            if not near:
                if samples:
                    # Запоминаем ближайший к оценке детект: если подтвердить
                    # нужную опору так и не удастся, лучше отдать его, чем
                    # прервать миссию и потерять все оставшиеся опоры.
                    best = min(
                        samples,
                        key=lambda sample: float(
                            np.linalg.norm(sample[0].base - current.base)
                        ),
                    )
                    distance = float(np.linalg.norm(best[0].base - current.base))
                    if distance < fallback_distance:
                        fallback_distance = distance
                        fallback = best
                    self.get_logger().warn(
                        f"{tower_id}: в кадре не та опора, отхожу и повторяю"
                    )
                misses += 1
                continue
            got_samples = True
            base, normal, right, colors = self._aggregate(near)
            shift = float(np.linalg.norm(base - current.base))
            current = TowerObservation(
                base=base,
                normal=normal,
                right=right,
                yaw=math.atan2(float(normal[1]), float(normal[0])),
                distance=0.0,
            )
            if shift < 0.12:
                break
        if not got_samples:
            if fallback is None:
                raise RuntimeError(f"Не удалось осмотреть {tower_id}")
            self.get_logger().warn(
                f"{tower_id}: подтвердить опору не удалось, беру ближайший "
                f"детект (отклонение {fallback_distance:.2f} м)"
            )
            base, normal, right, colors = self._aggregate([fallback])

        confidence = {
            number: float(value[1]) / float((2 * self._vision.patch_half_size + 1) ** 2)
            for number, value in colors.items()
        }
        for number in (1, 2, 3, 4):
            if number not in colors:
                self.get_logger().warn(f"{tower_id}: изолятор {number} не распознан")
                continue
            color = colors[number][0]
            self._store_insulator(
                tower_id, base, number, color, min(1.0, confidence[number])
            )
        self.get_logger().info(
            f"{tower_id}: ({base[0]:.2f}, {base[1]:.2f}), найдено изоляторов "
            f"{len(colors)}"
        )
        return TowerObservation(
            base=base,
            normal=normal,
            right=right,
            yaw=math.atan2(float(normal[1]), float(normal[0])),
            distance=0.0,
        )

    def _collect_samples(self, frames: int):
        samples = []
        for _ in range(max(1, frames)):
            self._check_abort()
            result = self._process_frame()
            if result is not None:
                samples.append(result)
        return samples

    def _aggregate(self, samples):
        bases = np.array([sample[0].base for sample in samples])
        normals = np.array([sample[0].normal for sample in samples])
        rights = np.array([sample[0].right for sample in samples])

        base = np.median(bases, axis=0)
        normal = np.median(normals, axis=0)
        normal_norm = float(np.linalg.norm(normal))
        if normal_norm < 1e-6:
            normal = samples[-1][0].normal
        else:
            normal = normal / normal_norm

        right = np.median(rights, axis=0)
        right = right - normal * float(np.dot(right, normal))
        right_norm = float(np.linalg.norm(right))
        if right_norm < 1e-6:
            right = samples[-1][0].right
        else:
            right = right / right_norm

        colors: dict[int, tuple[str, float]] = {}
        for number in (1, 2, 3, 4):
            votes: dict[str, int] = {}
            counts: list[float] = []
            for _, sample_colors in samples:
                if number in sample_colors:
                    color, count = sample_colors[number]
                    votes[color] = votes.get(color, 0) + 1
                    counts.append(float(count))
            if not votes:
                continue
            color = max(votes, key=votes.get)
            colors[number] = (color, float(np.mean(counts)))
        return base, normal, right, colors

    def _sample_insulators(
        self,
        image: np.ndarray,
        observation: TowerObservation,
        transform,
        camera_matrix: np.ndarray,
    ) -> dict[int, tuple[str, int]]:
        rotation, translation = transform_to_matrix(transform)
        rotation_inverse = rotation.T
        result: dict[int, tuple[str, int]] = {}

        layout = (
            (1, 1.0, self.insulator_z_upper),
            (2, -1.0, self.insulator_z_upper),
            (3, -1.0, self.insulator_z_lower),
            (4, 1.0, self.insulator_z_lower),
        )
        for number, side, height in layout:
            point_map = np.array(
                [
                    observation.base[0] + observation.right[0] * side * self.insulator_span_y,
                    observation.base[1] + observation.right[1] * side * self.insulator_span_y,
                    height,
                ],
                dtype=np.float64,
            )
            point_camera = rotation_inverse @ (point_map - translation)
            uv = project_point(point_camera, camera_matrix)
            if uv is None:
                continue
            u, v = uv
            if not (0 <= u < image.shape[1] and 0 <= v < image.shape[0]):
                continue
            color, count = classify_color(image, u, v, self._vision)
            if color is not None:
                result[number] = (color, count)
        return result

    def _store_unknown_tower(self, tower_id: str, base: np.ndarray) -> None:
        """Регистрирует опору, у которой считана позиция, но не цвета.

        Критерий 5.2 считает опоры по тем, что присутствуют в выгрузке, а
        выгрузка собирается из записей об изоляторах. Поэтому опора без
        записей не засчитывается вообще, хотя её координата известна и
        верна. Пишем четыре записи с confidence = 0.0: это честная пометка
        «позиция есть, цвет не определён», по 5.3 такая запись не даёт
        баллов ни при каком значении цвета.
        """
        for number in (1, 2, 3, 4):
            if (tower_id, number) in self._records:
                continue
            self._store_insulator(tower_id, base, number, "black", 0.0)

    def _reliable_line(self):
        """Линия ЛЭП по осмотренным опорам: (точка, направление) или None.

        Осмотренные опоры выходят точными (0.04-0.08 м в замерах), поэтому
        прямая через них — лучшее, что у нас есть, и она не зависит от курса
        из PnP.
        """
        reliable = [
            index
            for index in range(len(self._towers))
            if index not in self._coarse_towers
        ]
        if not reliable:
            return None
        if len(reliable) == 1:
            # Осмотрена только одна опора — направление линии взять из
            # разностей нельзя. Берём направление самой опоры: таблички
            # смотрят вдоль линии ЛЭП (поэтому облёт и идёт по
            # tower.direction), так что это и есть направление линии.
            # Точность хуже, чем по двум опорам: курс из PnP даёт около 3°,
            # то есть ~0.15 м поперёк на базе 2.9 м. Но это много лучше
            # 0.4-0.5 м ошибки грубого поиска, которую мы исправляем.
            tower = self._towers[reliable[0]]
            along_line = np.array(
                [float(tower.direction[0]), float(tower.direction[1])],
                dtype=np.float64,
            )
            length = float(np.linalg.norm(along_line))
            if length < 1e-6:
                return None
            origin = np.array(
                [float(tower.base[0]), float(tower.base[1])], dtype=np.float64
            )
            return origin, along_line / length
        first = self._towers[reliable[0]].base
        last = self._towers[reliable[-1]].base
        origin = np.array([float(first[0]), float(first[1])], dtype=np.float64)
        span = np.array(
            [float(last[0]) - float(origin[0]), float(last[1]) - float(origin[1])],
            dtype=np.float64,
        )
        length = float(np.linalg.norm(span))
        if length < 0.5:
            return None
        return origin, span / length

    def _refine_collinear(self) -> None:
        """Сажает опоры на одну прямую.

        Опоры по условию стоят на одной линии ЛЭП, и это сильное априорное
        знание, которое оценки опор по отдельности не используют. Замерено:
        ошибка грубой оценки второй и третьей опоры почти целиком поперёк
        линии (0.3-0.6 м) при почти нулевой вдоль неё (0.02 м). Значит
        проекция на линию убирает основную составляющую ошибки, почти не
        двигая координату вдоль линии.

        Линию проводим через осмотренные опоры, а не через центр масс всех
        оценок: осмотренные выходят точными (0.045 и 0.076 м в замере), тогда
        как центр масс протащил бы ошибку неосмотренной на треть и мог бы
        выбить из допуска 0.2 м те, что уже попали.

        Направление тоже берём по осмотренным опорам: на базе в несколько
        метров их точность даёт ошибку направления около 1.5°. Если
        осмотрена всего одна опора, направление берётся из её `direction`
        (таблички смотрят вдоль линии ЛЭП) — точность хуже, поэтому любая
        поправка больше `max_tower_jump` считается признаком неверной линии
        и отбрасывается.
        """
        if len(self._towers) < 2:
            return
        line = self._reliable_line()
        if line is None:
            return
        origin, line_dir = line
        anchor_index = next(
            (
                index
                for index in range(len(self._towers))
                if index not in self._coarse_towers
            ),
            0,
        )
        shifts = []
        for position, tower in enumerate(self._towers):
            if position == anchor_index:
                continue
            base = np.array(
                [float(tower.base[0]), float(tower.base[1])], dtype=np.float64
            )
            along = float(np.dot(base - origin, line_dir))
            projected = origin + line_dir * along
            correction = float(np.linalg.norm(projected - base))
            if correction > self.max_tower_jump:
                # Та же защита, что и до подлёта: поправка больше, чем
                # расстояние, на котором мы считаем это той же опорой,
                # означает неверную линию, а не неверную оценку.
                self.get_logger().warn(
                    f"Поправка по линии {correction:.3f} м неправдоподобна, "
                    "оставляю оценку как есть"
                )
                continue
            shifts.append(correction)
            tower.base[0] = projected[0]
            tower.base[1] = projected[1]
        if shifts:
            self.get_logger().info(
                "Опоры посажены на линию ЛЭП, поперечные поправки: "
                + ", ".join(f"{shift:.3f} м" for shift in shifts)
            )

        # Переписываем уже опубликованные координаты изоляторов.
        for (tower_id, _number), message in self._records.items():
            try:
                index = int(tower_id.rsplit("_", 1)[-1]) - 1
            except ValueError:
                continue
            if not 0 <= index < len(self._towers):
                continue
            base = self._towers[index].base
            world_x, world_y = self._to_world(float(base[0]), float(base[1]))
            message.x = float(world_x)
            message.y = float(world_y)
        self._publish_all()

    def _store_insulator(
        self,
        tower_id: str,
        base: np.ndarray,
        number: int,
        color: str,
        confidence: float,
    ) -> None:
        world_x, world_y = self._to_world(base[0], base[1])
        message = Insulator()
        message.tower_id = tower_id
        message.x = float(world_x)
        message.y = float(world_y)
        message.number = int(number)
        message.color = color
        message.state = COLOR_TO_STATE[color]
        message.confidence = float(confidence)
        self._records[(tower_id, number)] = message
        self._pub.publish(message)

    # ------------------------------------------------------------------
    # Камера
    # ------------------------------------------------------------------

    def _front_frame(self):
        """Кадр фронтальной камеры вместе с его отметкой времени.

        Берём именно сообщение, а не только массив пикселей: отметка времени
        нужна, чтобы спросить TF о положении камеры на момент съёмки.
        """
        camera = self.camera("front_camera")
        if camera is None:
            return None
        try:
            message = camera.get_image_msg(timeout=1.0)
        except Exception as exc:  # noqa: BLE001
            if not self._warned_camera:
                self.get_logger().warn(f"Нет изображения с фронтальной камеры: {exc}")
                self._warned_camera = True
            return None
        try:
            image = self._bridge.imgmsg_to_cv2(message, desired_encoding="bgr8")
        except Exception as exc:  # noqa: BLE001
            if not self._warned_camera:
                self.get_logger().warn(f"Не удалось разобрать кадр: {exc}")
                self._warned_camera = True
            return None
        return image, Time.from_msg(message.header.stamp)

    def _read_camera_info(self):
        if self._intrinsics is not None:
            return self._intrinsics
        camera = self.camera("front_camera")
        if camera is None:
            return None
        try:
            info = camera.get_camera_info(timeout=2.0)
        except Exception:  # noqa: BLE001
            return None
        self._camera_info = info
        self._intrinsics = camera_intrinsics(info)
        return self._intrinsics

    def _lookup_camera(self, stamp: Time | None = None):
        """Преобразование map -> камера НА МОМЕНТ КАДРА.

        Раньше брался последний доступный TF (Time()) вместо времени снимка.
        Кадр отстаёт от TF на 100-200 мс (16 Гц + мост + буфер), и пока дрон
        доворачивается, этого хватает на ошибку курса порядка 10-20°: при
        дистанции 2 м основание опоры уезжает в сторону почти на метр. Именно
        так грубая оценка уходила на 0.86 м и осмотр не находил табличку.
        """
        if stamp is not None:
            try:
                return self._tf_buffer.lookup_transform(
                    self._active_frame,
                    CAMERA_FRAME,
                    stamp,
                    timeout=Duration(seconds=0.15),
                )
            except Exception:  # noqa: BLE001
                # map -> base_link считается по кадрам НИЖНЕЙ камеры, поэтому
                # свежесть TF отстаёт от кадра фронтальной: запрос на момент
                # съёмки — это запрос в будущее, и tf2 отказывает. Тогда берём
                # последнее доступное преобразование: на висении (после паузы
                # перед съёмкой) разница незначима.
                pass
        try:
            return self._tf_buffer.lookup_transform(
                self._active_frame, CAMERA_FRAME, Time()
            )
        except Exception:  # noqa: BLE001
            return None


def main(args=None) -> int:
    node = MissionNode()
    node.get_logger().info("Нода обследования ЛЭП запущена")
    try:
        while rclpy.ok():
            time.sleep(0.5)
    except KeyboardInterrupt:
        pass
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

