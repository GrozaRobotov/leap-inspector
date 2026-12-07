#!/usr/bin/env python3
"""Веб-приложение оператора: кнопки миссии, 2D-карта и список изоляторов.

Сервер подписывается на /insulators и /leap/status, запускает и останавливает
ROS-ноду миссии, раздаёт статические файлы из share/leap_inspector/web.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import signal
import subprocess
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlparse

import rclpy
from ament_index_python.packages import get_package_share_directory
from clover2_nav_msgs.msg import State
from leap_interfaces.msg import Insulator
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener

MISSION_SERVICE_STOP = "/leap_mission/stop"
MISSION_SERVICE_KILL = "/leap_mission/kill"


class WebNode(Node):
    """Нода веб-сервера."""

    def __init__(self, share_dir: Path, params_file: Path) -> None:
        super().__init__("leap_web")
        self._share_dir = share_dir
        self._params_file = params_file
        self._lock = threading.Lock()
        self._insulators: dict[tuple[str, int], dict] = {}
        self._status: dict = {"state": "idle", "running": False, "drone": None}
        self._fcu: dict = {"armed": False, "mode": ""}
        self._process: subprocess.Popen | None = None
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)

        self.create_subscription(Insulator, "/insulators", self._on_insulator, 10)
        self.create_subscription(String, "/leap/status", self._on_status, 10)
        self.create_subscription(State, "/fcu_bridge/state", self._on_fcu, 10)

    # ------------------------------------------------------------------
    # Подписки
    # ------------------------------------------------------------------

    def _on_insulator(self, message: Insulator) -> None:
        item = {
            "tower_id": message.tower_id,
            "x": float(message.x),
            "y": float(message.y),
            "number": int(message.number),
            "color": message.color,
            "state": message.state,
            "confidence": float(message.confidence),
        }
        with self._lock:
            self._insulators[(item["tower_id"], item["number"])] = item

    def _on_status(self, message: String) -> None:
        try:
            payload = json.loads(message.data)
        except json.JSONDecodeError:
            return
        if not isinstance(payload, dict):
            return
        with self._lock:
            self._status.update(payload)

    def _on_fcu(self, message: State) -> None:
        with self._lock:
            self._fcu = {
                "armed": bool(message.is_armed),
                "mode": str(message.mode),
            }

    # ------------------------------------------------------------------
    # Управление миссией
    # ------------------------------------------------------------------

    def _process_running_locked(self) -> bool:
        return self._process is not None and self._process.poll() is None

    def start_mission(self) -> tuple[bool, str]:
        with self._lock:
            if self._process_running_locked():
                return False, "Миссия уже запущена"
            command = [
                "ros2",
                "run",
                "leap_inspector",
                "mission",
                "--ros-args",
                "--params-file",
                str(self._params_file),
            ]
            try:
                self._process = subprocess.Popen(command, env=os.environ.copy())
            except Exception as exc:  # noqa: BLE001
                return False, f"Не удалось запустить ноду: {exc}"
            self._insulators.clear()
            self._status = {"state": "starting", "drone": None}
        return True, "Миссия запущена"

    def stop_mission(self) -> tuple[bool, str]:
        if not self._process_running():
            return False, "Миссия не выполняется"
        return self._call_trigger(MISSION_SERVICE_STOP)

    def kill_mission(self) -> tuple[bool, str]:
        ok, message = self._call_trigger(MISSION_SERVICE_KILL, timeout=2.0)
        self._terminate_later(1.5)
        if not ok:
            return False, message + " (процесс будет остановлен принудительно)"
        return True, message

    def _process_running(self) -> bool:
        with self._lock:
            return self._process_running_locked()

    def _terminate_later(self, delay: float = 1.5) -> None:
        def worker() -> None:
            time.sleep(delay)
            with self._lock:
                process = self._process
            if process is None or process.poll() is not None:
                return
            try:
                process.send_signal(signal.SIGINT)
            except Exception:  # noqa: BLE001
                pass
            time.sleep(2.0)
            if process.poll() is None:
                try:
                    process.kill()
                except Exception:  # noqa: BLE001
                    pass

        threading.Thread(target=worker, daemon=True).start()

    def _call_trigger(self, service_name: str, timeout: float = 3.0) -> tuple[bool, str]:
        client = self.create_client(Trigger, service_name)
        try:
            if not client.wait_for_service(timeout_sec=timeout):
                return False, "Сервис миссии недоступен"
            future = client.call_async(Trigger.Request())
            deadline = time.time() + timeout
            while time.time() < deadline and not future.done():
                time.sleep(0.05)
            if not future.done():
                return False, "Нода миссии не ответила"
            result = future.result()
            if result is None:
                return False, "Пустой ответ сервиса"
            return bool(result.success), str(result.message)
        except Exception as exc:  # noqa: BLE001
            return False, f"Ошибка вызова сервиса: {exc}"

    def shutdown(self) -> None:
        with self._lock:
            process = self._process
        if process is not None and process.poll() is None:
            try:
                process.send_signal(signal.SIGINT)
            except Exception:  # noqa: BLE001
                pass

    # ------------------------------------------------------------------
    # Данные для интерфейса
    # ------------------------------------------------------------------

    def _tf_drone(self) -> dict | None:
        """Поза дрона по TF: работает и без запущенной ноды миссии."""
        for frame in ("map", "aruco_map"):
            try:
                transform = self._tf_buffer.lookup_transform(
                    frame, "base_link", Time()
                )
            except Exception:  # noqa: BLE001
                continue
            translation = transform.transform.translation
            rotation = transform.transform.rotation
            yaw = math.atan2(
                2.0 * (rotation.w * rotation.z + rotation.x * rotation.y),
                1.0 - 2.0 * (rotation.y * rotation.y + rotation.z * rotation.z),
            )
            return {
                "x": float(translation.x),
                "y": float(translation.y),
                "z": float(translation.z),
                "yaw": float(yaw),
                "frame": frame,
            }
        return None

    def state_payload(self) -> dict:
        with self._lock:
            running = self._process_running_locked()
            insulators = sorted(
                self._insulators.values(),
                key=lambda item: (item["tower_id"], item["number"]),
            )
            status = dict(self._status)
            fcu = dict(self._fcu)
        drone = status.get("drone")
        if drone is None:
            drone = self._tf_drone()
        return {
            "running": running,
            "state": status.get("state", "idle"),
            "drone": drone,
            "localization": drone is not None,
            "fcu": fcu,
            "map_yaw_offset_deg": status.get("map_yaw_offset_deg", 0.0),
            "towers_found": len({item["tower_id"] for item in insulators}),
            "insulators": insulators,
        }

    def export_payload(self) -> dict:
        payload = self.state_payload()
        payload["exported_at"] = time.time()
        payload["frame_id"] = "aruco_map"
        return payload

    def config_payload(self) -> dict:
        map_path = self._share_dir / "map" / "clover2_aruco_map.json"
        layout_path = self._share_dir / "world" / "world_layout.json"
        map_data = self._read_json(map_path)
        layout = self._read_json(layout_path)
        missing = [
            str(path)
            for path, value in ((map_path, map_data), (layout_path, layout))
            if value is None
        ]
        error = None
        if missing:
            error = (
                "Не найдены файлы мира: "
                + ", ".join(missing)
                + ". Выполните: ros2 run leap_inspector generate_world"
            )
        return {"map": map_data, "layout": layout, "error": error, "missing": missing}

    @staticmethod
    def _read_json(path: Path):
        try:
            return json.loads(path.read_text(encoding="utf-8"))
        except (OSError, json.JSONDecodeError):
            return None


def make_handler(node: WebNode, web_dir: Path):
    class Handler(BaseHTTPRequestHandler):
        server_version = "LeapInspector/0.1"
        protocol_version = "HTTP/1.1"

        def log_message(self, format, *args):  # noqa: A002
            return

        def _send_json(self, payload: dict, status: int = 200) -> None:
            body = json.dumps(payload, ensure_ascii=False).encode("utf-8")
            self.send_response(status)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def _send_file(self, path: Path, content_type: str) -> None:
            try:
                body = path.read_bytes()
            except OSError:
                self.send_error(404)
                return
            self.send_response(200)
            self.send_header("Content-Type", content_type)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self) -> None:  # noqa: N802
            path = urlparse(self.path).path
            if path in ("/", "/index.html"):
                self._send_file(web_dir / "index.html", "text/html; charset=utf-8")
            elif path == "/app.js":
                self._send_file(web_dir / "app.js", "application/javascript; charset=utf-8")
            elif path == "/style.css":
                self._send_file(web_dir / "style.css", "text/css; charset=utf-8")
            elif path == "/api/state":
                self._send_json(node.state_payload())
            elif path == "/api/config":
                self._send_json(node.config_payload())
            elif path == "/api/export":
                self._send_json(node.export_payload())
            else:
                self.send_error(404)

        def do_POST(self) -> None:  # noqa: N802
            length = int(self.headers.get("Content-Length", "0") or "0")
            if length:
                self.rfile.read(length)
            path = urlparse(self.path).path
            if path == "/api/start":
                ok, message = node.start_mission()
            elif path == "/api/stop":
                ok, message = node.stop_mission()
            elif path == "/api/kill":
                ok, message = node.kill_mission()
            else:
                self.send_error(404)
                return
            self._send_json({"ok": ok, "message": message})

    return Handler


def main(args=None) -> int:
    parser = argparse.ArgumentParser(description="Веб-интерфейс оператора ЛЭП")
    parser.add_argument("--port", type=int, default=8000)
    parsed, _ = parser.parse_known_args(args)

    share_dir = Path(get_package_share_directory("leap_inspector"))
    params_file = share_dir / "config" / "leap.yaml"
    web_dir = share_dir / "web"

    rclpy.init()
    node = WebNode(share_dir, params_file)
    threading.Thread(
        target=rclpy.spin, args=(node,), daemon=True
    ).start()

    handler = make_handler(node, web_dir)
    server = ThreadingHTTPServer(("0.0.0.0", parsed.port), handler)
    node.get_logger().info(
        f"Веб-интерфейс доступен: http://localhost:{parsed.port}"
    )

    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.shutdown()
        server.server_close()
        node.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
