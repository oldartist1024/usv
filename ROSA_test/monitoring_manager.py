"""Background intelligent monitoring for the USV ROSA agent."""

from __future__ import annotations

import math
import threading
import time
from datetime import datetime

import yaml

import ros_interface_config as config
from monitoring_report import write_monitoring_report
from ros_cli_bridge import echo_once, list_nodes, list_topics


def _first_yaml_doc(output: str) -> dict | None:
    if not output or output.startswith("ROS command "):
        return None
    try:
        for doc in yaml.safe_load_all(output):
            if isinstance(doc, dict):
                return doc
    except Exception:
        return None
    return None


def _quaternion_to_yaw(orientation: dict[str, float]) -> float:
    x = float(orientation.get("x", 0.0))
    y = float(orientation.get("y", 0.0))
    z = float(orientation.get("z", 0.0))
    w = float(orientation.get("w", 1.0))
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


def _parse_odom(output: str) -> dict[str, float] | None:
    msg = _first_yaml_doc(output)
    if not msg:
        return None
    try:
        pose = msg["pose"]["pose"]
        twist = msg["twist"]["twist"]
        position = pose["position"]
        return {
            "x": float(position.get("x", 0.0)),
            "y": float(position.get("y", 0.0)),
            "yaw": _quaternion_to_yaw(pose["orientation"]),
            "linear_x": float(twist["linear"].get("x", 0.0)),
            "angular_z": float(twist["angular"].get("z", 0.0)),
        }
    except Exception:
        return None


def _parse_twist(output: str) -> dict[str, float] | None:
    msg = _first_yaml_doc(output)
    if not msg:
        return None
    try:
        return {
            "linear_x": float(msg["linear"].get("x", 0.0)),
            "angular_z": float(msg["angular"].get("z", 0.0)),
        }
    except Exception:
        return None


def _parse_float(output: str) -> float | None:
    msg = _first_yaml_doc(output)
    if isinstance(msg, dict) and "data" in msg:
        try:
            return float(msg["data"])
        except Exception:
            return None
    return None


class MonitoringManager:
    """Threaded monitoring session manager."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._thread: threading.Thread | None = None
        self._stop_event = threading.Event()
        self._session: dict | None = None
        self._last_report_path: str | None = None

    def start(self, sample_interval: float = config.MONITORING_SAMPLE_INTERVAL_SECONDS) -> str:
        with self._lock:
            if self._thread and self._thread.is_alive():
                started_at = self._session["started_at"].isoformat(timespec="seconds") if self._session else "未知"
                return f"智能监控已经在运行中，开始时间: {started_at}。"

            self._stop_event.clear()
            self._session = {
                "started_at": datetime.now(),
                "sample_interval": sample_interval,
                "samples": [],
            }
            self._thread = threading.Thread(target=self._run_loop, name="usv-monitoring", daemon=True)
            self._thread.start()
            return (
                "智能监控已启动。\n"
                f"- 采样间隔: {sample_interval} 秒\n"
                "- 停止时会生成 Markdown 监控报告。"
            )

    def stop(self) -> str:
        with self._lock:
            thread = self._thread
            session = self._session
            if not thread or not thread.is_alive() or not session:
                if self._last_report_path:
                    return f"当前没有监控会话。最近一次报告: {self._last_report_path}"
                return "当前没有正在运行的智能监控会话。"
            self._stop_event.set()

        thread.join(timeout=max(3.0, config.MONITORING_SAMPLE_INTERVAL_SECONDS + 3.0))

        with self._lock:
            session = self._session
            if not session:
                return "监控会话状态异常：没有可汇总的数据。"
            session["ended_at"] = datetime.now()
            report_path = write_monitoring_report(session)
            self._last_report_path = str(report_path)
            sample_count = len(session.get("samples", []))
            self._thread = None
            self._session = None
            self._stop_event.clear()
            return (
                "智能监控已停止，并生成监控报告。\n"
                f"- 采样次数: {sample_count}\n"
                f"- 报告路径: {report_path}"
            )

    def status(self) -> dict:
        with self._lock:
            running = bool(self._thread and self._thread.is_alive())
            sample_count = len(self._session.get("samples", [])) if self._session else 0
            started_at = self._session["started_at"].isoformat(timespec="seconds") if self._session else None
            return {
                "running": running,
                "started_at": started_at,
                "sample_count": sample_count,
                "last_report_path": self._last_report_path,
            }

    def status_text(self) -> str:
        status = self.status()
        if status["running"]:
            return (
                "智能监控运行中。\n"
                f"- 开始时间: {status['started_at']}\n"
                f"- 当前采样次数: {status['sample_count']}"
            )
        if status["last_report_path"]:
            return f"智能监控未运行。最近报告: {status['last_report_path']}"
        return "智能监控未运行。"

    def _run_loop(self) -> None:
        while not self._stop_event.is_set():
            sample = self._sample_once()
            with self._lock:
                if self._session is not None:
                    self._session["samples"].append(sample)
            self._stop_event.wait(float(config.MONITORING_SAMPLE_INTERVAL_SECONDS))

    def _sample_once(self) -> dict:
        node_output = list_nodes()
        topic_output = list_topics()
        master_ok = not node_output.startswith("ROS command ") and not topic_output.startswith("ROS command ")
        nodes = {line.strip() for line in node_output.splitlines() if line.strip()} if master_ok else set()
        topics = {line.strip() for line in topic_output.splitlines() if line.strip()} if master_ok else set()
        missing_nodes = [node for node in config.REQUIRED_NODES if node not in nodes] if master_ok else config.REQUIRED_NODES
        required_topics = sorted(set(config.REQUIRED_TOPICS + config.MONITORING_TOPICS))
        missing_topics = [topic for topic in required_topics if topic not in topics] if master_ok else required_topics

        odom = None
        cmd_vel = None
        left_thrust = None
        right_thrust = None
        if master_ok:
            if config.ODOM_TOPIC in topics:
                odom = _parse_odom(echo_once(config.ODOM_TOPIC, timeout=config.MONITORING_SAMPLE_TIMEOUT_SECONDS))
            if config.CMD_VEL_TOPIC in topics:
                cmd_vel = _parse_twist(echo_once(config.CMD_VEL_TOPIC, timeout=config.MONITORING_SAMPLE_TIMEOUT_SECONDS))
            if len(config.THRUSTER_TOPICS) >= 2:
                if config.THRUSTER_TOPICS[0] in topics:
                    left_thrust = _parse_float(
                        echo_once(config.THRUSTER_TOPICS[0], timeout=config.MONITORING_SAMPLE_TIMEOUT_SECONDS)
                    )
                if config.THRUSTER_TOPICS[1] in topics:
                    right_thrust = _parse_float(
                        echo_once(config.THRUSTER_TOPICS[1], timeout=config.MONITORING_SAMPLE_TIMEOUT_SECONDS)
                    )

        return {
            "time": datetime.now().isoformat(timespec="seconds"),
            "master_ok": master_ok,
            "missing_nodes": missing_nodes,
            "missing_topics": missing_topics,
            "odom": odom,
            "cmd_vel": cmd_vel,
            "cmd_vel_nonzero": bool(
                cmd_vel and (abs(cmd_vel["linear_x"]) > 0.03 or abs(cmd_vel["angular_z"]) > 0.03)
            ),
            "left_thrust": left_thrust,
            "right_thrust": right_thrust,
            "left_thrust_nonzero": bool(left_thrust is not None and abs(left_thrust) > 0.01),
            "right_thrust_nonzero": bool(right_thrust is not None and abs(right_thrust) > 0.01),
            "move_base_status_ok": config.MOVE_BASE_STATUS_TOPIC in topics,
            "global_plan_ok": "/move_base/NavfnROS/plan" in topics,
            "local_plan_ok": "/move_base/TrajectoryPlannerROS/local_plan" in topics,
        }


monitoring_manager = MonitoringManager()
