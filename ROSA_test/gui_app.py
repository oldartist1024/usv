"""PyQt upper-computer GUI for the USV ROSA Agent."""

from __future__ import annotations

import math
import signal
import sys
from datetime import datetime

import yaml
from PyQt5.QtCore import QThread, QTimer
from PyQt5.QtGui import QCloseEvent
from PyQt5.QtWidgets import (
    QApplication,
    QGridLayout,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QMainWindow,
    QPushButton,
    QSplitter,
    QTextEdit,
    QVBoxLayout,
    QWidget,
)

import ros_interface_config as config
from agent_main import create_agent
from gui_widgets import LogPanel, StatusPanel
from gui_worker import AgentWorker, FunctionWorker
from monitoring_manager import monitoring_manager
from proxy_utils import clean_invalid_proxy_env
from ros_cli_bridge import echo_once, list_nodes, list_topics
from usv_tools import stop_usv_safely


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
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def _collect_status() -> dict[str, str]:
    node_output = list_nodes()
    topic_output = list_topics()
    master_ok = not node_output.startswith("ROS command ") and not topic_output.startswith("ROS command ")
    if not master_ok:
        monitor = monitoring_manager.status()
        return {
            "ROS Master": "异常",
            "关键 node": "未检查",
            "关键 topic": "未检查",
            "当前位置": "无法获取",
            "当前速度": "无法获取",
            "是否运动": "无法判断",
            "move_base 状态": "无法获取",
            "当前目标点": "未跟踪",
            "/cmd_vel 最新值": "无法获取",
            "/odom 最新值摘要": "无法获取",
            "监控状态": "运行中" if monitor["running"] else "未运行",
            "监控开始时间": monitor["started_at"] or "-",
            "采样次数": str(monitor["sample_count"]),
            "最近报告": monitor["last_report_path"] or "-",
        }

    nodes = {line.strip() for line in node_output.splitlines() if line.strip()}
    topics = {line.strip() for line in topic_output.splitlines() if line.strip()}
    missing_nodes = [node for node in config.REQUIRED_NODES if node not in nodes]
    missing_topics = [topic for topic in config.REQUIRED_TOPICS if topic not in topics]

    odom_text = "无法获取"
    velocity_text = "无法获取"
    motion_text = "无法判断"
    if config.ODOM_TOPIC in topics:
        odom_raw = echo_once(config.ODOM_TOPIC, timeout=3)
        odom = _first_yaml_doc(odom_raw)
        if odom:
            try:
                pose = odom["pose"]["pose"]
                twist = odom["twist"]["twist"]
                position = pose["position"]
                yaw = _quaternion_to_yaw(pose["orientation"])
                lx = float(twist["linear"].get("x", 0.0))
                az = float(twist["angular"].get("z", 0.0))
                odom_text = f"x={position['x']:.2f}, y={position['y']:.2f}, yaw={yaw:.2f}"
                velocity_text = f"linear.x={lx:.3f}, angular.z={az:.3f}"
                motion_text = "运动中" if abs(lx) > 0.03 or abs(az) > 0.03 else "静止"
            except Exception:
                pass

    cmd_text = "无法获取"
    if config.CMD_VEL_TOPIC in topics:
        cmd_raw = echo_once(config.CMD_VEL_TOPIC, timeout=2)
        cmd = _first_yaml_doc(cmd_raw)
        if cmd:
            try:
                cmd_text = f"linear.x={cmd['linear']['x']:.3f}, angular.z={cmd['angular']['z']:.3f}"
            except Exception:
                cmd_text = "已获取但解析失败"

    status_text = "存在" if config.MOVE_BASE_STATUS_TOPIC in topics else "未确认"
    monitor = monitoring_manager.status()
    return {
        "ROS Master": "正常",
        "关键 node": "正常" if not missing_nodes else f"未确认 {len(missing_nodes)} 个",
        "关键 topic": "正常" if not missing_topics else f"未确认 {len(missing_topics)} 个",
        "当前位置": odom_text,
        "当前速度": velocity_text,
        "是否运动": motion_text,
        "move_base 状态": status_text,
        "当前目标点": "可通过 Agent/报告查看",
        "/cmd_vel 最新值": cmd_text,
        "/odom 最新值摘要": odom_text,
        "监控状态": "运行中" if monitor["running"] else "未运行",
        "监控开始时间": monitor["started_at"] or "-",
        "采样次数": str(monitor["sample_count"]),
        "最近报告": monitor["last_report_path"] or "-",
    }


class MainWindow(QMainWindow):
    def __init__(self) -> None:
        super().__init__()
        self.setWindowTitle("USV ROSA Agent 控制台")
        self.resize(1280, 760)
        self.agent = create_agent()
        self._threads: list[QThread] = []
        self._workers: list[object] = []
        self._closing = False

        self.history = QTextEdit()
        self.history.setReadOnly(True)
        self.input = QLineEdit()
        self.input.setPlaceholderText("输入自然语言指令，例如：前进、去 A 点、开始智能监控")
        self.send_button = QPushButton("发送")
        self.status_panel = StatusPanel()
        self.log_panel = LogPanel()

        self._build_ui()
        self._wire_events()

        self.status_timer = QTimer(self)
        self.status_timer.timeout.connect(self.refresh_status)
        self.status_timer.start(5000)
        self.refresh_status()

    def _build_ui(self) -> None:
        left = QWidget()
        left_layout = QVBoxLayout(left)
        left_layout.addWidget(QLabel("Agent 控制台"))
        left_layout.addWidget(self.history)

        input_row = QHBoxLayout()
        input_row.addWidget(self.input)
        input_row.addWidget(self.send_button)
        left_layout.addLayout(input_row)

        buttons = [
            ("检查系统", "帮我检查当前无人艇系统是否正常"),
            ("查看船状态", "检查一下船的状态"),
            ("前进", "前进"),
            ("后退", "后退"),
            ("停止", None),
            ("返回 dock", "返回 dock"),
            ("去 A 点", "去 A 点"),
            ("生成报告", "去 A 点，并生成本次行驶实验报告"),
            ("开始智能监控", "开始智能监控"),
            ("停止智能监控", "停止智能监控"),
        ]
        grid = QGridLayout()
        for index, (label, prompt) in enumerate(buttons):
            button = QPushButton(label)
            if prompt is None:
                button.clicked.connect(self.stop_directly)
            else:
                button.clicked.connect(lambda checked=False, text=prompt: self.submit_prompt(text))
            grid.addWidget(button, index // 2, index % 2)
        left_layout.addLayout(grid)

        top = QSplitter()
        top.addWidget(left)
        top.addWidget(self.status_panel)
        top.setSizes([760, 480])

        central = QWidget()
        layout = QVBoxLayout(central)
        layout.addWidget(top)
        layout.addWidget(QLabel("日志"))
        layout.addWidget(self.log_panel)
        self.setCentralWidget(central)

    def _wire_events(self) -> None:
        self.send_button.clicked.connect(self.submit_from_input)
        self.input.returnPressed.connect(self.submit_from_input)

    def submit_from_input(self) -> None:
        text = self.input.text().strip()
        if not text:
            return
        self.input.clear()
        self.submit_prompt(text)

    def submit_prompt(self, text: str) -> None:
        if self._closing:
            return
        self.history.append(f"用户：{text}")
        self.log_panel.append_log(f"[{datetime.now().strftime('%H:%M:%S')}] Agent 请求: {text}")
        self._run_worker(AgentWorker(self.agent, text), self._agent_done, self._agent_failed)

    def stop_directly(self) -> None:
        if self._closing:
            return
        # Safety action: bypass the LLM so stop/estop does not wait on model latency.
        self.history.append("用户：停止")
        self._run_worker(FunctionWorker(lambda: stop_usv_safely.invoke({})), self._direct_done, self._direct_failed)

    def refresh_status(self) -> None:
        if self._closing:
            return
        self._run_worker(FunctionWorker(_collect_status), self._status_done, self._direct_failed)

    def _run_worker(self, worker, done_slot, fail_slot) -> None:
        if self._closing:
            return
        thread = QThread(self)
        worker.moveToThread(thread)
        thread.started.connect(worker.run)
        worker.finished.connect(done_slot)
        worker.failed.connect(fail_slot)
        worker.finished.connect(thread.quit)
        worker.failed.connect(thread.quit)
        worker.finished.connect(worker.deleteLater)
        worker.failed.connect(worker.deleteLater)
        thread.finished.connect(thread.deleteLater)
        thread.finished.connect(lambda: self._threads.remove(thread) if thread in self._threads else None)
        thread.finished.connect(lambda: self._workers.remove(worker) if worker in self._workers else None)
        self._threads.append(thread)
        self._workers.append(worker)
        thread.start()

    def _agent_done(self, prompt: str, response: str) -> None:
        self.history.append(f"Agent：{response}")
        self.log_panel.append_log(f"[{datetime.now().strftime('%H:%M:%S')}] 完成: {prompt}")
        self.refresh_status()

    def _agent_failed(self, prompt: str, error: str) -> None:
        self.history.append(f"Agent 错误：{error}")
        self.log_panel.append_log(f"Agent 调用失败: {prompt}: {error}")

    def _direct_done(self, result) -> None:
        self.history.append(f"系统：{result}")
        self.log_panel.append_log(str(result))
        self.refresh_status()

    def _direct_failed(self, error: str) -> None:
        self.log_panel.append_log(f"后台任务失败: {error}")

    def _status_done(self, values) -> None:
        if isinstance(values, dict):
            self.status_panel.update_values(values)

    def shutdown(self) -> bool:
        if self._closing:
            return not any(thread.isRunning() for thread in self._threads)
        self._closing = True
        if hasattr(self, "status_timer"):
            self.status_timer.stop()
        for thread in list(self._threads):
            if thread.isRunning():
                thread.quit()
                thread.wait(7000)
        return not any(thread.isRunning() for thread in self._threads)

    def closeEvent(self, event: QCloseEvent) -> None:
        if self.shutdown():
            event.accept()
        else:
            self.log_panel.append_log("仍有后台任务在运行，稍后再关闭窗口。")
            event.ignore()


def main() -> int:
    clean_invalid_proxy_env()
    app = QApplication(sys.argv)
    window = MainWindow()
    app.aboutToQuit.connect(window.shutdown)
    signal.signal(signal.SIGINT, lambda *_args: window.close())
    signal_timer = QTimer()
    signal_timer.timeout.connect(lambda: None)
    signal_timer.start(250)
    window.show()
    return app.exec_()


if __name__ == "__main__":
    raise SystemExit(main())
