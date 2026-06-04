"""Reusable PyQt widgets for the USV ROSA GUI."""

from __future__ import annotations

from PyQt5.QtWidgets import QGridLayout, QLabel, QGroupBox, QTextEdit, QVBoxLayout, QWidget


class StatusPanel(QWidget):
    """Right-side ROS/USV status panel."""

    def __init__(self) -> None:
        super().__init__()
        self.labels: dict[str, QLabel] = {}

        layout = QVBoxLayout(self)
        layout.addWidget(self._make_group("ROS 状态", ["ROS Master", "关键 node", "关键 topic"]))
        layout.addWidget(
            self._make_group(
                "无人艇状态",
                [
                    "当前位置",
                    "当前速度",
                    "是否运动",
                    "move_base 状态",
                    "当前目标点",
                    "/cmd_vel 最新值",
                    "/odom 最新值摘要",
                ],
            )
        )
        layout.addWidget(self._make_group("智能监控", ["监控状态", "监控开始时间", "采样次数", "最近报告"]))
        layout.addStretch(1)

    def _make_group(self, title: str, names: list[str]) -> QGroupBox:
        group = QGroupBox(title)
        grid = QGridLayout(group)
        for row, name in enumerate(names):
            key = name
            title_label = QLabel(f"{name}:")
            value_label = QLabel("未刷新")
            value_label.setWordWrap(True)
            self.labels[key] = value_label
            grid.addWidget(title_label, row, 0)
            grid.addWidget(value_label, row, 1)
        return group

    def update_values(self, values: dict[str, str]) -> None:
        for key, value in values.items():
            if key in self.labels:
                self.labels[key].setText(value)


class LogPanel(QTextEdit):
    """Bottom log panel."""

    def __init__(self) -> None:
        super().__init__()
        self.setReadOnly(True)
        self.setMinimumHeight(120)

    def append_log(self, message: str) -> None:
        self.append(message)
