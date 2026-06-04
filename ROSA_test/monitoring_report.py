"""Markdown report helpers for intelligent USV monitoring."""

from __future__ import annotations

import math
from datetime import datetime
from pathlib import Path

import ros_interface_config as config


REPORT_DIR = Path(__file__).resolve().parent / config.MONITORING_REPORTS_DIR


def _distance(a: dict[str, float], b: dict[str, float]) -> float:
    return math.hypot(a["x"] - b["x"], a["y"] - b["y"])


def _format_pose(pose: dict[str, float] | None) -> str:
    if not pose:
        return "无法获取"
    return (
        f"x={pose['x']:.3f}, y={pose['y']:.3f}, yaw={pose['yaw']:.3f}, "
        f"linear.x={pose['linear_x']:.3f}, angular.z={pose['angular_z']:.3f}"
    )


def _summarize_motion(samples: list[dict]) -> dict[str, object]:
    odom_samples = [sample["odom"] for sample in samples if sample.get("odom")]
    cmd_samples = [sample["cmd_vel"] for sample in samples if sample.get("cmd_vel")]
    if not odom_samples:
        return {
            "moved": False,
            "start": None,
            "end": None,
            "displacement": 0.0,
            "path_length": 0.0,
            "average_speed": 0.0,
            "max_speed": 0.0,
        }

    path_length = 0.0
    for previous, current in zip(odom_samples, odom_samples[1:]):
        path_length += _distance(previous, current)
    speeds = [abs(item.get("linear_x", 0.0)) for item in odom_samples]
    cmd_nonzero = any(
        abs(cmd.get("linear_x", 0.0)) > 0.03 or abs(cmd.get("angular_z", 0.0)) > 0.03
        for cmd in cmd_samples
    )
    displacement = _distance(odom_samples[0], odom_samples[-1]) if len(odom_samples) > 1 else 0.0
    return {
        "moved": path_length > 0.1 or displacement > 0.1 or cmd_nonzero,
        "start": odom_samples[0],
        "end": odom_samples[-1],
        "displacement": displacement,
        "path_length": path_length,
        "average_speed": sum(speeds) / len(speeds),
        "max_speed": max(speeds),
    }


def write_monitoring_report(session: dict) -> Path:
    """Write a bounded Markdown report for one monitoring session."""

    REPORT_DIR.mkdir(parents=True, exist_ok=True)
    ended_at = session.get("ended_at") or datetime.now()
    started_at = session["started_at"]
    samples = session.get("samples", [])
    duration = max(0.0, (ended_at - started_at).total_seconds())
    path = REPORT_DIR / f"monitoring_report_{ended_at.strftime('%Y%m%d_%H%M%S')}.md"

    master_ok_count = sum(1 for sample in samples if sample.get("master_ok"))
    missing_nodes = sorted({node for sample in samples for node in sample.get("missing_nodes", [])})
    missing_topics = sorted({topic for sample in samples for topic in sample.get("missing_topics", [])})
    motion = _summarize_motion(samples)
    cmd_nonzero_count = sum(1 for sample in samples if sample.get("cmd_vel_nonzero"))
    left_nonzero_count = sum(1 for sample in samples if sample.get("left_thrust_nonzero"))
    right_nonzero_count = sum(1 for sample in samples if sample.get("right_thrust_nonzero"))
    global_plan_count = sum(1 for sample in samples if sample.get("global_plan_ok"))
    local_plan_count = sum(1 for sample in samples if sample.get("local_plan_ok"))
    move_base_count = sum(1 for sample in samples if sample.get("move_base_status_ok"))

    alerts = []
    if master_ok_count == 0:
        alerts.append("ROS Master 在监控期间不可用。")
    if missing_nodes:
        alerts.append("存在关键 node 缺失或未确认。")
    if missing_topics:
        alerts.append("存在关键 topic 缺失或未确认。")
    if cmd_nonzero_count and motion["path_length"] < 0.1:
        alerts.append("cmd_vel 有输出但 odom 位姿变化不明显，疑似卡住或控制链路异常。")
    if not move_base_count:
        alerts.append("监控期间未获取到 move_base 状态。")
    if not left_nonzero_count and not right_nonzero_count:
        alerts.append("监控期间未发现明显推进器输出。")

    lines = [
        "# 无人艇智能监控报告",
        "",
        "## 1. 基本信息",
        f"- 开始时间: {started_at.isoformat(timespec='seconds')}",
        f"- 结束时间: {ended_at.isoformat(timespec='seconds')}",
        f"- 监控时长: {duration:.1f} 秒",
        f"- 采样间隔: {session.get('sample_interval', config.MONITORING_SAMPLE_INTERVAL_SECONDS)} 秒",
        f"- 采样次数: {len(samples)}",
        "",
        "## 2. ROS 系统状态概览",
        f"- ROS Master 可用采样数: {master_ok_count}/{len(samples)}",
        f"- 关键 node 缺失情况: {', '.join(missing_nodes) if missing_nodes else '未发现'}",
        f"- 关键 topic 缺失情况: {', '.join(missing_topics) if missing_topics else '未发现'}",
        "",
        "## 3. 无人艇运动状态",
        f"- 是否有运动: {'是' if motion['moved'] else '否'}",
        f"- 起始位置: {_format_pose(motion['start'])}",
        f"- 结束位置: {_format_pose(motion['end'])}",
        f"- 估计位移: {motion['displacement']:.3f} m",
        f"- 轨迹长度估计: {motion['path_length']:.3f} m",
        f"- 平均速度: {motion['average_speed']:.3f} m/s",
        f"- 最大速度: {motion['max_speed']:.3f} m/s",
        f"- 是否疑似卡住: {'是' if cmd_nonzero_count and motion['path_length'] < 0.1 else '否'}",
        "",
        "## 4. 控制输出状态",
        f"- /cmd_vel 是否有输出: {'是' if cmd_nonzero_count else '否'}",
        f"- cmd_vel 非零次数: {cmd_nonzero_count}",
        f"- 左推进器非零次数: {left_nonzero_count}",
        f"- 右推进器非零次数: {right_nonzero_count}",
        f"- 控制输出是否持续: {'是' if cmd_nonzero_count > len(samples) / 2 else '否'}",
        "",
        "## 5. 导航状态",
        f"- move_base 状态采样数: {move_base_count}",
        f"- 全局路径采样数: {global_plan_count}",
        f"- 局部路径采样数: {local_plan_count}",
        f"- 状态判断: {'可能处于规划/执行链路中' if global_plan_count or local_plan_count or cmd_nonzero_count else '未见明显导航活动'}",
        "",
        "## 6. 异常与告警",
    ]
    lines.extend([f"- {alert}" for alert in alerts] or ["- 未发现明确告警。"])

    lines.extend(["", "## 7. 建议"])
    if alerts:
        lines.append("- 优先检查 ROS Master、move_base、odom、cmd_vel、推进器 topic 与 Gazebo 模型状态。")
        lines.append("- 若 cmd_vel 有输出但 odom 不变化，重点检查 control_pid、推进器插件和仿真物理状态。")
    else:
        lines.append("- 监控期间未发现明显异常，可以结合 RViz/Gazebo 继续观察目标执行效果。")

    lines.extend(["", "## 8. 原始采样摘要"])
    for sample in samples[:12]:
        lines.append(
            f"- {sample.get('time')}: master={sample.get('master_ok')}, "
            f"odom={_format_pose(sample.get('odom'))}, "
            f"cmd_vel={sample.get('cmd_vel')}, "
            f"missing_topics={sample.get('missing_topics', [])[:5]}"
        )

    path.write_text("\n".join(lines) + "\n", encoding="utf-8")
    return path
