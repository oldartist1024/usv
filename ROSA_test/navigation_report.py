"""Navigation experiment report generation for the USV ROSA tools."""

from __future__ import annotations

import math
import re
import time
from datetime import datetime
from pathlib import Path

import yaml

import ros_interface_config as config
from ros_cli_bridge import echo_once, list_topics, publish_once


REPORT_ROOT = Path(__file__).resolve().parent / config.REPORTS_DIR


def _yaw_to_quaternion(yaw: float) -> dict[str, float]:
    half = yaw / 2.0
    return {"x": 0.0, "y": 0.0, "z": math.sin(half), "w": math.cos(half)}


def _quaternion_to_yaw(orientation: dict[str, float]) -> float:
    x = float(orientation.get("x", 0.0))
    y = float(orientation.get("y", 0.0))
    z = float(orientation.get("z", 0.0))
    w = float(orientation.get("w", 1.0))
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


def _pose_stamped_yaml(point: dict[str, float | str]) -> str:
    quat = _yaw_to_quaternion(float(point.get("yaw", 0.0)))
    return (
        "header:\n"
        f"  frame_id: '{point.get('frame_id', 'map')}'\n"
        "pose:\n"
        "  position:\n"
        f"    x: {float(point['x'])}\n"
        f"    y: {float(point['y'])}\n"
        "    z: 0.0\n"
        "  orientation:\n"
        f"    x: {quat['x']}\n"
        f"    y: {quat['y']}\n"
        f"    z: {quat['z']}\n"
        f"    w: {quat['w']}"
    )


def _first_yaml_doc(output: str) -> dict | None:
    if output.startswith("ROS command "):
        return None
    try:
        for doc in yaml.safe_load_all(output):
            if isinstance(doc, dict):
                return doc
    except Exception:
        return None
    return None


def _parse_odom(output: str) -> dict[str, float] | None:
    odom = _first_yaml_doc(output)
    if not odom:
        return None
    try:
        pose = odom["pose"]["pose"]
        position = pose["position"]
        orientation = pose["orientation"]
        twist = odom["twist"]["twist"]
        return {
            "x": float(position.get("x", 0.0)),
            "y": float(position.get("y", 0.0)),
            "yaw": _quaternion_to_yaw(orientation),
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


def _normalize_point_name(point_name: str) -> str:
    value = point_name.strip()
    aliases = {
        "a": "A",
        "A点": "A",
        "a点": "A",
        "b": "B",
        "B点": "B",
        "b点": "B",
        "c": "C",
        "C点": "C",
        "c点": "C",
        "码头": "dock",
        "回家": "home",
        "家": "home",
    }
    return aliases.get(value, value)


def _parse_xy_target(target: str) -> tuple[float, float, float] | None:
    x_match = re.search(r"x\s*=\s*(-?\d+(?:\.\d+)?)", target, re.IGNORECASE)
    y_match = re.search(r"y\s*=\s*(-?\d+(?:\.\d+)?)", target, re.IGNORECASE)
    yaw_match = re.search(r"yaw\s*=\s*(-?\d+(?:\.\d+)?)", target, re.IGNORECASE)
    if x_match and y_match:
        return (
            float(x_match.group(1)),
            float(y_match.group(1)),
            float(yaw_match.group(1)) if yaw_match else 0.0,
        )

    numbers = re.findall(r"-?\d+(?:\.\d+)?", target)
    if len(numbers) >= 2 and ("坐标" in target or "map" in target.lower()):
        return float(numbers[0]), float(numbers[1]), float(numbers[2]) if len(numbers) >= 3 else 0.0
    return None


def _within_free_bounds(x: float, y: float) -> bool:
    bounds = config.MAP_SAFE_BOUNDS
    return (
        bounds["min_x"] <= x <= bounds["max_x"]
        and bounds["min_y"] <= y <= bounds["max_y"]
    )


def resolve_target(target: str) -> tuple[str, dict[str, float | str], str | None]:
    """Resolve a named waypoint or free XY target into a map-frame point."""

    normalized = _normalize_point_name(target)
    if normalized in config.WAYPOINTS:
        return normalized, config.WAYPOINTS[normalized], None

    xy = _parse_xy_target(target)
    if xy:
        x, y, yaw = xy
        if not _within_free_bounds(x, y):
            bounds = config.MAP_SAFE_BOUNDS
            estimated = "当前边界为根据 nav.yaml 和 Gazebo world 推算的估算值。 " if config.MAP_SAFE_BOUNDS_ESTIMATED else ""
            return (
                target,
                {"frame_id": "map", "x": x, "y": y, "yaw": yaw},
                "自由坐标目标超出安全边界，未下发目标。"
                f"{estimated}"
                f"允许范围: x=[{bounds['min_x']}, {bounds['max_x']}], "
                f"y=[{bounds['min_y']}, {bounds['max_y']}]. "
                f"用户输入: x={x}, y={y}. "
                f"建议航点: {', '.join(config.WAYPOINTS.keys())}.",
            )
        return target, {"frame_id": "map", "x": x, "y": y, "yaw": yaw}, None

    return (
        target,
        {"frame_id": "map", "x": 0.0, "y": 0.0, "yaw": 0.0},
        f"未知目标 '{target}'。可用航点: {', '.join(config.WAYPOINTS.keys())}。",
    )


def _distance(a: dict[str, float], b: dict[str, float]) -> float:
    return math.hypot(a["x"] - b["x"], a["y"] - b["y"])


def _estimate_path_length(samples: list[dict]) -> float:
    total = 0.0
    previous = None
    for sample in samples:
        odom = sample.get("odom")
        if not odom:
            continue
        if previous:
            total += _distance(previous, odom)
        previous = odom
    return total


def _safe_filename_target(target_label: str) -> str:
    safe = re.sub(r"[^A-Za-z0-9_.-]+", "_", target_label.strip())
    return safe.strip("_") or "target"


def _sample_once(index: int) -> dict:
    odom_raw = echo_once(config.ODOM_TOPIC, timeout=4)
    cmd_raw = echo_once(config.CMD_VEL_TOPIC, timeout=3)
    status_raw = echo_once(config.MOVE_BASE_STATUS_TOPIC, timeout=3)
    return {
        "index": index,
        "time": datetime.now().isoformat(timespec="seconds"),
        "odom": _parse_odom(odom_raw),
        "cmd_vel": _parse_twist(cmd_raw),
        "move_base_status_ok": not status_raw.startswith("ROS command "),
        "odom_raw": odom_raw[:700],
        "cmd_vel_raw": cmd_raw[:500],
    }


def generate_navigation_report(target: str, duration_seconds: int = config.DEFAULT_REPORT_DURATION_SECONDS) -> str:
    """Send a goal, sample navigation data, save a Markdown report, and summarize."""

    duration = max(1, min(int(duration_seconds), config.MAX_REPORT_DURATION_SECONDS))
    interval = max(1, int(config.REPORT_SAMPLE_INTERVAL_SECONDS))
    target_label, point, resolve_error = resolve_target(target)
    timestamp = datetime.now()
    REPORT_ROOT.mkdir(parents=True, exist_ok=True)
    report_path = REPORT_ROOT / (
        f"nav_report_{_safe_filename_target(target_label)}_"
        f"{timestamp.strftime('%Y%m%d_%H%M%S')}.md"
    )

    samples: list[dict] = []
    topics_output = list_topics()
    master_ok = not topics_output.startswith("ROS command ")
    goal_result = "未下发目标"
    if master_ok and not resolve_error:
        goal_result = publish_once(config.GOAL_TOPIC, config.GOAL_MSG_TYPE, _pose_stamped_yaml(point))

    initial = _sample_once(0) if master_ok else {}
    if master_ok and not resolve_error:
        sample_count = max(1, duration // interval)
        for index in range(1, sample_count + 1):
            time.sleep(interval)
            samples.append(_sample_once(index))
    final = samples[-1] if samples else initial

    all_samples = ([initial] if initial else []) + samples
    valid_odom = [sample["odom"] for sample in all_samples if sample.get("odom")]
    valid_cmd = [sample["cmd_vel"] for sample in all_samples if sample.get("cmd_vel")]
    cmd_nonzero = any(abs(cmd["linear_x"]) > 0.03 or abs(cmd["angular_z"]) > 0.03 for cmd in valid_cmd)
    path_length = _estimate_path_length(all_samples)
    displacement = _distance(valid_odom[0], valid_odom[-1]) if len(valid_odom) >= 2 else 0.0
    odom_changed = displacement > 0.05 or path_length > 0.05
    possible_motion = cmd_nonzero or odom_changed

    issues = []
    suggestions = []
    if not master_ok:
        issues.append("ROS Master 不可用，未能下发目标或采样。")
        suggestions.append("先启动 usv_env.launch 和 usv_test.launch。")
    if resolve_error:
        issues.append(resolve_error)
        suggestions.append("使用合法命名航点，或输入安全边界内的 map 坐标。")
    if master_ok and config.GOAL_TOPIC not in topics_output.splitlines():
        issues.append(f"goal topic {config.GOAL_TOPIC} 未在 topic 列表中确认。")
    if master_ok and not cmd_nonzero:
        issues.append("采样期间未发现明显 /cmd_vel 输出。")
        suggestions.append("检查 move_base 是否收到目标、global/local plan 是否生成。")
    if master_ok and not odom_changed:
        issues.append("采样期间 odom 位姿变化不明显，疑似静止或卡住。")
        suggestions.append("检查 /cmd_vel、推进器 topic、Gazebo 模型和局部代价地图。")

    def fmt_odom(odom: dict[str, float] | None) -> str:
        if not odom:
            return "无法获取"
        return (
            f"x={odom['x']:.3f}, y={odom['y']:.3f}, yaw={odom['yaw']:.3f}, "
            f"linear.x={odom['linear_x']:.3f}, angular.z={odom['angular_z']:.3f}"
        )

    def fmt_cmd(cmd: dict[str, float] | None) -> str:
        if not cmd:
            return "无法获取"
        return f"linear.x={cmd['linear_x']:.3f}, angular.z={cmd['angular_z']:.3f}"

    content = [
        "# 无人艇导航实验报告",
        "",
        "## 1. 实验基本信息",
        f"- 实验时间: {timestamp.isoformat(timespec='seconds')}",
        f"- 目标点: {target_label}",
        f"- 持续时间: {duration} 秒",
        f"- 使用的目标点 topic: {config.GOAL_TOPIC}",
        f"- 使用的 odom topic: {config.ODOM_TOPIC}",
        f"- 使用的 cmd_vel topic: {config.CMD_VEL_TOPIC}",
        "",
        "## 2. 目标点信息",
        f"- 目标点名称或坐标: {target_label}",
        f"- frame_id: {point.get('frame_id', 'map')}",
        f"- x/y/yaw: {float(point['x']):.3f}, {float(point['y']):.3f}, {float(point.get('yaw', 0.0)):.3f}",
        f"- 目标下发结果: {goal_result}",
        "",
        "## 3. 运行前状态",
        f"- 初始位置/速度: {fmt_odom(initial.get('odom') if initial else None)}",
        f"- 初始 cmd_vel: {fmt_cmd(initial.get('cmd_vel') if initial else None)}",
        f"- move_base 状态: {'已获取' if initial.get('move_base_status_ok') else '无法获取'}",
        "",
        "## 4. 运行过程采样",
    ]
    for sample in samples:
        content.append(
            f"- t{sample['index']} {sample['time']}: "
            f"odom=({fmt_odom(sample.get('odom'))}), "
            f"cmd_vel=({fmt_cmd(sample.get('cmd_vel'))})"
        )
    if not samples:
        content.append("- 无运行过程采样。")

    content.extend(
        [
            "",
            "## 5. 运行后状态",
            f"- 最终位置/速度: {fmt_odom(final.get('odom') if final else None)}",
            f"- 最终 cmd_vel: {fmt_cmd(final.get('cmd_vel') if final else None)}",
            f"- move_base 状态: {'已获取' if final.get('move_base_status_ok') else '无法获取'}",
            "",
            "## 6. 简单评价",
            f"- 是否有 /cmd_vel 输出: {'是' if cmd_nonzero else '否'}",
            f"- odom 是否持续变化: {'是' if odom_changed else '否'}",
            f"- 是否可能在运动: {'是' if possible_motion else '否'}",
            f"- 轨迹长度估计: {path_length:.3f} m",
            f"- 起点到终点位移: {displacement:.3f} m",
            f"- 是否疑似卡住: {'是' if master_ok and not odom_changed else '否'}",
            f"- 是否疑似目标未进入导航链路: {'是' if master_ok and not cmd_nonzero else '否'}",
            "",
            "## 7. 异常和建议",
        ]
    )
    content.extend([f"- {issue}" for issue in issues] or ["- 未发现明确异常。"])
    content.extend([f"- 建议: {item}" for item in suggestions] or ["- 建议: 结合 RViz/Gazebo 继续观察到达情况。"])

    content.extend(["", "## 8. 原始数据摘要"])
    for sample in all_samples[:8]:
        content.append(f"### sample {sample.get('index', 0)} {sample.get('time', '')}")
        content.append("```text")
        content.append(f"odom:\n{sample.get('odom_raw', '')}")
        content.append(f"cmd_vel:\n{sample.get('cmd_vel_raw', '')}")
        content.append("```")

    report_path.write_text("\n".join(content) + "\n", encoding="utf-8")

    return (
        f"导航实验报告已生成: {report_path}\n"
        f"目标: {target_label}\n"
        f"是否有 /cmd_vel 输出: {'是' if cmd_nonzero else '否'}\n"
        f"odom 是否变化: {'是' if odom_changed else '否'}\n"
        f"轨迹长度估计: {path_length:.3f} m\n"
        f"异常项: {len(issues)}"
    )
