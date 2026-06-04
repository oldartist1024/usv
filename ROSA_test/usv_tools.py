"""USV tools for ROSA.

The real ROS tools deliberately do not import rospy. They use ros_cli_bridge,
which calls ROS Noetic command-line tools through subprocess.
"""

from __future__ import annotations

import math
import re
import time

from langchain_core.tools import tool
import yaml

import ros_interface_config as config
from ros_cli_bridge import echo_once, list_nodes, list_services, list_topics, publish_once, topic_hz
from navigation_report import generate_navigation_report
from monitoring_manager import monitoring_manager


AVAILABLE_POINTS = tuple(config.WAYPOINTS.keys())
AVAILABLE_ROUTES = ("test_route", "lake_route", "shore_route")


def _format_options(values: tuple[str, ...]) -> str:
    return ", ".join(values)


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
        "dock点": "dock",
        "home点": "home",
        "家": "home",
        "回家": "home",
    }
    return aliases.get(value, value)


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


def _extract_pose_twist_from_odom(output: str) -> dict[str, float] | None:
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
            "z": float(position.get("z", 0.0)),
            "yaw": _quaternion_to_yaw(orientation),
            "linear_x": float(twist["linear"].get("x", 0.0)),
            "linear_y": float(twist["linear"].get("y", 0.0)),
            "angular_z": float(twist["angular"].get("z", 0.0)),
        }
    except Exception:
        return None


def _extract_twist(output: str) -> dict[str, float] | None:
    msg = _first_yaml_doc(output)
    if not msg:
        return None
    try:
        return {
            "linear_x": float(msg["linear"].get("x", 0.0)),
            "linear_y": float(msg["linear"].get("y", 0.0)),
            "angular_z": float(msg["angular"].get("z", 0.0)),
        }
    except Exception:
        return None


def _extract_hz(output: str) -> str:
    match = re.search(r"average rate:\s*([0-9.]+)", output)
    if match:
        return f"{float(match.group(1)):.2f} Hz"
    if "no new messages" in output.lower():
        return "无新消息"
    if output.startswith("ROS command timed out") or "exited with code 124" in output:
        return "采样超时或消息不足"
    if output.startswith("ROS command "):
        return "无法获取"
    return "未解析"


def _goal_bounds_message(x: float, y: float) -> str:
    bounds = config.MAP_SAFE_BOUNDS
    estimated = "（当前边界为根据 nav.yaml 和 Gazebo world 推算的估算值）" if config.MAP_SAFE_BOUNDS_ESTIMATED else ""
    return (
        f"目标坐标超出地图安全边界，未下发目标。{estimated}\n"
        f"- 当前允许范围: x=[{bounds['min_x']}, {bounds['max_x']}], "
        f"y=[{bounds['min_y']}, {bounds['max_y']}]\n"
        f"- 用户输入坐标: x={x}, y={y}\n"
        f"- 建议使用可用航点: {_format_options(AVAILABLE_POINTS)}"
    )


def _point_within_free_bounds(x: float, y: float) -> bool:
    bounds = config.MAP_SAFE_BOUNDS
    return (
        bounds["min_x"] <= x <= bounds["max_x"]
        and bounds["min_y"] <= y <= bounds["max_y"]
    )


def _format_motion_limit_error(distance_m: float) -> str:
    return (
        f"你请求移动 {distance_m:.2f} m，超过当前手动移动安全上限 "
        f"{config.MAX_MANUAL_MOVE_DISTANCE_M:.2f} m，未下发目标。\n"
        f"建议改为前进 {config.DEFAULT_FORWARD_DISTANCE_M:.0f} 米、"
        f"{config.LARGE_FORWARD_DISTANCE_M:.0f} 米，或者使用去 A 点/去 B 点"
        "这种目标点导航。"
    )


def _format_motion_min_error(distance_m: float) -> str:
    return (
        f"你请求移动 {distance_m:.2f} m，小于当前手动移动最小距离 "
        f"{config.MIN_MANUAL_MOVE_DISTANCE_M:.2f} m，未下发目标。\n"
        f"当前大场景建议使用至少 {config.SMALL_FORWARD_DISTANCE_M:.0f} 米级别的移动。"
    )


def _map_bounds_warning(point: dict[str, float | str]) -> str:
    x = float(point["x"])
    y = float(point["y"])
    if _point_within_free_bounds(x, y):
        return ""
    bounds = config.MAP_SAFE_BOUNDS
    estimated = "当前边界为估算值。" if config.MAP_SAFE_BOUNDS_ESTIMATED else ""
    return (
        "\n警告：该命名航点位于当前 MAP_SAFE_BOUNDS 之外，但命名航点属于受信任配置，"
        "本次不会用手动移动上限拒绝。\n"
        f"- 航点坐标: x={x:.3f}, y={y:.3f}\n"
        f"- 地图安全边界: x=[{bounds['min_x']}, {bounds['max_x']}], "
        f"y=[{bounds['min_y']}, {bounds['max_y']}]\n"
        f"- {estimated}"
    )


@tool
def simulate_query_usv_status() -> str:
    """Query the simulated unmanned surface vessel status.

    Use this when the user asks about battery, position, GPS, planner, current
    mission, health, readiness, or general vessel status. This is a simulation
    only and does not read real ROS state.
    """

    return (
        "Simulated USV status: battery=86%, position=(lat=31.2304, lon=121.4737), "
        "current_task=standby, GPS=3D fix with 12 satellites, planner=ready."
    )


@tool
def simulate_go_to_point(point_name: str) -> str:
    """Send the simulated USV to a named waypoint.

    Valid waypoint names are dock, A, B, and C. Use this only for high-level
    waypoint navigation requests, never for direct thruster, motor, PWM, or
    velocity commands. If the requested waypoint is unknown, return the valid
    waypoint list and ask the user to choose one.
    """

    normalized = point_name.strip()
    if normalized not in AVAILABLE_POINTS:
        return (
            f"Unknown waypoint '{point_name}'. Available waypoints: "
            f"{_format_options(AVAILABLE_POINTS)}."
        )

    return (
        f"Simulated navigation task accepted: USV will go to waypoint "
        f"'{normalized}'. No real vessel motion was commanded."
    )


@tool
def simulate_start_patrol(route_name: str) -> str:
    """Start a simulated patrol along a predefined route.

    Valid route names are test_route, lake_route, and shore_route. Use this for
    high-level patrol or route-following requests. If the requested route is
    unknown, return the valid route list and ask the user to choose one.
    """

    normalized = route_name.strip()
    if normalized not in AVAILABLE_ROUTES:
        return (
            f"Unknown route '{route_name}'. Available routes: "
            f"{_format_options(AVAILABLE_ROUTES)}."
        )

    return (
        f"Simulated patrol task accepted: route='{normalized}', mode=autonomous "
        "high-level mission. No real vessel motion was commanded."
    )


@tool
def simulate_return_home() -> str:
    """Command the simulated USV to return to the dock waypoint.

    Use this for return-home, return-to-dock, go-back, or similar safety and
    recovery requests. This is a high-priority high-level mission command in
    simulation only.
    """

    return (
        "Simulated return-home task accepted: target='dock'. No real vessel "
        "motion was commanded."
    )


@tool
def simulate_stop_mission() -> str:
    """Stop the current simulated USV mission.

    Use this for stop, cancel, pause mission, abort, emergency stop, or urgent
    safety requests. This only stops the simulated mission state and does not
    command real actuators.
    """

    return (
        "Simulated mission stop accepted: current high-level task is now stopped. "
        "No real actuator command was sent."
    )


@tool
def list_available_points() -> str:
    """List valid configured waypoint names for high-level navigation."""

    return f"Available waypoints: {_format_options(AVAILABLE_POINTS)}."


@tool
def list_available_routes() -> str:
    """List valid simulated patrol route names."""

    return f"Available simulated patrol routes: {_format_options(AVAILABLE_ROUTES)}."


def _yaw_to_quaternion(yaw: float) -> dict[str, float]:
    half = yaw / 2.0
    return {"x": 0.0, "y": 0.0, "z": math.sin(half), "w": math.cos(half)}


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


def _twist_yaml(linear_x: float = 0.0, angular_z: float = 0.0) -> str:
    return (
        "linear:\n"
        f"  x: {linear_x}\n"
        "  y: 0.0\n"
        "  z: 0.0\n"
        "angular:\n"
        "  x: 0.0\n"
        "  y: 0.0\n"
        f"  z: {angular_z}"
    )


def _quaternion_to_yaw(orientation: dict[str, float]) -> float:
    x = float(orientation.get("x", 0.0))
    y = float(orientation.get("y", 0.0))
    z = float(orientation.get("z", 0.0))
    w = float(orientation.get("w", 1.0))
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


def _current_pose_from_odom() -> tuple[dict[str, float], float] | str:
    if not config.ODOM_TOPIC:
        return "ODOM_TOPIC is not configured."

    output = echo_once(config.ODOM_TOPIC, timeout=5)
    if output.startswith("ROS command "):
        return output

    try:
        docs = [doc for doc in yaml.safe_load_all(output) if isinstance(doc, dict)]
        odom = docs[0]
        pose = odom["pose"]["pose"]
        position = pose["position"]
        orientation = pose["orientation"]
        yaw = _quaternion_to_yaw(orientation)
    except Exception as exc:
        return (
            f"Failed to parse odometry from {config.ODOM_TOPIC}: "
            f"{type(exc).__name__}: {exc}\nRaw output:\n{output}"
        )

    return (
        {
            "x": float(position["x"]),
            "y": float(position["y"]),
            "z": float(position.get("z", 0.0)),
        },
        yaw,
    )


def _publish_goal(point: dict[str, float | str]) -> str:
    if not config.GOAL_TOPIC or not config.GOAL_MSG_TYPE:
        return (
            "GOAL_TOPIC or GOAL_MSG_TYPE is not configured. Confirm the RViz "
            "goal topic with: rostopic info /move_base_simple/goal"
        )
    if config.GOAL_MSG_TYPE != "geometry_msgs/PoseStamped":
        return (
            f"Unsupported GOAL_MSG_TYPE '{config.GOAL_MSG_TYPE}'. Update "
            "ros_interface_config.py with a supported message builder."
        )
    return publish_once(config.GOAL_TOPIC, config.GOAL_MSG_TYPE, _pose_stamped_yaml(point))


def _send_relative_goal(distance_m: float, label: str) -> str:
    requested_distance = abs(distance_m)
    if requested_distance < config.MIN_MANUAL_MOVE_DISTANCE_M:
        return _format_motion_min_error(requested_distance)
    if requested_distance > config.MAX_MANUAL_MOVE_DISTANCE_M:
        return _format_motion_limit_error(requested_distance)

    pose_result = _current_pose_from_odom()
    if isinstance(pose_result, str):
        return pose_result

    position, yaw = pose_result
    target = {
        "frame_id": config.RELATIVE_GOAL_FRAME,
        "x": position["x"] + distance_m * math.cos(yaw),
        "y": position["y"] + distance_m * math.sin(yaw),
        "yaw": yaw,
    }
    if not _point_within_free_bounds(float(target["x"]), float(target["y"])):
        return (
            "相对移动计算出的目标点超出地图安全边界，未下发目标。\n"
            f"- 当前位姿: x={position['x']:.3f}, y={position['y']:.3f}, yaw={yaw:.3f} rad\n"
            f"- 请求距离: {distance_m:.3f} m\n"
            f"- 计算目标: x={target['x']:.3f}, y={target['y']:.3f}\n"
            + _goal_bounds_message(float(target["x"]), float(target["y"]))
        )
    publish_result = _publish_goal(target)
    return (
        f"{label} relative navigation goal sent via {config.GOAL_TOPIC}.\n"
        f"Current pose from {config.ODOM_TOPIC}: "
        f"x={position['x']:.3f}, y={position['y']:.3f}, yaw={yaw:.3f} rad.\n"
        f"Target pose in {config.RELATIVE_GOAL_FRAME}: "
        f"x={target['x']:.3f}, y={target['y']:.3f}, yaw={yaw:.3f} rad.\n"
        f"{publish_result}"
    )


def _publish_stop() -> str:
    if not config.CMD_VEL_TOPIC or not config.CMD_VEL_MSG_TYPE:
        return "CMD_VEL_TOPIC or CMD_VEL_MSG_TYPE is not configured."
    if config.CMD_VEL_MSG_TYPE != "geometry_msgs/Twist":
        return (
            f"Unsupported CMD_VEL_MSG_TYPE '{config.CMD_VEL_MSG_TYPE}'. Update "
            "ros_interface_config.py with the correct stop command."
        )
    return publish_once(config.CMD_VEL_TOPIC, config.CMD_VEL_MSG_TYPE, _twist_yaml())


@tool
def list_ros_topics() -> str:
    """List current ROS topics by calling rostopic list through the CLI bridge."""

    return list_topics()


@tool
def list_ros_nodes() -> str:
    """List current ROS nodes by calling rosnode list through the CLI bridge."""

    return list_nodes()


@tool
def list_ros_services() -> str:
    """List current ROS services by calling rosservice list through the CLI bridge."""

    return list_services()


@tool
def query_usv_runtime_status() -> str:
    """Query runtime status from configured ROS topics.

    Use this when the user asks about the real running ROS system, current USV
    pose, odometry, GPS, IMU, move_base status, or whether the ROS graph is up.
    This reads topics through ROS CLI and does not import rospy.
    """

    sections = ["ROS topics:", list_topics()]
    for topic_name in config.STATUS_TOPICS:
        if topic_name:
            sections.append(f"\nOne message from {topic_name}:")
            sections.append(echo_once(topic_name, timeout=5))
    return "\n".join(sections)


@tool
def send_goal_to_point(point_name: str) -> str:
    """Send a configured waypoint goal to the same topic used by RViz 2D Nav Goal.

    Use this for real high-level navigation requests such as "go to A", "go to
    dock", or "navigate to waypoint B". Valid waypoint names come from
    ros_interface_config.WAYPOINTS. This publishes a PoseStamped goal to
    /move_base_simple/goal by default and does not directly control thrusters.
    """

    normalized = _normalize_point_name(point_name)
    point = config.WAYPOINTS.get(normalized)
    if point is None:
        return (
            f"未知航点 '{point_name}'。可用航点: "
            f"{_format_options(AVAILABLE_POINTS)}."
        )
    result = _publish_goal(point)
    if result.startswith("ROS command "):
        return f"航点 '{normalized}' 目标下发失败。\n{result}"
    return (
        f"Goal request for '{normalized}' sent via {config.GOAL_TOPIC}.\n"
        f"{result}"
        f"{_map_bounds_warning(point)}"
    )


@tool
def send_goal_to_named_point(point_name: str) -> str:
    """Send a named waypoint goal, accepting common Chinese aliases.

    Use this for "去 A 点", "去 B 点", "返回 dock", "回到 home", "回家", or
    similar named-point navigation requests. Named waypoints are trusted
    configuration and do not use the free-coordinate safety boundary.
    """

    return send_goal_to_point.invoke({"point_name": point_name})


@tool
def send_goal_to_xy(x: float, y: float, yaw: float = 0.0) -> str:
    """Send a free map-frame XY goal after checking configured safety bounds.

    Use this for requests like "去坐标 x=100 y=50" or "去 map 坐标 100, 50".
    Free coordinates are checked against ros_interface_config.MAP_SAFE_BOUNDS.
    """

    target_x = float(x)
    target_y = float(y)
    target_yaw = float(yaw)
    if not _point_within_free_bounds(target_x, target_y):
        return _goal_bounds_message(target_x, target_y)

    point = {
        "frame_id": "map",
        "x": target_x,
        "y": target_y,
        "yaw": target_yaw,
    }
    result = _publish_goal(point)
    if result.startswith("ROS command "):
        return (
            f"自由坐标目标下发失败: x={target_x:.3f}, y={target_y:.3f}, "
            f"yaw={target_yaw:.3f}\n{result}"
        )
    return (
        f"自由坐标目标已通过 {config.GOAL_TOPIC} 下发。\n"
        f"- frame_id: map\n"
        f"- x: {target_x:.3f}, y: {target_y:.3f}, yaw: {target_yaw:.3f}\n"
        f"{result}"
    )


@tool
def move_forward_distance(distance_m: float = config.DEFAULT_FORWARD_DISTANCE_M) -> str:
    """Navigate forward by a requested distance using move_base goal navigation.

    Use this when the user asks to move forward. If the user gives an explicit
    forward distance, for example "往前开200米", "前进 800 米", or "move forward
    1000 meters", use that distance. If the user only says "前进", "往前开",
    "forward", or "move forward" without a distance, use the configured default
    of 200 meters. This reads the current odometry pose, computes a target point
    in front of the USV based on its current yaw, and publishes a PoseStamped
    goal to the RViz 2D Nav Goal topic. It does not directly publish thruster
    commands.
    """

    return _send_relative_goal(abs(float(distance_m)), "Forward")


@tool
def move_backward_distance(distance_m: float = config.DEFAULT_BACKWARD_DISTANCE_M) -> str:
    """Navigate backward by a requested distance using move_base goal navigation.

    Use this when the user asks to move backward. If the user gives an explicit
    backward distance, for example "往后退50米", "后退 100 米", or "move backward
    200 meters", use that distance. If the user only says "后退", "往后退",
    "backward", or "move backward" without a distance, use the configured
    default of 50 meters. This computes a target point behind the current USV
    pose and publishes it to the RViz 2D Nav Goal topic. It does not directly
    publish thruster commands.
    """

    return _send_relative_goal(-abs(float(distance_m)), "Backward")


@tool
def move_forward_safe(distance_m: float = config.DEFAULT_FORWARD_DISTANCE_M) -> str:
    """Move forward through move_base with a conservative default and limit.

    Use this for "前进", "往前开", "直着开", "直着往前开", and explicit forward
    distance commands. Missing distance defaults to 200 meters, and the configured
    single manual movement limit is enforced.
    """

    return _send_relative_goal(abs(float(distance_m)), "Forward")


@tool
def move_backward_safe(distance_m: float = config.DEFAULT_BACKWARD_DISTANCE_M) -> str:
    """Move backward through move_base with a conservative default and limit.

    Use this for "后退", "倒退", "倒着开", "往后开", and explicit backward
    distance commands. Missing distance defaults to 50 meters, and the configured
    single manual movement limit is enforced.
    """

    return _send_relative_goal(-abs(float(distance_m)), "Backward")


@tool
def move_forward_small() -> str:
    """Move forward a little using SMALL_FORWARD_DISTANCE_M.

    Use this for "前进一点" or "稍微往前开" in the large Gazebo water scene.
    """

    return _send_relative_goal(config.SMALL_FORWARD_DISTANCE_M, "Small forward")


@tool
def move_forward_large() -> str:
    """Move forward farther than the default using LARGE_FORWARD_DISTANCE_M.

    Use this for "往前多开一点" or "多往前开一点".
    """

    return _send_relative_goal(config.LARGE_FORWARD_DISTANCE_M, "Large forward")


@tool
def move_backward_small() -> str:
    """Move backward a little using SMALL_BACKWARD_DISTANCE_M.

    Use this for "后退一点" or "稍微往后退".
    """

    return _send_relative_goal(-config.SMALL_BACKWARD_DISTANCE_M, "Small backward")


@tool
def stop_usv_motion() -> str:
    """Stop the USV through the safest configured ROS interface.

    Use this immediately for stop, halt, abort, pause, emergency stop, or "do
    not move" requests. The current project has no dedicated stop service in
    the launch/source analysis, so this publishes a zero geometry_msgs/Twist to
    /cmd_vel by default.
    """

    if config.EMERGENCY_STOP_SERVICE:
        from ros_cli_bridge import call_service

        return call_service(config.EMERGENCY_STOP_SERVICE)
    if config.STOP_SERVICE:
        from ros_cli_bridge import call_service

        return call_service(config.STOP_SERVICE)
    return _publish_stop()


@tool
def stop_usv_safely() -> str:
    """Stop the USV immediately through the safest configured interface."""

    return stop_usv_motion.invoke({})


@tool
def move_forward_short() -> str:
    """Move forward briefly using a very small /cmd_vel command, then stop.

    Use only for simple first-stage "move forward a little" tests. This is
    intentionally conservative: it publishes linear.x=0.2 once, waits about one
    second, then publishes a zero Twist. Do not use it for long autonomous
    motion or low-level actuator control.
    """

    if not config.CMD_VEL_TOPIC or not config.CMD_VEL_MSG_TYPE:
        return "CMD_VEL_TOPIC or CMD_VEL_MSG_TYPE is not configured."
    if config.CMD_VEL_MSG_TYPE != "geometry_msgs/Twist":
        return (
            f"Unsupported CMD_VEL_MSG_TYPE '{config.CMD_VEL_MSG_TYPE}'. The "
            "short forward tool will not run until it is configured safely."
        )

    start_result = publish_once(
        config.CMD_VEL_TOPIC,
        config.CMD_VEL_MSG_TYPE,
        _twist_yaml(linear_x=config.SAFE_FORWARD_LINEAR_X, angular_z=0.0),
    )
    time.sleep(config.SAFE_FORWARD_SECONDS)
    stop_result = _publish_stop()
    return (
        "Conservative forward test command completed.\n"
        f"Forward publish result:\n{start_result}\n"
        f"Stop publish result:\n{stop_result}"
    )


@tool
def return_home() -> str:
    """Return the USV to dock/home using the configured RViz goal topic."""

    result = _publish_goal(config.HOME_POINT)
    if result.startswith("ROS command "):
        return f"Return-home 目标下发失败。\n{result}"
    return f"Return-home goal sent via {config.GOAL_TOPIC}.\n{result}"


def _parse_lines(output: str) -> set[str]:
    if output.startswith("ROS command "):
        return set()
    return {line.strip() for line in output.splitlines() if line.strip()}


def _format_existence_table(required: list[str], actual: set[str], item_type: str) -> tuple[list[str], list[str]]:
    lines = []
    issues = []
    for name in required:
        if name in actual:
            lines.append(f"- {name}: 正常")
        else:
            lines.append(f"- {name}: 未确认")
            issues.append(f"{item_type} 未确认: {name}")
    return lines, issues


def _motion_status_from_samples(odom_output: str, cmd_vel_output: str) -> tuple[list[str], list[str]]:
    lines = []
    issues = []
    odom = _extract_pose_twist_from_odom(odom_output)
    cmd = _extract_twist(cmd_vel_output)

    moving_score = 0
    if odom:
        speed = math.hypot(odom["linear_x"], odom["linear_y"])
        if speed > 0.03 or abs(odom["angular_z"]) > 0.03:
            moving_score += 1
        lines.extend(
            [
                f"- 位置: x={odom['x']:.3f}, y={odom['y']:.3f}, yaw={odom['yaw']:.3f} rad",
                f"- odom 速度: linear.x={odom['linear_x']:.3f} m/s, "
                f"angular.z={odom['angular_z']:.3f} rad/s",
            ]
        )
    else:
        lines.append("- 位置: 无法从 odom 解析")
        issues.append("无法解析 odom 位姿/速度")

    if cmd:
        if abs(cmd["linear_x"]) > 0.03 or abs(cmd["angular_z"]) > 0.03:
            moving_score += 1
        lines.append(
            f"- cmd_vel: linear.x={cmd['linear_x']:.3f} m/s, "
            f"angular.z={cmd['angular_z']:.3f} rad/s"
        )
    else:
        lines.append("- cmd_vel: 无法获取或当前无消息")

    if odom or cmd:
        state = "运动中" if moving_score else "静止"
    else:
        state = "无法判断"
    lines.append(f"- 当前估计状态: {state}")
    return lines, issues


@tool
def check_usv_system_health() -> str:
    """Generate a structured Chinese health report for the running USV ROS graph.

    Use this for system checks, vessel status, "是否正常", "所有信息", or whether
    the USV is currently moving or stopped.
    """

    node_output = list_nodes()
    topic_output = list_topics()
    report = ["# 无人艇系统体检报告", "", "## 1. ROS Master"]
    issues = []

    master_failed = node_output.startswith("ROS command ") or topic_output.startswith("ROS command ")
    if master_failed:
        report.extend(
            [
                "异常",
                "",
                "无法连接 ROS Master。请先确认两个 launch 已启动，并检查 `ROS_MASTER_URI`。",
                "",
                "## 2. 关键节点检查",
                "- 未执行：ROS Master 不可用",
                "",
                "## 3. 关键 Topic 检查",
                "- 未执行：ROS Master 不可用",
                "",
                "## 4. 无人艇当前状态",
                "- 当前估计状态: 无法判断",
                "",
                "## 5. 异常项",
                "- ROS Master 不可用",
                "",
                "## 6. 建议",
                "- 终端 1 启动 `roslaunch usv_world_model usv_env.launch`",
                "- 终端 2 启动 `roslaunch usv_nav usv_test.launch`",
                "- 启动后重新执行系统体检",
            ]
        )
        return "\n".join(report)

    report.append("正常")
    nodes = _parse_lines(node_output)
    topics = _parse_lines(topic_output)

    node_lines, node_issues = _format_existence_table(config.REQUIRED_NODES, nodes, "关键节点")
    topic_lines, topic_issues = _format_existence_table(config.REQUIRED_TOPICS, topics, "关键 Topic")
    issues.extend(node_issues)
    issues.extend(topic_issues)

    report.extend(["", "## 2. 关键节点检查", *node_lines])

    report.extend(["", "## 3. 关键 Topic 检查"])
    hz_results = {}
    for topic_name in config.HEALTH_HZ_TOPICS:
        if topic_name in topics:
            hz_results[topic_name] = _extract_hz(topic_hz(topic_name, duration=5))
    for topic_name in config.REQUIRED_TOPICS:
        if topic_name in topics:
            suffix = f"，频率 {hz_results[topic_name]}" if topic_name in hz_results else ""
            report.append(f"- {topic_name}: 存在{suffix}")
        else:
            report.append(f"- {topic_name}: 未确认")

    odom_output = echo_once(config.ODOM_TOPIC, timeout=5) if config.ODOM_TOPIC in topics else ""
    cmd_output = echo_once(config.CMD_VEL_TOPIC, timeout=3) if config.CMD_VEL_TOPIC in topics else ""
    status_output = (
        echo_once(config.MOVE_BASE_STATUS_TOPIC, timeout=3)
        if config.MOVE_BASE_STATUS_TOPIC in topics
        else ""
    )
    scan_output = echo_once(config.SCAN_TOPIC, timeout=3) if config.SCAN_TOPIC in topics else ""
    gps_output = echo_once(config.GPS_TOPIC, timeout=3) if config.GPS_TOPIC in topics else ""
    imu_output = echo_once(config.IMU_TOPIC, timeout=3) if config.IMU_TOPIC in topics else ""

    motion_lines, motion_issues = _motion_status_from_samples(odom_output, cmd_output)
    issues.extend(motion_issues)

    report.extend(["", "## 4. 无人艇当前状态", *motion_lines])
    report.append(
        "- move_base 状态: "
        + ("已获取一帧状态消息" if status_output and not status_output.startswith("ROS command ") else "无法获取")
    )
    report.append(
        "- 激光雷达: "
        + ("已获取一帧 scan" if scan_output and not scan_output.startswith("ROS command ") else "无法获取")
    )
    report.append(
        "- GPS: "
        + ("已获取一帧 fix" if gps_output and not gps_output.startswith("ROS command ") else "无法获取")
    )
    report.append(
        "- IMU: "
        + ("已获取一帧 imu" if imu_output and not imu_output.startswith("ROS command ") else "无法获取")
    )

    report.extend(["", "## 5. 异常项"])
    if issues:
        report.extend(f"- {issue}" for issue in issues)
    else:
        report.append("- 未发现明确异常；仍建议结合 RViz/Gazebo 画面确认运动效果。")

    report.extend(["", "## 6. 建议"])
    if issues:
        report.append("- 先处理未确认的关键节点/topic，再测试导航目标下发。")
        report.append("- 若目标已下发但船不动，继续检查 move_base status、local_plan、cmd_vel 和 odom。")
    else:
        report.append("- 系统基本链路可用，可以继续测试目标点导航或生成按需实验报告。")

    return "\n".join(report)


@tool
def run_navigation_with_report(
    target: str,
    duration_seconds: int = config.DEFAULT_REPORT_DURATION_SECONDS,
) -> str:
    """Send a navigation target and generate a bounded Markdown experiment report.

    Use this only when the user explicitly asks to generate/save a report,
    record the experiment, evaluate this run, or analyze the navigation effect.
    If the user only asks to go to a target, do not use this tool.
    """

    return generate_navigation_report(target=target, duration_seconds=duration_seconds)


@tool
def start_intelligent_monitoring() -> str:
    """Start continuous intelligent monitoring in a background thread.

    Use this when the user says "开始智能监控", "开始监控", "监控一下无人艇", or
    "帮我盯着运行状态". This is not a one-time health check.
    """

    return monitoring_manager.start()


@tool
def stop_intelligent_monitoring() -> str:
    """Stop continuous intelligent monitoring and generate a Markdown report."""

    return monitoring_manager.stop()


@tool
def get_monitoring_status() -> str:
    """Return whether intelligent monitoring is running and its sample count."""

    return monitoring_manager.status_text()


USV_TOOLS = [
    list_ros_topics,
    list_ros_nodes,
    list_ros_services,
    check_usv_system_health,
    query_usv_runtime_status,
    send_goal_to_point,
    send_goal_to_named_point,
    send_goal_to_xy,
    move_forward_distance,
    move_backward_distance,
    move_forward_safe,
    move_backward_safe,
    move_forward_small,
    move_forward_large,
    move_backward_small,
    stop_usv_motion,
    stop_usv_safely,
    move_forward_short,
    return_home,
    run_navigation_with_report,
    start_intelligent_monitoring,
    stop_intelligent_monitoring,
    get_monitoring_status,
    list_available_points,
    list_available_routes,
    simulate_query_usv_status,
    simulate_go_to_point,
    simulate_start_patrol,
    simulate_return_home,
    simulate_stop_mission,
]
