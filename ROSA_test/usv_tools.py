"""USV tools for ROSA.

The real ROS tools deliberately do not import rospy. They use ros_cli_bridge,
which calls ROS Noetic command-line tools through subprocess.
"""

from __future__ import annotations

import math
import time

from langchain_core.tools import tool
import yaml

import ros_interface_config as config
from ros_cli_bridge import echo_once, list_nodes, list_services, list_topics, publish_once


AVAILABLE_POINTS = tuple(config.WAYPOINTS.keys())
AVAILABLE_ROUTES = ("test_route", "lake_route", "shore_route")


def _format_options(values: tuple[str, ...]) -> str:
    return ", ".join(values)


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
    if abs(distance_m) <= 0.0:
        return "Distance must be non-zero."
    if abs(distance_m) > config.MAX_RELATIVE_GOAL_DISTANCE_M:
        return (
            f"Requested distance {distance_m:.2f} m exceeds the configured safety "
            f"limit of {config.MAX_RELATIVE_GOAL_DISTANCE_M:.2f} m."
        )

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

    normalized = point_name.strip()
    point = config.WAYPOINTS.get(normalized)
    if point is None:
        return (
            f"Unknown waypoint '{point_name}'. Available waypoints: "
            f"{_format_options(AVAILABLE_POINTS)}."
        )
    result = _publish_goal(point)
    return f"Goal request for '{normalized}' sent via {config.GOAL_TOPIC}.\n{result}"


@tool
def move_forward_distance(distance_m: float) -> str:
    """Navigate forward by a requested distance using move_base goal navigation.

    Use this when the user gives an explicit forward distance, for example
    "往前开10米", "前进 5 米", or "move forward 3 meters". This reads the current
    odometry pose, computes a target point in front of the USV based on its
    current yaw, and publishes a PoseStamped goal to the RViz 2D Nav Goal topic.
    It does not directly publish thruster commands.
    """

    return _send_relative_goal(abs(float(distance_m)), "Forward")


@tool
def move_backward_distance(distance_m: float) -> str:
    """Navigate backward by a requested distance using move_base goal navigation.

    Use this when the user gives an explicit backward distance, for example
    "往后退10米", "后退 5 米", or "move backward 3 meters". This computes a target
    point behind the current USV pose and publishes it to the RViz 2D Nav Goal
    topic. It does not directly publish thruster commands.
    """

    return _send_relative_goal(-abs(float(distance_m)), "Backward")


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
    return f"Return-home goal sent via {config.GOAL_TOPIC}.\n{result}"


USV_TOOLS = [
    list_ros_topics,
    list_ros_nodes,
    list_ros_services,
    query_usv_runtime_status,
    send_goal_to_point,
    move_forward_distance,
    move_backward_distance,
    stop_usv_motion,
    move_forward_short,
    return_home,
    list_available_points,
    list_available_routes,
    simulate_query_usv_status,
    simulate_go_to_point,
    simulate_start_patrol,
    simulate_return_home,
    simulate_stop_mission,
]
