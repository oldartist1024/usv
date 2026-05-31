"""Smoke test for the ROS CLI bridge without going through ROSA."""

from __future__ import annotations

import ros_interface_config as config
from ros_cli_bridge import echo_once, list_nodes, list_services, list_topics, publish_once
from usv_tools import stop_usv_motion


def print_section(title: str, body: str) -> None:
    print(f"\n===== {title} =====")
    print(body)


def main() -> int:
    print_section("rostopic list", list_topics())
    print_section("rosnode list", list_nodes())
    print_section("rosservice list", list_services())

    if config.ODOM_TOPIC:
        print_section(f"echo once {config.ODOM_TOPIC}", echo_once(config.ODOM_TOPIC, timeout=5))
    else:
        print_section("odom", "ODOM_TOPIC is not configured.")

    if config.CMD_VEL_TOPIC and config.CMD_VEL_MSG_TYPE == "geometry_msgs/Twist":
        print_section("safe stop command", stop_usv_motion.invoke({}))
    elif config.CMD_VEL_TOPIC:
        print_section(
            "safe stop command",
            f"CMD_VEL_MSG_TYPE {config.CMD_VEL_MSG_TYPE!r} is not supported by this test.",
        )
    else:
        print_section("safe stop command", "CMD_VEL_TOPIC is not configured.")

    if config.GOAL_TOPIC:
        print_section("goal topic configured", f"{config.GOAL_TOPIC} ({config.GOAL_MSG_TYPE})")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
