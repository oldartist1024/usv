"""Central ROS interface configuration for the USV ROS CLI bridge.

Values here are based on the current launch/source analysis:

- RViz 2D Nav Goal publishes to /move_base_simple/goal.
- move_base consumes that PoseStamped goal and publishes /cmd_vel.
- usv_cmd_vel/control_pid subscribes /cmd_vel and converts it to thruster
  commands.
- robot_localization publishes fused odometry under the cora namespace.
"""

from __future__ import annotations


GOAL_TOPIC = "/move_base_simple/goal"
GOAL_MSG_TYPE = "geometry_msgs/PoseStamped"

CMD_VEL_TOPIC = "/cmd_vel"
CMD_VEL_MSG_TYPE = "geometry_msgs/Twist"

ODOM_TOPIC = "/cora/robot_localization/odometry/filtered"
STATUS_TOPICS = [
    "/cora/robot_localization/odometry/filtered",
    "/cora/sensors/gps/gps/fix",
    "/cora/sensors/imu/imu/data",
    "/move_base/status",
]

HOME_POINT = {
    "frame_id": "map",
    "x": 0.0,
    "y": 0.0,
    "yaw": 0.0,
}

WAYPOINTS = {
    "dock": HOME_POINT,
    "home": HOME_POINT,
    "A": {"frame_id": "map", "x": 10.0, "y": 0.0, "yaw": 0.0},
    "B": {"frame_id": "map", "x": 20.0, "y": 5.0, "yaw": 0.0},
    "C": {"frame_id": "map", "x": 5.0, "y": 15.0, "yaw": 0.0},
}

STOP_SERVICE = None
EMERGENCY_STOP_SERVICE = None

SAFE_FORWARD_LINEAR_X = 0.2
SAFE_FORWARD_SECONDS = 1.0

# Relative navigation converts commands like "move forward 10 meters" into a
# PoseStamped goal computed from the current odometry pose.
RELATIVE_GOAL_FRAME = "map"
MAX_RELATIVE_GOAL_DISTANCE_M = 100.0
