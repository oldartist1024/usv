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
MOVE_BASE_STATUS_TOPIC = "/move_base/status"
SCAN_TOPIC = "/cora/sensors/lidars/front_lidar/scan"
GPS_TOPIC = "/cora/sensors/gps/gps/fix"
IMU_TOPIC = "/cora/sensors/imu/imu/data"

HOME_POINT = {
    "frame_id": "map",
    "x": 0.0,
    "y": 0.0,
    "yaw": 0.0,
}

WAYPOINTS = {
    "dock": HOME_POINT,
    "home": HOME_POINT,
    "A": {"frame_id": "map", "x": 100.0, "y": 0.0, "yaw": 0.0},
    "B": {"frame_id": "map", "x": 200.0, "y": 50.0, "yaw": 0.0},
    "C": {"frame_id": "map", "x": 50.0, "y": 150.0, "yaw": 0.0},
}

STOP_SERVICE = None
EMERGENCY_STOP_SERVICE = None

SAFE_FORWARD_LINEAR_X = 0.2
SAFE_FORWARD_SECONDS = 1.0

# Relative navigation converts commands like "move forward 200 meters" into a
# PoseStamped goal computed from the current odometry pose.
RELATIVE_GOAL_FRAME = "map"
DEFAULT_FORWARD_DISTANCE_M = 200.0
DEFAULT_BACKWARD_DISTANCE_M = 50.0
SMALL_FORWARD_DISTANCE_M = 80.0
SMALL_BACKWARD_DISTANCE_M = 20.0
LARGE_FORWARD_DISTANCE_M = 800.0
MIN_MANUAL_MOVE_DISTANCE_M = 2.0
MAX_MANUAL_MOVE_DISTANCE_M = 1500.0

# Estimated from both:
# - nav.yaml: 4000x4192 px at 0.2 m/px with origin [-100, -100]
# - usv_env.launch/world: spawn x=-950 y=-25, ocean pose/size around x=-545,
#   y=60, size=1000x1000, and obstacles around x=-999..231.
# The map/Gazebo frames appear to use different offsets in this project, so
# this is a conservative union intended to avoid false rejections.
MAP_SAFE_BOUNDS_ESTIMATED = True
MAP_SAFE_BOUNDS = {
    "min_x": -1050.0,
    "max_x": 700.0,
    "min_y": -440.0,
    "max_y": 738.4,
}

# Backward-compatible aliases for older tools/tests.
MAX_RELATIVE_GOAL_DISTANCE_M = MAX_MANUAL_MOVE_DISTANCE_M
FREE_GOAL_BOUNDS = {
    "x_min": MAP_SAFE_BOUNDS["min_x"],
    "x_max": MAP_SAFE_BOUNDS["max_x"],
    "y_min": MAP_SAFE_BOUNDS["min_y"],
    "y_max": MAP_SAFE_BOUNDS["max_y"],
}

REQUIRED_NODES = [
    "/gazebo",
    "/rviz",
    "/move_base",
    "/map_server",
    "/cora/robot_localization/ekf_localization",
    "/cora/robot_localization/navsat_transform_node",
]

REQUIRED_TOPICS = [
    GOAL_TOPIC,
    CMD_VEL_TOPIC,
    ODOM_TOPIC,
    MOVE_BASE_STATUS_TOPIC,
    "/move_base/NavfnROS/plan",
    "/move_base/TrajectoryPlannerROS/local_plan",
    "/tf",
    "/tf_static",
    "/map",
    SCAN_TOPIC,
]

HEALTH_HZ_TOPICS = [
    ODOM_TOPIC,
    SCAN_TOPIC,
    CMD_VEL_TOPIC,
    MOVE_BASE_STATUS_TOPIC,
]

REPORTS_DIR = "reports"
DEFAULT_REPORT_DURATION_SECONDS = 30
MAX_REPORT_DURATION_SECONDS = 120
REPORT_SAMPLE_INTERVAL_SECONDS = 2

MONITORING_REPORTS_DIR = "reports/monitoring"
MONITORING_SAMPLE_INTERVAL_SECONDS = 2
MONITORING_SAMPLE_TIMEOUT_SECONDS = 2
THRUSTER_TOPICS = [
    "/cora/thrusters/left_thrust_cmd",
    "/cora/thrusters/right_thrust_cmd",
]
MONITORING_TOPICS = [
    ODOM_TOPIC,
    CMD_VEL_TOPIC,
    MOVE_BASE_STATUS_TOPIC,
    "/move_base/NavfnROS/plan",
    "/move_base/TrajectoryPlannerROS/local_plan",
    SCAN_TOPIC,
    *THRUSTER_TOPICS,
]
