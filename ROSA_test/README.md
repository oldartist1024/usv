# ROSA Test

This directory is an isolated ROSA / LLM Agent test project for the USV
workspace. ROSA runs in Python 3.9 and does not import `rospy`; real ROS Noetic
access goes through a subprocess-based ROS CLI bridge.

## Goal

Validate this path:

```text
natural language input
  -> ROSA Agent
  -> DeepSeek OpenAI-compatible API
  -> custom LangChain tools
  -> ROS CLI bridge
  -> existing ROS Noetic simulation
```

## Files

- `proxy_utils.py`: removes unsupported `socks://` values from `ALL_PROXY` and
  `all_proxy` for the current Python process only.
- `test_api.py`: checks that the DeepSeek API settings in `.env` work.
- `ros_cli_bridge.py`: subprocess wrapper for `rostopic`, `rosnode`, and
  `rosservice` commands after sourcing ROS environments.
- `ros_interface_config.py`: central topic, message type, waypoint, and safety
  configuration.
- `usv_tools.py`: ROS CLI tools plus clearly named `simulate_*` fallback tools.
- `usv_prompts.py`: ROSA robot-specific system prompts.
- `test_ros_cli_bridge.py`: direct bridge smoke test without ROSA.
- `test_rosa_tool.py`: interactive tool-selection test.
- `agent_main.py`: cleaner entry point for the ROS CLI bridge agent.
- `run_agent.sh`: activates `.venv`, clears invalid proxy variables, and starts
  `agent_main.py`.

## Environment

`.env` should contain:

```dotenv
LLM_PROVIDER=openai
OPENAI_API_KEY=your_key_here
OPENAI_BASE_URL=https://api.deepseek.com
OPENAI_MODEL=deepseek-v4-flash
```

Do not commit `.env`.

## Run

```bash
cd ~/usv/ROSA_test
source .venv/bin/activate
unset ALL_PROXY all_proxy
python test_api.py
```

Start the ROS CLI bridge ROSA tool test:

```bash
cd ~/usv/ROSA_test
./run_agent.sh
```

Or run the tool-selection test directly:

```bash
cd ~/usv/ROSA_test
source .venv/bin/activate
unset ALL_PROXY all_proxy
python test_rosa_tool.py
```

Try:

```text
现在无人船状态怎么样？
去 A 点
去一个不存在的点
开始 test_route 巡航
返回码头
停止当前任务
有哪些可用航点？
有哪些可用路线？
```

## ROS Launch Analysis

Main launch chain:

- `src/usv_world_model/launch/usv_env.launch`
  - Includes `gazebo_ros/launch/empty_world.launch` with
    `usv_world_model/worlds/usv_myworld.world`.
  - Loads `usv_world_model/urdf/cora.xacro` into `/cora/robot_description`.
  - Starts `gazebo_ros/spawn_model`.
  - Includes `usv_world_model/launch/usv_rviz.launch`.
  - Includes `usv_pub_odom/launch/localization.launch`.
  - Starts `usv_cmd_vel/control_pid`.
- `src/usv_world_model/launch/usv_rviz.launch`
  - Starts `rviz`.
  - Starts `/cora/joint_state_publisher`.
  - Starts `/cora/robot_state_publisher`.
- `src/usv_pub_odom/launch/localization.launch`
  - Starts `/cora/robot_localization/ekf_localization`.
  - Starts `/cora/robot_localization/navsat_transform_node`.
- `src/usv_nav/launch/usv_test.launch`
  - Includes `usv_nav/launch/usv_map_server.launch`.
  - Starts static TF `/map -> /cora/odom`.
  - Includes `usv_nav/launch/usv_path.launch`.
- `src/usv_nav/launch/usv_path.launch`
  - Starts `move_base`.
  - Loads global/local costmap and `TrajectoryPlannerROS` params.
  - Remaps `move_base` `/odom` input to
    `/cora/robot_localization/odometry/filtered`.

Confirmed interfaces from launch/source/RViz configs:

- RViz 2D Nav Goal topic: `/move_base_simple/goal`
- Goal message type: `geometry_msgs/PoseStamped`
- RViz clicked point topic: `/clicked_point`
- Planner node: `move_base`
- Global planner output: `/move_base/NavfnROS/plan`
- Local planner output: `/move_base/TrajectoryPlannerROS/local_plan`
- Costmaps: `/move_base/global_costmap/costmap`,
  `/move_base/local_costmap/costmap`
- Obstacle input: `/cora/sensors/lidars/front_lidar/scan`
- Local planner: `TrajectoryPlannerROS`
- Velocity control topic from `move_base`: `/cmd_vel`
- `control_pid` subscribes `/cmd_vel` and
  `/cora/robot_localization/odometry/filtered`
- Final actuator topics from `control_pid`:
  `/cora/thrusters/left_thrust_cmd`,
  `/cora/thrusters/right_thrust_cmd`
- Odometry/status topic:
  `/cora/robot_localization/odometry/filtered`
- GPS topic: `/cora/sensors/gps/gps/fix`
- IMU topic: `/cora/sensors/imu/imu/data`

Stop strategy:

- No dedicated stop/emergency service was found in the launch/source scan.
- First-stage stop uses a zero `geometry_msgs/Twist` on `/cmd_vel`.
- ROSA is not given tools to publish directly to thruster or PWM topics.

ROSA tool mapping:

- Topic query: `list_ros_topics`
- Node query: `list_ros_nodes`
- Service query: `list_ros_services`
- Runtime status: `query_usv_runtime_status`
- Go to waypoint: `send_goal_to_point`
- Move forward/backward by distance: `move_forward_distance`,
  `move_backward_distance`
- Return home/dock: `return_home`
- Stop: `stop_usv_motion`
- Conservative forward test: `move_forward_short`

## Run With ROS

Terminal 1:

```bash
cd ~/usv
source /opt/ros/noetic/setup.bash
source devel/setup.bash
roslaunch usv_world_model usv_env.launch
```

Terminal 2:

```bash
cd ~/usv
source /opt/ros/noetic/setup.bash
source devel/setup.bash
roslaunch usv_nav usv_test.launch
```

Terminal 3:

```bash
cd ~/usv/ROSA_test
source .venv/bin/activate
env -u ALL_PROXY -u all_proxy python test_ros_cli_bridge.py
```

Terminal 4:

```bash
cd ~/usv/ROSA_test
./run_agent.sh
```

Try:

```text
当前有哪些 ROS topic？
当前有哪些 ROS node？
查看无人艇运行状态
停止无人艇
前进一下
往前开10米
后退5米
去 A 点
返回 dock
有哪些可用航点？
```

## Safety Notes

- `run_agent.sh` does not start ROS launch files. Start them in separate
  terminals.
- `move_forward_short` publishes only `linear.x=0.2` once, waits about one
  second, then publishes a zero Twist.
- `move_forward_distance` and `move_backward_distance` do not drive thrusters
  directly. They read the current odometry pose, compute a target point ahead
  or behind the USV, and publish a `PoseStamped` goal to `/move_base_simple/goal`.
- Relative distance commands are capped by `MAX_RELATIVE_GOAL_DISTANCE_M` in
  `ros_interface_config.py`.
- `stop_usv_motion` currently publishes zero Twist to `/cmd_vel`.
- Do not expose direct thruster topics to the language model.

## Future Integration Point

The current bridge is CLI-based to avoid Python 3.9 importing ROS Noetic
Python 3.8 modules. Later, `ros_cli_bridge.py` can be replaced or supplemented
with a small Python 3.8 `rospy` bridge process, `rosbridge`, or action/service
wrappers while keeping ROSA tools at the high-level mission-command boundary.

Do not map natural language directly to thrusters, motors, PWM, `/cmd_vel`, or
other low-level actuator commands.
