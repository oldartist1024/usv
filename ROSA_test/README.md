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
- `navigation_report.py`: sends a requested target and writes bounded Markdown
  navigation experiment reports under `reports/`.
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
- System health report: `check_usv_system_health`
- Go to waypoint: `send_goal_to_point`, `send_goal_to_named_point`
- Go to map XY: `send_goal_to_xy`
- Move forward/backward by distance: `move_forward_distance`,
  `move_backward_distance`, `move_forward_safe`, `move_backward_safe`
- Return home/dock: `return_home`
- Stop: `stop_usv_motion`, `stop_usv_safely`
- Conservative forward test: `move_forward_short`
- Navigation report on explicit request: `run_navigation_with_report`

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
前进
往前开
直着往前开
前进一点
往前多开一点
前进 200 米
前进 1000 米
后退
倒着开
后退 50 米
去 A 点
去 B 点
返回 dock
去坐标 x=100 y=50
帮我检查当前无人艇系统是否正常
现在船是在运动还是静止？
去 A 点，并生成本次行驶实验报告
有哪些可用航点？
```

## Safety Notes

- `run_agent.sh` does not start ROS launch files. Start them in separate
  terminals.
- Default manual forward/backward requests without an explicit distance use
  200 meters forward and 50 meters backward.
- In this large scene, `前进一点` uses 80 meters and `往前多开一点` uses
  800 meters, enough to place a goal beyond long obstacle rows in the waterway
  when the current heading is suitable.
- `move_forward_distance` and `move_backward_distance` do not drive thrusters
  directly. They read the current odometry pose, compute a target point ahead
  or behind the USV, and publish a `PoseStamped` goal to `/move_base_simple/goal`.
- Relative distance commands are capped by `MAX_MANUAL_MOVE_DISTANCE_M` in
  `ros_interface_config.py`; the current single manual movement limit is 1500 m.
- Named waypoints from `WAYPOINTS` are trusted configuration. Free XY goals are
  checked against `MAP_SAFE_BOUNDS` before publishing.
- Relative forward/backward moves also check that the computed target remains
  inside `MAP_SAFE_BOUNDS`. The current bounds are estimated from `nav.yaml`
  and the Gazebo world file.
- `move_forward_short` publishes only `linear.x=0.2` once, waits about one
  second, then publishes a zero Twist. It is intended only for explicit short
  `/cmd_vel` smoke tests, not normal manual forward commands.
- `stop_usv_motion` currently publishes zero Twist to `/cmd_vel`.
- Reports are generated only when the user explicitly asks to generate/save a
  report, record the experiment, evaluate the run, or analyze the result.
- Navigation reports are saved under `ROSA_test/reports/`.
- Do not expose direct thruster topics to the language model.

## Suggested Acceptance Tests

Natural-language motion:

```text
前进
往前开
直着往前开
前进一点
往前多开一点
前进 200 米
前进 1000 米
倒退
倒着开
后退 50 米
去 A 点
去 B 点
返回 dock
停止
停下
别动
急停
```

System health:

```text
帮我检查当前无人艇系统是否正常
检查一下船的状态
现在船是在运动还是静止？
当前无人艇所有信息都给我看一下
```

On-demand reports:

```text
去 A 点
去 A 点，并生成本次行驶实验报告
返回 dock
返回 dock，并记录本次实验
去坐标 x=100 y=50，并帮我分析这次运行效果
```

## Scale Notes

- Cora collision size from `cora.urdf.xacro`: about 12.21 m long, 3.58 m wide,
  and 2.84 m high.
- `usv_myworld.world` uses an ocean wave field with size 1000 x 1000 m.
- `nav.yaml` uses a 4000 x 4192 image at 0.2 m/px, covering about
  800 x 838.4 m from origin [-100, -100].
- `MAP_SAFE_BOUNDS` is a conservative estimated union of the nav map and Gazebo
  world coordinates: x=[-1050, 700], y=[-440, 738.4]. This includes the current
  spawn area around x=-950 and the nav map's positive coordinate area. If
  RViz/Gazebo coordinates differ in your run, adjust this value in
  `ros_interface_config.py`.

## Future Integration Point

The current bridge is CLI-based to avoid Python 3.9 importing ROS Noetic
Python 3.8 modules. Later, `ros_cli_bridge.py` can be replaced or supplemented
with a small Python 3.8 `rospy` bridge process, `rosbridge`, or action/service
wrappers while keeping ROSA tools at the high-level mission-command boundary.

Do not map natural language directly to thrusters, motors, PWM, `/cmd_vel`, or
other low-level actuator commands.
