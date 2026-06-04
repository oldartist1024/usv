# ROSA_test 无人艇 Agent 与上位机

`ROSA_test` 是 `~/usv` 工作空间中独立的 ROSA / DeepSeek / LLM Agent 工程。它使用 Python 3.9 虚拟环境，不进入 catkin build；原 ROS Noetic 工程仍使用 Ubuntu 20.04 系统 Python 3.8。

## 项目目录

```text
~/usv/
├── src/                 # 原 ROS Noetic 无人艇包
├── build/
├── devel/
└── ROSA_test/           # ROSA Agent、ROS CLI bridge、PyQt 上位机
    ├── .venv/           # Python 3.9.5，仅供 ROSA/PyQt 使用
    ├── agent_main.py
    ├── gui_app.py
    ├── monitoring_manager.py
    ├── navigation_report.py
    ├── reports/
    │   └── monitoring/
    └── run_agent.sh / run_gui.sh
```

## 环境说明

- ROS Noetic 的 `rospy` 依赖系统 Python 3.8。
- ROSA / DeepSeek / PyQt 使用 `ROSA_test/.venv` 中的 Python 3.9.5。
- 为避免 Python 版本污染，ROSA_test 不直接 `import rospy`。
- ROS 访问统一通过 `ros_cli_bridge.py` 调用 `rostopic`、`rosnode`、`rosservice` 等 CLI。
- `.env` 中配置 DeepSeek OpenAI-compatible API，但不要提交 API Key。
- 如果环境里有 `ALL_PROXY=socks://...`，`run_agent.sh` 和 `run_gui.sh` 会清理当前进程的 `ALL_PROXY/all_proxy`，避免 httpx 代理报错。

`.env` 示例：

```dotenv
LLM_PROVIDER=openai
OPENAI_API_KEY=your_key_here
OPENAI_BASE_URL=https://api.deepseek.com
OPENAI_MODEL=deepseek-v4-flash
```

## 传统 ROS 功能

| 功能 | 启动方式/接口 | 说明 | 状态 |
|---|---|---|---|
| Gazebo 仿真环境 | `roslaunch usv_world_model usv_env.launch` | 加载 world、Cora 模型、传感器、控制节点 | 已实现 |
| RViz 可视化 | `usv_env.launch` include `usv_rviz.launch` | 显示地图、TF、模型和导航状态 | 已实现 |
| RViz 设置目标点 | `/move_base_simple/goal` | RViz 2D Nav Goal 发布 `PoseStamped` | 已实现 |
| 地图加载 | `roslaunch usv_nav usv_test.launch` | `map_server` 加载 `nav.yaml/nav.pgm` | 已实现 |
| 全局路径规划 | `/move_base/NavfnROS/plan` | move_base 全局规划路径 | 已实现 |
| 局部避障 | `/move_base/TrajectoryPlannerROS/local_plan` | 基于局部代价地图和激光雷达避障 | 已实现 |
| 速度输出 | `/cmd_vel` | move_base 输出 `geometry_msgs/Twist` | 已实现 |
| 推进器控制 | `/cora/thrusters/left_thrust_cmd`、`right_thrust_cmd` | `control_pid` 将 `/cmd_vel` 转为左右推进器命令 | 已实现 |
| 融合定位 | `/cora/robot_localization/odometry/filtered` | EKF 融合 GPS/IMU | 已实现 |
| 传感器输入 | GPS、IMU、front lidar scan | 为定位与 costmap 提供数据 | 已实现 |
| ROS 状态查看 | `rostopic/rosnode/rosservice` | 查看 `/odom`、`/cmd_vel`、`/move_base/status` 等 | 已实现 |

## 自然语言 Agent 指令

| 指令示例 | 调用能力/tool | 说明 | 风险等级 |
|---|---|---|---|
| 当前有哪些 ROS topic？ | `list_ros_topics` | 只读查询 | 低 |
| 当前有哪些 ROS node？ | `list_ros_nodes` | 只读查询 | 低 |
| 当前有哪些 ROS service？ | `list_ros_services` | 只读查询 | 低 |
| 帮我检查当前无人艇系统是否正常 | `check_usv_system_health` | 一次性系统体检 | 低 |
| 现在船是在运动还是静止？ | `check_usv_system_health` | 解析 odom/cmd_vel 判断运动状态 | 低 |
| 去 A 点 / 去 B 点 | `send_goal_to_named_point` | 命名航点导航，不受手动距离上限限制 | 中 |
| 去坐标 x=100 y=50 | `send_goal_to_xy` | 自由坐标导航，受 `MAP_SAFE_BOUNDS` 限制 | 中 |
| 前进 / 往前开 | `move_forward_safe` | 默认前进 200 m | 中 |
| 前进一点 | `move_forward_small` | 前进 80 m | 中 |
| 往前多开一点 | `move_forward_large` | 前进 800 m | 中 |
| 后退 / 倒着开 | `move_backward_safe` | 默认后退 50 m | 中 |
| 停止 / 急停 / 别动 | `stop_usv_safely` | 发布安全停止命令 | 高 |
| 去 A 点，并生成本次行驶实验报告 | `run_navigation_with_report` | 下发目标并采样生成 Markdown 报告 | 中 |
| 开始智能监控 | `start_intelligent_monitoring` | 后台持续采样 ROS 状态 | 低 |
| 停止智能监控 | `stop_intelligent_monitoring` | 停止采样并生成监控报告 | 低 |
| 启动 PyQt 上位机 | `./run_gui.sh` | 图形化 Agent 控制台 + ROS 状态面板 | 低 |

## 启动方式

终端 1，启动 Gazebo / 模型 / RViz / 定位 / 控制：

```bash
cd ~/usv
source /opt/ros/noetic/setup.bash
source devel/setup.bash
roslaunch usv_world_model usv_env.launch
```

终端 2，启动地图和 move_base：

```bash
cd ~/usv
source /opt/ros/noetic/setup.bash
source devel/setup.bash
roslaunch usv_nav usv_test.launch
```

终端 3，启动终端 Agent：

```bash
cd ~/usv/ROSA_test
./run_agent.sh
```

终端 3 或 4，启动 PyQt GUI：

```bash
cd ~/usv/ROSA_test
./run_gui.sh
```

## PyQt 上位机

GUI 文件：

- `gui_app.py`：主窗口，包含 Agent 控制台、ROS 状态面板和日志区。
- `gui_widgets.py`：状态面板和日志组件。
- `gui_worker.py`：后台 worker，避免 Agent 或 ROS CLI 调用卡住主线程。
- `run_gui.sh`：激活 `.venv` 并启动 GUI。

GUI 左侧是 Agent 对话，右侧显示 ROS Master、关键 node/topic、位置、速度、运动状态、move_base、cmd_vel、odom、监控状态和最近报告路径。安全停止按钮会直接调用停止工具，避免等待 LLM 响应。

## 智能监控

终端 Agent 或 GUI 中输入：

```text
开始智能监控
```

系统会在后台每 2 秒采样一次 ROS 状态，包括 master、关键 node/topic、odom、cmd_vel、move_base plan/status、scan 和左右推进器输出。

停止并生成报告：

```text
停止智能监控
```

监控报告目录：

```text
~/usv/ROSA_test/reports/monitoring/
```

## 行驶报告

只有用户明确要求“生成实验报告 / 记录本次实验 / 分析这次运行效果”时，才会生成行驶报告。普通 `去 A 点` 只下发目标点。

行驶报告目录：

```text
~/usv/ROSA_test/reports/
```

## 距离和安全限制

- 默认前进：200 m
- 前进一点：80 m
- 往前多开一点：800 m
- 默认后退：50 m
- 单次手动移动上限：1500 m
- 自由坐标和相对移动计算出的目标点会检查 `MAP_SAFE_BOUNDS`
- 命名航点 `A/B/C/dock/home` 是受信任配置，不受手动距离上限限制

当前 `MAP_SAFE_BOUNDS` 是根据 `nav.yaml` 和 Gazebo world 估算的保守并集：

```text
x=[-1050, 700]
y=[-440, 738.4]
```

如果 RViz/Gazebo 坐标和实际运行不一致，请调整 `ros_interface_config.py`。

## 依赖安装

```bash
cd ~/usv/ROSA_test
source .venv/bin/activate
unset ALL_PROXY
unset all_proxy
pip install PyQt5==5.15.11
pip freeze > requirements.txt
```

验证：

```bash
python -c "import PyQt5; print('PyQt5 OK')"
```

## 常见问题

| 问题 | 可能原因 | 处理 |
|---|---|---|
| ROS Master 无法连接 | ROS launch 未启动或环境未 source | 先启动两个 ROS 终端，确认 `rosnode list` 可用 |
| Agent 能启动但真实 ROS 工具失败 | `/opt/ros/noetic/setup.bash` 或 `devel/setup.bash` 不可用 | 检查工作空间是否已编译 |
| DeepSeek 调用失败 | `.env` 缺少 API 配置或网络不可用 | 检查 `.env`，不要硬编码 Key |
| 代理报错 | `ALL_PROXY=socks://...` | 使用 `run_agent.sh/run_gui.sh`，或手动 `unset ALL_PROXY all_proxy` |
| GUI 卡顿 | ROS CLI 或 Agent 请求耗时 | GUI 已使用 QThread，等待后台任务完成 |
| GUI 提示 ROS Master 异常 | 未启动 Gazebo/move_base | 先按启动步骤启动 ROS |
| 前进目标超出边界 | 计算目标点超出 `MAP_SAFE_BOUNDS` | 减小距离或调整边界配置 |
| 停止监控提示没有会话 | 尚未开始智能监控 | 先输入 `开始智能监控` |

## 测试指令

终端 Agent：

```text
帮我检查当前无人艇系统是否正常
开始智能监控
前进
去 A 点
停止智能监控
```

GUI：

```text
检查系统
查看船状态
前进
停止
开始智能监控
停止智能监控并生成报告
```
