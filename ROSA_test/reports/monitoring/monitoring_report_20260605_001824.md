# 无人艇智能监控报告

## 1. 基本信息
- 开始时间: 2026-06-05T00:16:19
- 结束时间: 2026-06-05T00:18:24
- 监控时长: 124.4 秒
- 采样间隔: 2 秒
- 采样次数: 14

## 2. ROS 系统状态概览
- ROS Master 可用采样数: 14/14
- 关键 node 缺失情况: 未发现
- 关键 topic 缺失情况: 未发现

## 3. 无人艇运动状态
- 是否有运动: 是
- 起始位置: x=-2.992, y=589.577, yaw=-0.000, linear.x=0.005, angular.z=0.000
- 结束位置: x=360.431, y=610.737, yaw=-0.295, linear.x=10.434, angular.z=0.044
- 估计位移: 364.038 m
- 轨迹长度估计: 373.859 m
- 平均速度: 4.392 m/s
- 最大速度: 10.434 m/s
- 是否疑似卡住: 否

## 4. 控制输出状态
- /cmd_vel 是否有输出: 是
- cmd_vel 非零次数: 12
- 左推进器非零次数: 12
- 右推进器非零次数: 13
- 控制输出是否持续: 是

## 5. 导航状态
- move_base 状态采样数: 14
- 全局路径采样数: 14
- 局部路径采样数: 14
- 状态判断: 可能处于规划/执行链路中

## 6. 异常与告警
- 未发现明确告警。

## 7. 建议
- 监控期间未发现明显异常，可以结合 RViz/Gazebo 继续观察目标执行效果。

## 8. 原始采样摘要
- 2026-06-05T00:16:26: master=True, odom=x=-2.992, y=589.577, yaw=-0.000, linear.x=0.005, angular.z=0.000, cmd_vel=None, missing_topics=[]
- 2026-06-05T00:16:34: master=True, odom=x=-2.984, y=589.429, yaw=-0.001, linear.x=0.004, angular.z=0.000, cmd_vel=None, missing_topics=[]
- 2026-06-05T00:16:43: master=True, odom=x=-0.699, y=589.436, yaw=0.189, linear.x=1.527, angular.z=0.091, cmd_vel={'linear_x': 6.000000000000002, 'angular_z': 0.15306122448979445}, missing_topics=[]
- 2026-06-05T00:16:51: master=True, odom=x=20.669, y=600.409, yaw=0.495, linear.x=4.310, angular.z=-0.048, cmd_vel={'linear_x': 5.689473684210528, 'angular_z': -0.15306122448979745}, missing_topics=[]
- 2026-06-05T00:17:00: master=True, odom=x=60.374, y=613.717, yaw=0.000, linear.x=8.646, angular.z=-0.085, cmd_vel={'linear_x': 4.757894736842106, 'angular_z': -0.15306122448979745}, missing_topics=[]
- 2026-06-05T00:17:08: master=True, odom=x=80.473, y=623.896, yaw=-0.363, linear.x=-0.022, angular.z=0.057, cmd_vel={'linear_x': 6.000000000000002, 'angular_z': 0.0510204081632638}, missing_topics=[]
- 2026-06-05T00:17:17: master=True, odom=x=91.969, y=629.300, yaw=-0.263, linear.x=5.895, angular.z=0.022, cmd_vel={'linear_x': 6.000000000000002, 'angular_z': 0.0510204081632638}, missing_topics=[]
- 2026-06-05T00:17:25: master=True, odom=x=137.705, y=628.012, yaw=-0.105, linear.x=5.727, angular.z=0.063, cmd_vel={'linear_x': 3.5157894736842104, 'angular_z': 0.0}, missing_topics=[]
- 2026-06-05T00:17:34: master=True, odom=x=180.071, y=628.238, yaw=0.022, linear.x=5.150, angular.z=0.085, cmd_vel={'linear_x': 5.06842105263158, 'angular_z': -0.051020408163266806}, missing_topics=[]
- 2026-06-05T00:17:42: master=True, odom=x=223.663, y=629.209, yaw=0.025, linear.x=3.622, angular.z=0.023, cmd_vel={'linear_x': 5.378947368421054, 'angular_z': -0.051020408163266806}, missing_topics=[]
- 2026-06-05T00:17:50: master=True, odom=x=264.906, y=628.014, yaw=-0.162, linear.x=6.056, angular.z=-0.084, cmd_vel={'linear_x': 3.5157894736842104, 'angular_z': -0.051020408163266806}, missing_topics=[]
- 2026-06-05T00:17:58: master=True, odom=x=292.645, y=626.116, yaw=-0.550, linear.x=3.679, angular.z=0.032, cmd_vel={'linear_x': 5.689473684210528, 'angular_z': 0.0510204081632638}, missing_topics=[]
