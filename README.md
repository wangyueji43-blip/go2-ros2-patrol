# Go2 ROS 2 Patrol · 四足机器人仓库巡检

在 12 m × 8 m 的 MuJoCo 仓库中，Go2 依次到达两处货架、绕过隔板进入仓库深处，最后返回起点。**Nav2 决定往哪里走，PPO 策略将速度指令转成 12 个关节目标。** 仓库包含运行所需的 ONNX 策略、仿真场景和地图，可跳过训练直接复现。

![Go2 巡检回放，左侧为仿真机身，右侧为实际轨迹](docs/preview.gif)

[巡检视频 MP4](docs/patrol.mp4) · [步态与速度指令演示](docs/locomotion.mp4) · [运行指南](docs/setup.md) · [巡检记录 CSV](docs/patrol.csv)

左侧根据本次巡检记录的机身位姿和关节角重新渲染，右侧在场景平面图上绘制仿真轨迹。视频按仿真时间约 4 倍速播放，坐标单位为米。

## 单次巡检结果

| 顺序 | 目标 | 地图坐标 (m) | 目标航向 | Action 结果 | 耗时 (s) |
|---|---|---|---:|---|---:|
| 1 | 货架 A | (2.5, 2.9) | 0° | 成功 | 18.75 |
| 2 | 货架 B | (5.5, 0.0) | 0° | 成功 | 18.54 |
| 3 | 仓库深处 | (8.5, 2.9) | 90° | 成功 | 23.30 |
| 4 | 返回原点 | (0.0, 0.0) | 0° | 成功 | 43.75 |

四段客户端计时合计 **104.34 s**，不含启动和建图。到达由 Nav2 按目标容差判定。这是固定场景的一次完整运行，无法据此估计跨场景成功率。巡检范围为依次到点与返航，未接入货物识别。

## 系统架构

![Go2 训练、部署和定位反馈架构](docs/architecture.svg)

| 模块 | 实现与代码入口 |
|---|---|
| 步态学习 | 在 [mjlab 平地任务](go2-learning/go2_locomotion/flat.py)中适配 Go2，使用 MuJoCo Warp 并行仿真与 RSL-RL PPO 学习速度跟踪。[分段速度评测](go2-learning/logs/go2_eval_999/summary.csv) |
| C++ 控制 | [构造 47 维观测](go2-learning/deploy_cpp/src/observation.cpp)，由 [ONNX Runtime](go2-learning/deploy_cpp/src/policy.cpp) 输出 12 维动作。以 50 Hz 更新关节目标 `q_ref = q_default + 0.25 × action`，每次执行 4 个 5 ms 物理步。 |
| ROS 2 接口 | [go2_ros](go2-learning/deploy_cpp/src/ros_main.cpp) 接收 `/cmd_vel`，限幅并在 500 ms 无新指令时将速度目标归零。发布里程计、TF 和 10 Hz 模拟激光扫描。 |
| 建图与定位 | [SLAM Toolbox](go2_ros2_ws/go2_slam.yaml) 预先生成 5 cm 栅格地图。巡检时加载静态地图，[AMCL](go2_ros2_ws/go2_amcl.yaml) 估计 `map → odom`，仿真节点提供 `odom → base_link → laser_link`。 |
| 路径与任务 | [Nav2](go2_ros2_ws/go2_nav2.yaml) 使用 NavFn A* 与 MPPI Omni。[巡检客户端](go2_ros2_ws/patrol.py) 顺序发送 NavigateToPose，处理超时取消，失败时停止派发并记录结果。 |

## 如何运行

在 Ubuntu 24.04 / ROS 2 Jazzy 环境中先按[安装与启动说明](docs/setup.md)配置依赖。保留两个子目录的相对位置，ROS 包在构建时复用相邻的 C++ 源码。

```bash
cd go2_ros2_ws
source env.sh
colcon build --packages-select go2_controller
source install/setup.bash
ros2 launch go2_controller go2_bringup.launch.py
```

另开终端进入同一工作区，执行 `source env.sh` 和 `source install/setup.bash`。确认 AMCL 和 BT Navigator 均为 active 后运行 `python patrol.py --send`。可在[路线文件](go2_ros2_ws/patrol.yaml)中调整目标、航向和超时。

## 验证边界

- 仅在仿真中验证。里程计直接取自 MuJoCo 状态，AMCL 从已知出生点附近初始化。尚未验证真实传感器漂移、未知初始位置和实机控制。
- 全向控制允许横移，机身朝向与行进方向可能不同。低速原地转向跟踪仍有偏差，保留[转向测试数据](go2-learning/logs/go2_turn_compare.csv)供分析。

## 上游项目

机器人资产来自 [MuJoCo Menagerie · Unitree Go2](https://github.com/google-deepmind/mujoco_menagerie/tree/main/unitree_go2)，随附 [Unitree 许可](assets/UNITREE-LICENSE)。训练使用 [mjlab](https://github.com/mujocolab/mjlab) 与 [RSL-RL](https://github.com/leggedrobotics/rsl_rl)。导航参数根据 [Nav2 Jazzy](https://github.com/ros-navigation/navigation2/tree/jazzy/nav2_bringup) 示例修改，附 [Apache 2.0](assets/Apache-2.0.txt)。建图使用 [SLAM Toolbox](https://github.com/SteveMacenski/slam_toolbox)。
