# 运行 Go2 仓库巡检

验证环境为 Ubuntu 24.04 x86_64（WSL2）、ROS 2 Jazzy、MuJoCo 3.11.0、ONNX Runtime CPU 1.22.0。以下使用 Bash。仿真部署有独立的 ONNX 和 MJB 文件，运行时无需加载 PyTorch。

## 1. 准备依赖

先安装 ROS 2 Jazzy Desktop 并配置 ROS 软件源。以下路径与 CMake 默认值一致，已有环境可跳过相应步骤。

```bash
sudo apt update
sudo apt install build-essential cmake curl libglfw3-dev python3-venv python3-yaml \
  python3-colcon-common-extensions ros-jazzy-navigation2 ros-jazzy-nav2-bringup \
  ros-jazzy-slam-toolbox
python3 -m venv ~/.venvs/go2
~/.venvs/go2/bin/python -m pip install mujoco==3.11.0
python3 -m venv --system-site-packages ~/.venvs/go2-ros-tools

mkdir -p ~/.local/onnxruntime-cpp-1.22.0
curl -fL https://github.com/microsoft/onnxruntime/releases/download/v1.22.0/onnxruntime-linux-x64-1.22.0.tgz \
  -o /tmp/ort-go2.tgz
tar -xzf /tmp/ort-go2.tgz --strip-components=1 -C ~/.local/onnxruntime-cpp-1.22.0
```

CMake 通过 Python 包定位 MuJoCo 头文件和动态库。自定义路径可在构建命令末尾追加 `--cmake-args -DORT_ROOT=/path/to/sdk -DGO2_MJ_PYTHON=/path/to/python`。MJB 与 MuJoCo 版本相关，优先使用上述版本。

## 2. 编译并启动

从仓库根目录执行。首次运行或 C++、launch 文件修改后重新构建。

```bash
cd go2_ros2_ws
source env.sh
colcon build --packages-select go2_controller
source install/setup.bash
ros2 launch go2_controller go2_bringup.launch.py
```

无显示环境在最后一行追加 `gui:=false`。启动文件已包含仿真、地图服务、AMCL 和 Nav2。请关闭旧的 SLAM、速度发布器与重复仿真，避免多源 TF 或速度指令。所有终端使用相同的 ROS_DOMAIN_ID，默认 87。

## 3. 派发目标

第二个终端从仓库根目录执行。

```bash
cd go2_ros2_ws
source env.sh
source install/setup.bash
ros2 lifecycle get /amcl
ros2 lifecycle get /bt_navigator
python patrol.py
```

两个节点均返回 `active [3]`，且预览的目标正确后再执行。

```bash
python patrol.py --send
```

结果写入 `reports/patrol_*.csv`。每个目标默认限时 60 秒。若出现目标被拒绝，先检查节点状态和启动日志。若 AMCL 生命周期切换超时且一直未激活，结束本次 launch，确认没有旧节点后重新启动。用 `ros2 run tf2_ros tf2_echo map base_link` 检查定位链路。

## 4. 可选实验

- **记录状态**。在启动前执行 `export GO2_TRACE_PATH=/tmp/go2-poses.csv`。每行依次为 ROS 时间、仿真时间及 19 个 qpos 分量，无表头。演示使用这些状态回放。
- **训练入口**。[12_train_go2.py](../go2-learning/12_train_go2.py) 默认仅用 64 个环境跑 2 次迭代以检查训练链路。需要另行准备支持 GPU 的 mjlab 环境和 Menagerie 的完整 `unitree_go2` 目录，放到仓库根目录的 `assets/unitree_go2/`。该短测无法复现已发布策略的训练效果。发布的是推理权重，未包含优化器状态。
- **重新生成场景**。[23_indoor_scene.py](../go2-learning/23_indoor_scene.py) 使用同一训练环境，会重写 MJB。障碍物位置改变后还需重建静态地图并检查巡检点。
