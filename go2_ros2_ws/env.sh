# 在每个 WSL Bash 终端运行 source env.sh
source "$HOME/.venvs/go2-ros-tools/bin/activate"
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=87
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export GO2_WS="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
