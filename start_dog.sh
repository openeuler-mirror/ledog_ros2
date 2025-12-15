#!/bin/bash

# ==============================================================================
# 1. 自动识别路径
# 获取脚本文件所在的绝对路径，作为仓库根目录
# ==============================================================================
REPO_PATH=$( cd -- "$( dirname -- "${BASH_SOURCE[0]}" )" &> /dev/null && pwd )
echo "检测到仓库根目录: $REPO_PATH"

# 设置ROS 1和ROS 2工作空间的路径
ROS1_WS_PATH="${REPO_PATH}/ros1_ws/dog_msgs_ws"
ROS2_WS_PATH="${REPO_PATH}/ros2_ws"

# 简单检查一下路径是否正确
if [ ! -d "$ROS2_WS_PATH" ]; then
    echo "错误: 找不到 ros2_ws 目录。请确保脚本位于 ledog_ros2 根目录下。"
    exit 1
fi

# ==============================================================================
# 2. 自动识别 Shell 类型
# 检查用户当前的 $SHELL 环境变量，决定 source .bash 还是 .zsh
# ==============================================================================
CURRENT_SHELL=$(basename "$SHELL")
if [[ "$CURRENT_SHELL" == "zsh" ]]; then
    SETUP_EXT="zsh"
    echo "检测到当前 Shell 为 zsh，将使用 setup.zsh"
else
    SETUP_EXT="bash"
    echo "检测到当前 Shell 为 bash (或未知)，将使用 setup.bash"
fi

# 定义会话名称
SESSION_NAME="ledog"

# 检查tmux是否已安装
if ! command -v tmux &> /dev/null
then
    echo "错误: tmux 未安装。请先运行 'sudo dnf install tmux'"
    exit 1
fi

# 检查会话是否已存在，如果存在则先杀死它
tmux has-session -t $SESSION_NAME 2>/dev/null
if [ $? = 0 ]; then
    echo "检测到已存在的会话，正在关闭..."
    tmux kill-session -t $SESSION_NAME
fi

echo "正在启动新的 tmux 会话: $SESSION_NAME (左右分屏)"

# -----------------------------------------------------------------
# 窗格 0 (左侧): 终端 A (所有 ROS 2 节点)
# -----------------------------------------------------------------
# -c $REPO_PATH 设置此窗格的默认路径
tmux new-session -d -s $SESSION_NAME -n "RobotControl" -c $REPO_PATH

# 使用变量 SETUP_EXT 动态加载 setup 文件
tmux send-keys -t $SESSION_NAME:0.0 "source ${ROS2_WS_PATH}/install/setup.${SETUP_EXT}" C-m
tmux send-keys -t $SESSION_NAME:0.0 "echo '启动所有 ROS 2 节点 (硬件, MoveIt, 控制器)...'" C-m
tmux send-keys -t $SESSION_NAME:0.0 "ros2 launch joystick_alphadog_with_so101_servo start_real_dog_with_arm.launch.py" C-m

# -----------------------------------------------------------------
# 窗格 1 (右侧): 终端 B (ROS 1 网桥)
# -----------------------------------------------------------------
# 水平分割 窗格 0 (创建左右布局)
tmux split-window -h -t $SESSION_NAME:0.0 -c $REPO_PATH

tmux send-keys -t $SESSION_NAME:0.1 "echo '启动 ROS 1 网桥... (等待 ROS 2 节点启动)'" C-m
tmux send-keys -t $SESSION_NAME:0.1 "sleep 25" C-m

# 设置混合环境 (动态 shell)
tmux send-keys -t $SESSION_NAME:0.1 "source ${ROS1_WS_PATH}/devel/setup.${SETUP_EXT}" C-m
tmux send-keys -t $SESSION_NAME:0.1 "source ${ROS2_WS_PATH}/install/setup.${SETUP_EXT}" C-m

tmux send-keys -t $SESSION_NAME:0.1 "LD_LIBRARY_PATH=/opt/ros/noetic/lib:\$LD_LIBRARY_PATH ros2 launch joystick_alphadog_with_so101_servo start_static_bridge.launch.py" C-m

# -----------------------------------------------------------------
# 聚焦到左侧窗格
# -----------------------------------------------------------------
tmux select-pane -t $SESSION_NAME:0.0

echo "所有节点已在 tmux 会话 '$SESSION_NAME' 中启动。"
echo "请运行 'tmux attach -t $SESSION_NAME' 来查看。"
