#!/bin/bash

# --- 机器人仓库的绝对路径 ---
# !!! 重要: 确保这个路径是你 开发板 上的正确路径
REPO_PATH="/home/xqw/alphadog_ros_ctl"
# -----------------------------------

# 设置ROS 1和ROS 2工作空间的路径
ROS1_WS_PATH="${REPO_PATH}/ros1_ws/dog_msgs_ws"
ROS2_WS_PATH="${REPO_PATH}/ros2_ws"

# 定义会话名称
SESSION_NAME="so101_robot"

# 检查tmux是否已安装
if ! command -v tmux &> /dev/null
then
    echo "错误: tmux 未安装。请先运行 'sudo apt install tmux'"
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
tmux send-keys -t $SESSION_NAME:0.0 "source ${ROS2_WS_PATH}/install/setup.bash" C-m
tmux send-keys -t $SESSION_NAME:0.0 "echo '启动所有 ROS 2 节点 (硬件, MoveIt, 控制器)...'" C-m
tmux send-keys -t $SESSION_NAME:0.0 "ros2 launch joystick_alphadog_with_so101_servo start_real_dog_with_arm.launch.py" C-m

# -----------------------------------------------------------------
# 窗格 1 (右侧): 终端 B (ROS 1 网桥)
# -----------------------------------------------------------------
# 水平分割 窗格 0 (创建左右布局)
tmux split-window -h -t $SESSION_NAME:0.0 -c $REPO_PATH
tmux send-keys -t $SESSION_NAME:0.1 "echo '启动 ROS 1 网桥... (等待 ROS 2 节点启动)'" C-m
tmux send-keys -t $SESSION_NAME:0.1 "sleep 5" C-m
# 设置混合环境
tmux send-keys -t $SESSION_NAME:0.1 "source ${ROS1_WS_PATH}/devel/setup.bash" C-m
tmux send-keys -t $SESSION_NAME:0.1 "source ${ROS2_WS_PATH}/install/setup.bash" C-m
tmux send-keys -t $SESSION_NAME:0.1 "ros2 run ros1_bridge dynamic_bridge --bridge-all-topics" C-m

# -----------------------------------------------------------------
# 聚焦到左侧窗格
# -----------------------------------------------------------------
tmux select-pane -t $SESSION_NAME:0.0

echo "所有节点已在 tmux 会话 '$SESSION_NAME' 中启动。"
echo "请运行 'tmux attach -t $SESSION_NAME' 来查看。"
