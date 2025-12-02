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

echo "正在启动新的 tmux 会话: $SESSION_NAME (2x2 网格)"

# -----------------------------------------------------------------
# 窗格 0 (左上): 终端 A (硬件接口)
# -----------------------------------------------------------------
tmux new-session -d -s $SESSION_NAME -n "RobotControl" -c $REPO_PATH
tmux send-keys -t $SESSION_NAME:0 "source ${ROS2_WS_PATH}/install/setup.bash" C-m
tmux send-keys -t $SESSION_NAME:0 "echo '启动 硬件接口...'" C-m
tmux send-keys -t $SESSION_NAME:0 "ros2 launch so101_hw_interface so101_hw.launch.py" C-m

# -----------------------------------------------------------------
# 窗格 1 (左下): 终端 B (MoveIt)
# -----------------------------------------------------------------
tmux split-window -v -t $SESSION_NAME:0
tmux send-keys -t $SESSION_NAME:0.1 "source ${ROS2_WS_PATH}/install/setup.bash" C-m
tmux send-keys -t $SESSION_NAME:0.1 "echo '启动 MoveIt...'" C-m
tmux send-keys -t $SESSION_NAME:0.1 "sleep 3" C-m
tmux send-keys -t $SESSION_NAME:0.1 "ros2 launch lerobot_moveit so101_moveit.launch.py display:=False" C-m

# -----------------------------------------------------------------
# 窗格 2 (右上): 终端 C (手柄)
# -----------------------------------------------------------------
tmux split-window -h -t $SESSION_NAME:0.0 -c $REPO_PATH
tmux send-keys -t $SESSION_NAME:0.1 "source ${ROS2_WS_PATH}/install/setup.bash" C-m
tmux send-keys -t $SESSION_NAME:0.1 "echo '启动 手柄控制器...'" C-m
tmux send-keys -t $SESSION_NAME:0.1 "ros2 launch joystick_alphadog_with_so101_servo unified_control.launch.py use_sim:=False" C-m

# -----------------------------------------------------------------
# 窗格 3 (右下): 终端 D (网桥)
# -----------------------------------------------------------------
tmux split-window -h -t $SESSION_NAME:0.2 -c $REPO_PATH
tmux send-keys -t $SESSION_NAME:0.3 "echo '启动 ROSli1 网桥... (请等待其他节点启动)'" C-m
tmux send-keys -t $SESSION_NAME:0.3 "sleep 5" C-m
# 设置混合环境
tmux send-keys -t $SESSION_NAME:0.3 "source ${ROS1_WS_PATH}/devel/setup.bash" C-m
tmux send-keys -t $SESSION_NAME:0.3 "source ${ROS2_WS_PATH}/install/setup.bash" C-m
tmux send-keys -t $SESSION_NAME:0.3 "ros2 run ros1_bridge dynamic_bridge --bridge-all-topics" C-m

# -----------------------------------------------------------------
# 应用 2x2 平铺布局
# -----------------------------------------------------------------
tmux select-layout -t $SESSION_NAME:0 tiled

echo "所有节点已在 tmux 会话 '$SESSION_NAME' 中启动。"
echo "请运行 'tmux attach -t $SESSION_NAME' 来查看。"
