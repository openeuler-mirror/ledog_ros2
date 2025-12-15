# SPDX-License-Identifier: MulanPSL-2.0

"""
Launch file for starting the static ROS 1 bridge.

This module configures parameters from a YAML file and launches both the
parameter_bridge (for topics) and action_bridge (for actions) to enable
communication between ROS 1 and ROS 2.
"""

import os
from ament_index_python.packages import get_package_share_directory
from ament_index_python.packages import get_package_prefix
from launch import LaunchDescription
from launch.actions import ExecuteProcess


def generate_launch_description():
    """
    Generate the launch description for the static bridge.

    Returns:
        LaunchDescription: The launch description containing the bridge processes.
    """
    # 1. 获取配置文件路径
    config_file = os.path.join(
        get_package_share_directory('joystick_alphadog_with_so101_servo'),
        'config',
        'bridge_topics.yaml'
    )

    # 2. 获取 ros1_bridge 路径
    ros1_bridge_prefix = get_package_prefix('ros1_bridge')
    param_bridge_bin = os.path.join(ros1_bridge_prefix, 'lib', 'ros1_bridge', 'parameter_bridge')
    action_bridge_bin = os.path.join(ros1_bridge_prefix, 'lib', 'ros1_bridge', 'action_bridge')

    # 3. 加载 ROS 1 参数
    load_ros1_params = ExecuteProcess(
        cmd=[
            'bash', '-c',
            f'rosparam load {config_file} /ros_bridge && '
            'rosparam set /ros_bridge/services_1_to_2 "[]" && '
            'rosparam set /ros_bridge/services_2_to_1 "[]"'
        ],
        output='screen'
    )

    # 4. 启动 Parameter Bridge (话题)
    static_bridge_process = ExecuteProcess(
        cmd=[
            param_bridge_bin,
            '/ros_bridge/topics',
            '/ros_bridge/services_1_to_2',
            '/ros_bridge/services_2_to_1'
        ],
        output='screen',
        name='ros_bridge_topics'
    )

    # 5. 启动 Action Bridge (动作)
    action_bridge_process = ExecuteProcess(
        cmd=[
            action_bridge_bin,
            'ros1',                            # action server on the ros1 side
            'agent_msgs',                      # 包名
            'Execute',                         # 类型 (Execute.action)
            '/agent_skill/do_action/execute',  # 话题名
            '__name:=action_bridge_dog'        # 重命名
        ],
        output='screen',
        name='ros_bridge_action'
    )

    return LaunchDescription([
        load_ros1_params,
        static_bridge_process,
        action_bridge_process
    ])
