## **编译 `ros1_bridge` 并桥接自定义接口**

**目标**: 在第一部分构建的 ROS 1 环境基础上，建立一个能与 ROS 2 Humble 通信的桥梁，并系统性地解决包含**自定义接口**的复杂工作区的编译和运行问题。

> **路径约定**: 在本教程中，所有路径将使用 `<path-to-your-ros-workspaces>` 作为你存放所有 ROS 工作区的根目录的占位符。请根据你的实际情况替换它。

---
### 1. ROS 2 环境与工作区准备

#### 1.1 安装 ROS 2 Humble
请遵循 [ROS 2 官方文档](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debians.html) 安装 ROS 2 Humble Hawksbill (Desktop 版本)。

#### 1.2 创建 ROS 2 工作区
```bash
mkdir -p <path-to-your-ros-workspaces>/ros2_ws/src
cd <path-to-your-ros-workspaces>/ros2_ws
```

---
### 2. 解决 `ros1_bridge` 的特殊限制

官方的 `ros1_bridge` 存在一些限制，特别是对于不符合特定规范的自定义包。

#### 2.1 获取增强版网桥
本教程采用一个社区维护的、支持 Action 桥接的 `ros1_bridge` 分支。请根据仓库中的 `README` 文件，通过 `git submodule` 的方式更新并检出 `ros1_bridge` 包。

#### 2.2 [核心问题] 包名后缀规则与手动映射
根据官方文档，`ros1_bridge` 的自动映射规则默认只处理包名以 `_msgs` 结尾的包。如果你的自定义包（如 `ros_alphadog`）不符合此规则，它的消息将被默默地跳过，无法桥接。

**解决方案**: 解决方案是使用一个专门的“手动映射”包（如 `bridge_mapping`）。这个包中包含一个 `.yaml` 配置文件，可以明确地告诉 `ros1_bridge`：“请将 ROS 1 的 `ros_alphadog` 包和 ROS 2 的 `ros_alphadog` 包视为一对”，从而绕过包名后缀的限制。此外，对于因与闭源节点通信而导致 ROS 1 和 ROS 2 字段名不一致的 Action，也需要在这个 YAML 文件中提供详细的字段映射规则。

---
### 3. 最终编译顺序与环境配置

> **原理解释：为何必须遵循严格的 `source` 顺序？**
> `ros1_bridge` 的编译需要在 CMake 层面同时“理解”ROS 1 和 ROS 2 的包。
> 1.  `source <path>/ros1_ws/...`: 设置 `PKG_CONFIG_PATH` 环境变量，让 `pkg-config` 工具能找到 ROS 1 的包。
> 2.  `source /opt/ros/humble/...`: 设置 `CMAKE_PREFIX_PATH`，让 CMake 能找到 ROS 2 的核心库（如 `rmw`, `builtin_interfaces`）。
> 3.  `source <path>/ros1_bridge_ws/...`: **追加**你自己的 ROS 2 包到 `CMAKE_PREFIX_PATH` 的**最前面**，确保它们被优先找到。
> 颠倒顺序或遗漏任何一步，都会导致 `find_package` 失败，从而产生链接器错误。

#### 3.1 [核心流程] 严格的编译顺序
1.  **第一步：编译 ROS 1 消息相关包**
    在 ROS 1 环境中，清理并用 `catkin_make` 编译你的 ROS 1 工作区，确保所有自定义接口都已生成。
    ```bash
    cd <path-to-your-ros-workspaces>/ros1_ws
    rm -rf build/ devel/
    catkin_make
    ```

2.  **第二步：编译 ROS 2 对应的消息包**
    在 ROS 2 环境中，清理并用 `colcon build` 编译你的 ROS 2 工作区，但跳过 `ros1_bridge` 本身。
    ```bash
    cd <path-to-your-ros-workspaces>/ros1_bridge_ws
    rm -rf build/ install/ log/
    colcon build --packages-skip ros1_bridge
    ```

3.  **第三步：编译 `ros1_bridge`**
    * **打开一个全新的终端**。
    * **严格按顺序 `source` 环境，另外编译需要使用超过30GB的内存占用，若本机内存不够可开启swap机制。**
    开启 `swap` 机制的方法：
      ```bash
      # 创建swapfile
      sudo fallocate -l 30G /swapfile
      # 设置文件权限
      sudo chmod 600 /swapfile
      # 将文件格式化为 Swap 空间
      sudo mkswap /swapfile
      # 启用 Swap 文件
      sudo swapon /swapfile
      # 验证即可
      sudo swapon --show
      ```

      ```bash
      source <path-to-your-ros-workspaces>/ros1_ws/devel/setup.bash
      source <path-to-your-ros-workspaces>/ros1_bridge_ws/install/setup.bash
      ```
    * 运行编译: 
      ```bash
      cd <path-to-your-ros-workspaces>/ros1_bridge_ws
      colcon build --packages-select ros1_bridge
      ```

---
### 4. 最终验证

编译成功后，验证 `ros1_bridge` 是否已经学会了转换你的所有自定义接口是最后一步。

#### 4.1 使用 `--print-pairs` 检查映射对
在一个正确配置的“混合环境”终端（即上面第 3.1 步中 `source` 好环境的终端）中，运行以下命令：
```bash
ros2 run ros1_bridge dynamic_bridge --print-pairs
```
这个命令会列出 `ros1_bridge` 在编译时成功创建的所有 ROS 1 <=> ROS 2 的消息、服务和动作的映射对，然后退出。

**预期结果**: 你应该能在这个长长的列表里看到你所有的自定义包（如 `agent_msgs`, `ros_alphadog`, `x_rosbridge_msgs`）中的消息、服务和动作。如果它们都出现了，就证明 `ros1_bridge` 已经完全准备好了。

---
### **小结**

至此，我们已经解决了在非标准系统上桥接复杂自定义接口的所有已知问题。你拥有了一个功能强大的、可以连接你的 ROS 1 闭源节点和 ROS 2 控制程序的通信桥梁。