## 一、在 Ubuntu 22.04 上源码编译 ROS 1 Noetic

**目标**: 独立、完整地在官方不支持的 Ubuntu 22.04 系统上，构建一个功能齐全的 ROS 1 Noetic (Desktop-Full) 环境，并完成手柄驱动的集成与测试。

---

### 1. 环境准备与核心依赖

#### 1.1 安装构建基础工具
首先，我们需要为系统安装编译 ROS 所需的基础软件包。
```bash
sudo apt update
sudo apt install git python3-pip python3-rosdep python3-rosinstall-generator python3-vcstools build-essential
```

若安装 `python3-rosdep` 失败可使用如下命令安装：
```bash
sudo apt update
sudo apt install git python3-pip build-essential
sudo pip3 install -U rosdep rosinstall_generator vcstools
```

#### 1.2 [重要注意事项] Conda 与系统 Python 的冲突
ROS 1 的 `catkin` 构建系统与 Conda 等虚拟环境存在深层的不兼容性。**强烈建议在纯净的系统终端中进行所有操作。**

> **原理解释**: `catkin` 的构建脚本被设计为与由 `apt` 管理的系统 Python 环境紧密协作。当你在一个激活的 Conda 环境中编译时，`python` 命令会被指向 Conda 的解释器。这会导致两个主要问题：
> 1.  **路径冲突**: Conda 的 Python 看不到通过 `apt` 为系统 Python 安装的核心库（如 `catkin_pkg`, `rospkg`），导致 `ImportError`。
> 2.  **参数不兼容**: `catkin` 在安装 Python 包时会使用一个 Debian/Ubuntu 特有的参数 `--install-layout=deb`，而 Conda 的 Python 安装工具不识别此参数，导致 `option --install-layout not recognized` 错误。
>
> **解决方案**: 确保你的终端提示符前没有 `(base)` 或其他环境名称。如果存在，请在一个全新的终端运行 `conda deactivate`。

#### 1.3 初始化 `rosdep`
`rosdep` 是 ROS 用来安装系统依赖的工具。
```bash
sudo rosdep init
rosdep update
```
---
### 2. 编译 ROS 1 Noetic 核心

#### 2.1 创建 Catkin 工作区
```bash
mkdir -p ~/ros_catkin_ws/src
cd ~/ros_catkin_ws
```

#### 2.2 下载 ROS 源码
我们将下载 `desktop-full` 版本的源码，它包含了最常用的工具和库。
```bash
rosinstall_generator desktop_full --rosdistro noetic --deps --tar > noetic-desktop-full.rosinstall
vcs import src < noetic-desktop-full.rosinstall
```
这个过程会持续较长时间，因为它需要下载数百个软件包的源码。

#### 2.3 安装系统依赖
下载完成后，使用 `rosdep` 来安装所有源码包所需的系统库。
```bash
# 使用 --skip-keys hddtemp 绕过一个在 Jammy 中已不存在的依赖
rosdep install --from-paths src --ignore-src -y --rosdistro noetic --skip-keys hddtemp
```

如果遇到报错：

```shell
ERROR: the following rosdeps failed to install

  apt: command [sudo -H apt-get install -y python3-rospkg-modules] failed`
```
则通过 `pip` 安装即可

```shell
sudo pip3 install -U rospkg catkin_pkg
```

若安装后仍然报错则疑似可以忽略，对本项目没有影响。

#### 2.4 源码“魔改”三部曲

> **原理解释：为何需要修改源码？**
> ROS 1 Noetic 是为 Ubuntu 20.04 及其配套的 GCC 9 编译器和库设计的。而 Ubuntu 22.04 使用的是更新的 GCC 11 编译器和更新版本的系统库（如 `log4cxx`）。
> * **C++17**: GCC 11 默认的 C++ 标准更严格，一些旧的 C++11/14 写法可能会引发编译错误或警告。强制使用 C++17 可以确保代码以一个统一且兼容的现代标准进行编译。
> * **`rosconsole`**: `rosconsole` 依赖的日志库 `log4cxx` 在新版本中更新了其 API，特别是在智能指针的使用上。旧的 ROS 1 代码调用了已被废弃或更改的接口，因此必须进行修改以匹配新版库的用法。

##### 2.4.1 强制使用 C++17 标准
请打开以下软件包的 `CMakeLists.txt` 文件，在 `project(...)` 命令之后，添加一行 `set(CMAKE_CXX_STANDARD 17)`。
* `resource_retriever`
* `rqt_image_view`
* `geometry/tf`
* `laser_geometry`
* `urdf/urdf`
* `kdl_parser`
* `robot_state_publisher`

##### 2.4.2 `rosconsole` 适配新版 `log4cxx`
打开 `src/ros_comm/rosconsole/src/rosconsole/impl/rosconsole_log4cxx.cpp` 文件，进行以下修改：

```cpp
Line 169: logger->addAppender(std::make_shared<ROSConsoleStdioAppender>());
Line 203: return log4cxx::Logger::getLogger(name).get();
Line 219: log4cxx::spi::LoggerRepositoryPtr repo(log4cxx::Logger::getLogger(ROSCONSOLE_ROOT_LOGGER_NAME)->getLoggerRepository());
Line 355: std::shared_ptr<Log4cxxAppender> g_log4cxx_appender;
Line 359: g_log4cxx_appender = std::make_shared<Log4cxxAppender>(appender);
Line 369: g_log4cxx_appender.reset();
Line 386: std::shared_ptr<log4cxx::spi::LoggerRepository>(log4cxx::Logger::getRootLogger()->getLoggerRepository())->shutdown();
```

#### 2.5 执行编译
> **原理解释：为什么推荐使用 `catkin_make_isolated`？**
> * **`catkin_make`**: 将所有包放在一个巨大的 CMake 项目中编译。优点是快，缺点是如果两个包里有同名的目标文件或库，它们会互相冲突和覆盖，导致难以追踪的链接错误。
> * **`catkin_make_isolated`**: 为每一个包都创建一个独立的、隔离的 CMake 构建环境。它会按拓扑顺序（先编译被依赖的，再编译依赖者）逐个编译包。优点是**非常稳定，杜绝了包之间的冲突**，缺点是速度稍慢。对于从源码编译整个 ROS 这种复杂的场景，`catkin_make_isolated` 是唯一推荐的、保证成功的方法。

```bash
./src/catkin/bin/catkin_make_isolated --install -DCMAKE_BUILD_TYPE=Release -DPYTHON_EXECUTABLE=/usr/bin/python3
```

#### 2.6 (可选) 部署到标准路径并配置环境
```bash
sudo mv install_isolated /opt/ros/noetic
echo "source /opt/ros/noetic/setup.bash" >> ~/.bashrc
source ~/.bashrc
```
---
### 3. 集成手柄驱动作为验证案例

#### 3.1 获取手柄驱动包
```bash
cd ~/ros_catkin_ws/src
git clone git@github.com:ros-drivers/joystick_drivers.git -b ros1
```
#### 3.2 安装新增依赖
**[注意事项]** 每次添加新包后，都必须重新运行 `rosdep install`。
```bash
cd ~/ros_catkin_ws
rosdep install --from-paths src --ignore-src -y --rosdistro noetic
```
#### 3.3 [关键修复] 修改 `wiimote` 包
打开 `src/joystick_drivers/wiimote/CMakeLists.txt`，在 `project(...)` 之后添加 `set(CMAKE_CXX_STANDARD 17)`。

#### 3.4 重新编译工作区
```bash
cd ~/ros_catkin_ws
./src/catkin/bin/catkin_make_isolated --install -DCMAKE_BUILD_TYPE=Release -DPYTHON_EXECUTABLE=/usr/bin/python3
```
---
### 4. 手柄硬件配置与 ROS 节点测试

#### 4.1 确认内核驱动与设备节点

##### 4.1.1 检查设备节点文件
连接手柄后，首先运行 `ls /dev/input/js*` 来检查是否存在对应的设备文件（通常是 `/dev/input/js0`）。这是手柄被系统识别的第一迹象。

##### 4.1.2 [故障排查] 如果 `/dev/input/js*` 不存在
这通常意味着 Linux 内核的通用手柄驱动模块 `joydev` 没有被加载。
* **(a) 解决方案一 (最常用)**: 尝试手动加载 `joydev` 模块。
    ```bash
    sudo modprobe joydev
    ```
* **(b) 解决方案二**: 如果上一步失败，可能是系统缺少扩展内核模块。尝试安装：
    ```bash
    sudo apt install linux-modules-extra-$(uname -r)
    ```
* **(c) 解决方案三 (高级)**: 对于高度定制的系统，可能需要在内核编译时就启用 `joydev` 模块。

##### 4.1.3 [注意事项] 特定手柄驱动说明
* **新款 Xbox 无线手柄 (Xbox One S/X, Series X/S)**: 强烈推荐安装 **`xpadneo`** 这个更先进的驱动，因为它提供了更完善的支持（如完整的振动反馈）。

#### 4.2 安装测试工具并解决权限问题
```bash
sudo apt install joystick jstest-gtk
```
**解决设备权限问题**:
* **临时方案**: `sudo chmod a+rw /dev/input/js0`
* **永久方案 (推荐)**: 将当前用户添加到 `input` 组，然后**必须注销并重新登录**才能生效。
    ```bash
    sudo usermod -a -G input $USER
    ```

#### 4.3 使用 `jstest-gtk` 验证硬件
在终端运行 `jstest-gtk`，选择你的手柄设备，测试所有按键和摇杆是否正常工作。

#### 4.4 运行并测试 ROS 1 `joy_node`
1.  终端 A: `roscore`
2.  终端 B: `rosrun joy joy_node`
3.  终端 C: `rostopic echo /joy`

### 小结
至此，你已经拥有一个在 Ubuntu 22.04 上功能完整的 ROS 1 Noetic 系统，并成功驱动了手柄。