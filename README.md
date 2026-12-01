<div align="center">

# 🤖 ATS 2026 SENTRY NAVIGATION

**面向 ATS 四驱四转舵轮哨兵的 ROS 2 自研导航工作区**

<p>
  <img src="https://img.shields.io/badge/C%2B%2B-17%2B-00599C.svg?style=for-the-badge&logo=cplusplus">
  <img src="https://img.shields.io/badge/CMake-3.8%2B-064F8C.svg?style=for-the-badge&logo=cmake">
  <img src="https://img.shields.io/badge/ROS%202-Humble-22314E.svg?style=for-the-badge&logo=ros">
  <img src="https://img.shields.io/badge/Linux-Ubuntu%2022.04-E95420.svg?style=for-the-badge&logo=ubuntu">
</p>

<p>
  <img src="https://img.shields.io/badge/Chassis-4WD%20%2B%204WS-5C2D91.svg?style=for-the-badge">
  <img src="https://img.shields.io/badge/Mapping-ROGMap%20%2F%20RC--ESDF-2E7D32.svg?style=for-the-badge">
  <img src="https://img.shields.io/badge/Planning-JPS%20%2B%20MINCO%20%2B%20MPC-B00020.svg?style=for-the-badge">
</p>

<p>
  <img src="https://img.shields.io/github/stars/liukong1220/ATS_2026_snetry_test?style=for-the-badge">
  <img src="https://img.shields.io/github/license/liukong1220/ATS_2026_snetry_test?style=for-the-badge">
  <img src="https://img.shields.io/github/last-commit/liukong1220/ATS_2026_snetry_test?style=for-the-badge">
</p>

</div>

---

# 📌 项目简介

ATS 2026 Sentry Workspace 是 ATS 四驱四转舵轮哨兵的 ROS 2 Humble 工作区。正式链路以
LiDAR-Inertial 定位为状态来源，以 ROGMap 和 RC-ESDF 提供规划环境，以 JPS、MINCO S3、
独立 yaw、footprint gate/Local Collision Repair 产生安全 reference，再由全向 SE2 MPC
输出底盘车体系速度。它保留四舵轮横移能力，不将底盘退化为差速模型。

正式自研导航链：

```text
/localization + /registered_scan
  -> ROGMap (统一 5 cm, 地面相对列 + TUNNEL_FREE) -> 进程内 adapter (事件驱动局部 2D ESDF)
  -> /rog_map_adapter/planning_snapshot + RC-ESDF
  -> ATS NavigateToPose action / Goal Manager
  -> 统一混合 JPS/A* -> O2 滚动 MINCO S3 (bicubic) + 独立 yaw + 自适应连续扫掠足迹门 / Local Collision Repair
  -> committed reference -> 唯一 OSQP v1.0.0 SQP-RTI 全向 SE(2) MPC
  -> /cmd_vel/autonomy_raw
  -> (实机可选 sentry_chassis_vel_transform -> /cmd_vel/autonomy)
  -> cmd_vel_arbiter -> /cmd_vel/selected -> lower-controller velocity interface
```

`point_lio` 持续提供 `/odometry_identified`、`/localization` 与 `/registered_scan`；ROGMap 不是定位器。
`/rog_map/esdf` 是可视化点云。adapter 在 `ats_rog_map` 进程内直接读取数值状态，通过
`/rog_map_adapter/planning_snapshot` 发布规划快照，不能从点云反解析距离场。详细架构设计见 [docs/代码框架设计/总览.md](docs/代码框架设计/总览.md)。

## 📑 目录

- [工作区与仓库边界](#工作区与仓库边界)
- [系统依赖](#系统依赖)
- [Quick Start](#quick-start)
- [实机部署](#实机部署)
- [MuJoCo 导航仿真](#mujoco-导航仿真)
  - [无先验自动建图航线巡航（含 RViz 与 MuJoCo 可视化）](#无先验自动建图航线巡航含-rviz-与-mujoco-可视化)
- [Gazebo 导航仿真](#gazebo-导航仿真)
- [关键接口与所有权](#关键接口与所有权)
- [统一配置](#统一配置)
- [常见问题](#常见问题)
- [目录结构](#目录结构)
- [致谢与许可证](#致谢与许可证)

## 工作区与仓库边界

本目录是 ROS 2 工作区根，同时是编排与文档仓；`src/` 下的主要源码目录各自是独立 Git 仓库，
提交、状态检查和推送建议逐仓执行（清单与分支见 `dependencies.repos`）。

| 仓库 | 路径 | 分支 | 主要职责 |
| :--- | :--- | :--- | :--- |
| 工作区根仓 | `.` | `develop` | `docs/`、`scripts/` 工程工具、`src/ats_sentry_bringup`（实机 bringup、总参数、地图、默认 RViz） |
| 导航仓 | `src/ats_sentry_nav` | `develop` | 定位接入、ROGMap、adapter、RC-ESDF、JPS/MINCO、action、MPC 与 `cmd_vel_arbiter` |
| MuJoCo 仓 | `src/sim/ats_mujoco_sim` | `develop` | 四舵轮物理、传感器、场地、底盘 bridge、仿真 profile 与 launch |
| Gazebo 仓 | `src/sim/gazebo_simulator` | `main` | `rmu_gazebo_simulator` 场地与 `ats_gazebo_nav.launch.py` |
| loopback 仓 | `src/sim/loopback_sim` | `develop` | 轻量运动学/栅格/行为仿真执行端 |
| 串口桥仓 | `src/standard_robot_pp_ros2` | `develop` | 下位机串口、云台状态与最终速度入口 |
| 视觉仓 | `src/sp_vision25` | `de` | 自瞄视觉 |
| 其他 | `src/ats_sentry_behavior`、`src/ats_robot_description`、`src/interfaces`、`src/tools/*` | 见 `dependencies.repos` | 行为树、机器人描述、接口与工具 |

`参考/` 仅用于算法/许可证溯源，不是活动构建输入。所有 `colcon` 命令都建议保留
`--base-paths src`，避免同名参考包进入构建图。

## 📦 系统依赖

### 基础环境

- Ubuntu 22.04；
- ROS 2 Humble；
- C++17、CMake、Python 3、`colcon`、`rosdep` 与 `vcstool`；
- Eigen3、PCL、OpenCV、yaml-cpp、glog、libunwind；
- LiDAR/IMU、底盘串口与云台的真实设备依赖见根参数和各上游驱动说明；
- MuJoCo、NumPy、SciPy、Pillow、PyYAML（仅物理仿真）。

### 获取完整源码依赖

首次创建工作区时，先克隆根仓，再用根 `dependencies.repos` 导入所有独立源码仓：

```bash
git clone -b develop \
  git@github.com:liukong1220/ATS_2026_snetry_test.git \
  /home/ats/ATS_2026_snetry_test
cd /home/ats/ATS_2026_snetry_test
vcs import --recursive --skip-existing . < dependencies.repos
```

清单包含根 bringup 之外的导航、行为、接口、实机驱动、MuJoCo、loopback、工具，以及优先从
源码构建的依赖。`src/sim/loopback_sim` 被明确保留为自研导航框架的轻量运动学/栅格/行为
仿真域；正式导航运行图仍不启动 Nav2 server、plugin 或 costmap。

导入后先检查分支和缺失仓库：

```bash
vcs status --repos
colcon list --base-paths src --names-only
```

优先让 `rosdep` 从活动源码解析可安装依赖：

```bash
cd /home/ats/ATS_2026_snetry_test
source /opt/ros/humble/setup.bash
sudo rosdep init  # 仅首次使用 rosdep 时执行
rosdep update
rosdep install --from-paths src --ignore-src -r -y --skip-keys ament_python
```

`rosdep init` 已完成时可直接跳过。Livox SDK、small_gicp、MuJoCo 与可选 LiDAR backend
可能需要按各项目上游说明额外安装，并保持版本兼容。

安装位置、版本和 bashrc 配置步骤见部署章节的 [本机环境配置](#本机环境配置)。

## ⚡ Quick Start

### 构建整个活动工作区

```bash
cd /home/ats/ATS_2026_snetry_test
source /opt/ros/humble/setup.bash
./build.sh
source install/setup.bash
```

若仅构建仿真及其上游依赖，可使用：

```bash
flock /tmp/ats27_build.lock env MAKEFLAGS=-j8 colcon build --base-paths src \
  --packages-up-to ats_mujoco_sim --parallel-workers 1 --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

日常改动只重建受影响包：

```bash
flock /tmp/ats27_build.lock env MAKEFLAGS=-j8 colcon build --base-paths src \
  --packages-select minco_planner ats_mujoco_sim --parallel-workers 1 \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
```

- 不要用 `-UFETCHCONTENT_SOURCE_DIR_QDLDL` 重建 `ats_swerve_mpc`。
- 修改源码、launch 或 YAML 后，先重新编译对应包，再重新启动节点。
- `source install/setup.bash` 时若未设置 `ROS_DOMAIN_ID`，`ats_sentry_bringup` 的 env-hook 会将其设为 `90`。

检查正式入口的参数，不会驱动车辆：

```bash
ros2 launch ats_sentry_bringup real_robot_navigation.launch.py --show-args
ros2 launch ats_mujoco_sim rmuc_2026_mujoco.launch.py --show-args
ros2 launch rmu_gazebo_simulator ats_gazebo_nav.launch.py --show-args
```

## 🚀 实机部署

### 本机环境配置

以下以 Ubuntu 22.04、ROS 2 Humble、x86_64 和本机工作区 `~/文档/27` 为例。
优先安装二进制包；没有合适安装包的 SDK 放在主目录，环境变量写入 `~/.bashrc`。
`build.sh` 保持仓库原样。

#### 安装位置与版本

| 依赖 | 本机版本或来源 | 安装位置 / 发现方式 |
| --- | --- | --- |
| ROS 2 | Humble | `/opt/ros/humble` |
| BehaviorTree.CPP | apt 包 `ros-humble-behaviortree-cpp`，4.10.0 | `/opt/ros/humble` |
| BehaviorTree.ROS2 与配套接口 | 工作区源码，0.2.0 | `src/dependencies/BehaviorTree.ROS2`，随工作区一起构建 |
| Livox SDK2 | 官方源码标签 `v1.2.5` | `~/Livox-SDK2/install` |
| small_gicp | 1.0.1，提交 `fa0cfc983417c044b6036f71dfa448038bb9c820` | `~/small_gicp/install/include`，仅安装 C++ 头文件 |
| OpenVINO | 官方 Ubuntu 22.04 / x86_64 二进制包，2024.6.0 | `~/openvino_2024.6.0/runtime` |

#### 安装系统与 ROS 依赖

在已安装 ROS 2 Humble 的机器上，先补齐基础工具和视觉构建依赖：

```bash
sudo apt install \
  build-essential cmake git curl pkg-config \
  python3-pip python3-venv python3-colcon-common-extensions python3-rosdep python3-vcstool \
  libeigen3-dev libpcl-dev libopencv-dev libyaml-cpp-dev libfmt-dev libspdlog-dev \
  nlohmann-json3-dev libceres-dev libgoogle-glog-dev libunwind-dev libusb-1.0-0-dev \
  ros-humble-behaviortree-cpp ros-humble-generate-parameter-library

source /opt/ros/humble/setup.bash
cd "$HOME/文档/27"
bash scripts/install_build_dependencies.sh
```

安装脚本补齐 Gazebo 开发库、ROS/Gazebo 桥、串口驱动、相机管理、xacro、
TF Python 工具和构建时使用的格式检查工具。首次使用 `rosdep` 时初始化索引，再解析其余依赖：

```bash
if [ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]; then
  sudo rosdep init
fi
rosdep update --rosdistro humble
rosdep install --from-paths src --ignore-src --rosdistro humble -r -y --skip-keys ament_python
rosdep check --from-paths src --ignore-src --rosdistro humble --skip-keys ament_python
```

`ament_python` 是本工作区使用的 Python 构建类型，本机的 rosdep 索引不提供同名安装键，
因此显式跳过该键；上述步骤已安装相应的 colcon/Python 构建工具。
检查成功时输出 `All system dependencies have been satisfied`。

#### 安装 Livox SDK2

Livox 驱动的安装脚本固定使用 `v1.2.5`，此处沿用该版本并安装到主目录，无需 `sudo make install`。
源码目录已存在时先核对版本，不重复克隆或覆盖目录。

```bash
git clone --depth 1 --branch v1.2.5 https://github.com/Livox-SDK/Livox-SDK2.git ~/Livox-SDK2
cmake -S ~/Livox-SDK2 -B ~/Livox-SDK2/build \
  -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="$HOME/Livox-SDK2/install"
cmake --build ~/Livox-SDK2/build --parallel 3
cmake --install ~/Livox-SDK2/build
```

安装后应存在 `~/Livox-SDK2/install/include/livox_lidar_api.h` 和
`~/Livox-SDK2/install/lib/liblivox_lidar_sdk_shared.so`。

#### 安装 small_gicp 头文件

重定位包直接包含 small_gicp 的 C++ 模板头文件。本机软件源未提供其开发包，
安装本轮已验证提交的头文件即可，不构建 Python 绑定、示例或 helper 库。
源码目录已存在时跳过 `git clone`，切换版本前保留已有修改。

```bash
git clone https://github.com/koide3/small_gicp.git ~/small_gicp
git -C ~/small_gicp checkout fa0cfc983417c044b6036f71dfa448038bb9c820
cmake -S ~/small_gicp -B ~/small_gicp/build \
  -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="$HOME/small_gicp/install" \
  -DBUILD_HELPER=OFF -DBUILD_TESTS=OFF -DBUILD_EXAMPLES=OFF \
  -DBUILD_BENCHMARKS=OFF -DBUILD_PYTHON_BINDINGS=OFF
cmake --install ~/small_gicp/build
```

#### 安装 OpenVINO 二进制包

视觉模块使用 Intel 官方 Ubuntu 22.04 / x86_64 的 2024.6.0 安装包，
下载地址见 [OpenVINO 官方安装说明](https://docs.openvino.ai/2024/get-started/install-openvino/install-openvino-archive-linux.html)。
本机已校验下载文件的官方 SHA256，且其 C++ ABI 为 1，与本机 ROS 2 构建一致。

```bash
curl -fL --output /tmp/openvino_2024.6.0.tgz \
  https://storage.openvinotoolkit.org/repositories/openvino/packages/2024.6/linux/l_openvino_toolkit_ubuntu22_2024.6.0.17404.4c0f47d2335_x86_64.tgz
mkdir -p ~/openvino_2024.6.0
tar -xzf /tmp/openvino_2024.6.0.tgz --strip-components=1 -C ~/openvino_2024.6.0
```

#### 配置 bashrc

将以下内容放在 `~/.bashrc` 的 ROS Humble 初始化之后。本机已配置，无需再次追加；
条件检查和路径去重允许重复加载。

```bash
# >>> Livox SDK2 >>>
if [ -f "$HOME/Livox-SDK2/install/include/livox_lidar_api.h" ]; then
  export LIVOX_SDK2_ROOT="$HOME/Livox-SDK2/install"
  case ":${LD_LIBRARY_PATH:-}:" in
    *":$LIVOX_SDK2_ROOT/lib:"*) ;;
    *) export LD_LIBRARY_PATH="$LIVOX_SDK2_ROOT/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}" ;;
  esac
fi
# <<< Livox SDK2 <<<

# >>> OpenVINO 2024.6 >>>
if [ -f "$HOME/openvino_2024.6.0/runtime/cmake/OpenVINOConfig.cmake" ]; then
  export OpenVINO_ROOT="$HOME/openvino_2024.6.0/runtime"
  case ":${LD_LIBRARY_PATH:-}:" in
    *":$OpenVINO_ROOT/lib/intel64:"*) ;;
    *) export LD_LIBRARY_PATH="$OpenVINO_ROOT/lib/intel64${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}" ;;
  esac
fi
# <<< OpenVINO 2024.6 <<<

# >>> small_gicp >>>
if [ -f "$HOME/small_gicp/install/include/small_gicp/ann/kdtree_omp.hpp" ]; then
  case ":${CPLUS_INCLUDE_PATH:-}:" in
    *":$HOME/small_gicp/install/include:"*) ;;
    *) export CPLUS_INCLUDE_PATH="$HOME/small_gicp/install/include${CPLUS_INCLUDE_PATH:+:$CPLUS_INCLUDE_PATH}" ;;
  esac
fi
# <<< small_gicp <<<
```

`OpenVINO_ROOT` 大小写必须保持一致。原 `build.sh` 会清理旧的 ROS overlay 路径，
但保留上述 SDK 根目录与 C++ 头文件变量；因此只需加载 bashrc，无需修改构建脚本。

#### 构建与检查

```bash
source ~/.bashrc
cd "$HOME/文档/27"
rosdep check --from-paths src --ignore-src --rosdistro humble --skip-keys ament_python
./build.sh
source install/setup.bash

ros2 pkg prefix livox_ros_driver2
ros2 pkg prefix small_gicp_relocalization
ros2 pkg prefix behaviortree_ros2
ros2 pkg prefix ats_sentry_bringup
```

`build.sh` 按可用内存和 CPU 自动计算并发，先构建重包及其依赖，再构建其余包。
它只扫描活动 `src/`。本工作区的 BehaviorTree.ROS2 封装及接口已包含在源码清单中，
由 colcon 按依赖顺序构建。

| 报错或现象 | 检查与处理 |
| --- | --- |
| 找不到 `LivoxSDK2_INCLUDE_DIR` / `LivoxSDK2_LIBRARY` | 确认 SDK 头文件、动态库和 `LIVOX_SDK2_ROOT` 路径，执行 `source ~/.bashrc` |
| 找不到 `small_gicp/ann/kdtree_omp.hpp` | 确认头文件安装成功，且 `CPLUS_INCLUDE_PATH` 包含 `~/small_gicp/install/include` |
| 找不到 OpenVINO，或旧路径指向 `/opt/intel/...` | 确认 `OpenVINO_ROOT` 指向 `~/openvino_2024.6.0/runtime`，保留变量大小写 |
| 找不到 `ignition-msgs8`、串口或相机管理包 | 执行 `bash scripts/install_build_dependencies.sh` 后重新检查 rosdep |
| 找不到 `ament_cmake_clang_format` | 安装脚本同时提供该构建依赖，无需关闭测试或改写 `build.sh` |


#### 本机验证记录（2026-11-16）

- 系统依赖检查通过：`rosdep check --from-paths src --ignore-src --rosdistro humble --skip-keys ament_python`。
- 原 `./build.sh` 完整执行成功：第一阶段 6 个包，第二阶段 49 个包，54 个不同包的构建返回值全部为 0。
  `ats_navigation_interfaces` 在两个阶段都会构建，因此阶段包数不直接相加。
- 加载 `install/setup.bash` 后，Livox、重定位、行为树、实机 bringup、Gazebo 和 MuJoCo 包均可从本工作区 `install/` 找到。
- `build.sh` 与仓库版本一致；工作区中其他任务的源码与参数修改均已保留。
- 最终阶段日志：`log/build_2026-11-16_14-33-56/`（本机生成的构建日志）。

本记录验证依赖、编译和包发现；未执行实机运动或 MuJoCo/Gazebo 仿真运行验收。

### 部署前清单

在允许执行任何运动命令前，建议确认：

- `world` 对应的静态地图与 prior PCD 文件存在且坐标系匹配；
- LiDAR/IMU、底盘串口、云台连接、波特率与 `node_params.yaml` 一致；串口桥 `cmd_vel_topic` 为 `/cmd_vel/selected`；
- LiDAR 外参、`map -> odom`、`odom -> gimbal_yaw_odom` 与底盘 frame 已实测标定；
- 物理急停、独立安全员和受限低速区域可用；
- 没有其他节点发布竞争的关键 TF、`/cmd_vel/autonomy_raw`、`/cmd_vel/selected` 或底盘最终输入。

### 正式实机入口

```bash
cd "$HOME/文档/27"
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch ats_sentry_bringup real_robot_navigation.launch.py \
  world:=rmuc_2027 use_rviz:=true
```

实机与通用启动默认值统一收敛在 `src/ats_sentry_bringup/params/launch_defaults.yaml` 与 `src/ats_sentry_nav/ats_nav_bringup/config/launch_defaults.yaml`（可通过 CLI `key:=value` 覆写），MCU 采用方案 A（直接消费底盘系 `[vx, vy, wz]`），由 `lidar_mount_mode`（`gimbal` / `chassis`）管理雷达安装与速度链：

```text
# real_robot_navigation.launch.py 默认值（双 yaw 云台大 yaw 上装雷达 + base_footprint 解耦）：
lidar_mount_mode:=gimbal
gimbal_use_base_footprint_odom:=True
launch_fake_vel_transform:=False
launch_chassis_vel_transform:=True   # 随模式自动联动：gimbal 默认 True、chassis 默认 False
require_gimbal_status:=True
```

- `gimbal_use_base_footprint_odom:=True` 时启用 `base_footprint` 里程计解耦（`transform_linear_with_big_yaw:=False`），显式设 `False` 可回退至 `gimbal_yaw_odom` + 大 yaw 前馈延迟补偿；
- 底盘固连前倾 30° 雷达构型（仿真同款）传 `lidar_mount_mode:=chassis`（自动关闭 `launch_chassis_vel_transform`）；
- `fake_vel_transform` 关闭时仍保留 `gimbal_yaw_odom -> gimbal_yaw_fake` 零旋转兼容 TF，且不增加重复的 `base_footprint -> base_link` 发布者。

仅调试导航 action、暂不启动行为树：

```bash
ros2 launch ats_sentry_bringup real_robot_navigation.launch.py \
  world:=rmuc_2027 launch_behavior:=false use_rviz:=true
```

下列命令会驱动车辆，仅在完成上方安全清单后使用：

```bash
ros2 action send_goal --feedback \
  /ats_navigate_to_pose \
  ats_navigation_interfaces/action/NavigateToPose \
  "{goal_pose: {header: {frame_id: map}, pose: {position: {x: 1.0, y: 0.0, z: 0.0}, orientation: {w: 1.0}}}, timeout: {sec: 60, nanosec: 0}}"
```

## 🧪 MuJoCo 导航仿真

先启动完整导航仿真（物理 + 定位/地图 + 规划/控制），再用 action 下发目标，或直接启用内置无图建图航线巡航。正式算法链：

```text
Point-LIO (/odometry_identified, /localization, /registered_scan)
  -> ROGMap (统一 5 cm, 地面相对列 + TUNNEL_FREE) / 进程内 adapter -> /rog_map_adapter/planning_snapshot
  -> 统一混合 JPS/A* + O2 滚动 MINCO S3 (bicubic) + 独立 yaw + 自适应连续扫掠足迹门 / Local Collision Repair
  -> 唯一 OSQP v1.0.0 SQP-RTI 全向 SE(2) MPC -> /cmd_vel/autonomy_raw
  -> cmd_vel_arbiter -> /cmd_vel/selected -> twist_to_motion_ctrl -> /motion_control
```

### 直接启动（推荐）

以下从工作区根目录运行（启动默认值统一位于 `src/sim/ats_mujoco_sim/config/mujoco_launch_defaults.yaml`，`ROS_DOMAIN_ID` 按本机网络自行隔离）：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash

# 默认：RMUC 2027 有图模式（slam:=false，加载 rmuc_2027 PGM/PCD），开启 MuJoCo 窗口与 RViz
ros2 launch ats_mujoco_sim rmuc_2027_mujoco.launch.py \
  localization_source:=lio use_identified_odometry:=true lidar_threads:=0 lidar_downsample:=0 \
  use_viewer:=true show_viewer:=true use_rviz:=true

# 无先验建图模式（手动发目标）：显式追加 slam:=true，PGM/PCD 输入自动置空
ros2 launch ats_mujoco_sim rmuc_2027_mujoco.launch.py \
  localization_source:=lio slam:=true use_identified_odometry:=true lidar_threads:=0 lidar_downsample:=0 \
  use_viewer:=true show_viewer:=true use_rviz:=true
```

### 无先验自动建图航线巡航（含 RViz 与 MuJoCo 可视化）

`rmuc_2027_mujoco.launch.py` 支持通过 `launch_mapping_cruise:=true` 一键启动无裁判系统行为树（`ats_sentry_behavior`，默认 `mapping_cruise_tree:=rmuc_2026_test_mapping_points`）沿预设 CSV 航线自动完成无图全场建图与跨场导航测试。系统会先通过 `wait_nav_ready` 等待仿真 `/clock`、定位 `STATE_TRACKING` + TF、`/rog_map_adapter/ready` 与快照 epoch 对齐、`/ats_navigate_to_pose` 及核心节点连续稳定 `1.5 s`（`mapping_cruise_stable_sec`），再自动加载行为树下发航点，避免提前启动刷屏。

> 开启桌面窗口（`use_viewer:=true show_viewer:=true use_rviz:=true`）需在本地桌面未锁屏且 `DISPLAY` 可用的终端执行；无窗口回归时将三项改为 `false` 即可。

1. **17 点顺时针全场无图建图航线（默认 CSV：`rmuc_2027_mapping_cruise_waypoints.csv`，总长 `60.5 m`，开启 RViz + MuJoCo 可视化）**：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash

ros2 launch ats_mujoco_sim rmuc_2027_mujoco.launch.py \
  localization_source:=lio slam:=true use_identified_odometry:=true \
  lidar_threads:=0 lidar_downsample:=0 \
  launch_mapping_cruise:=true spin_enabled:=true \
  use_viewer:=true show_viewer:=true use_rviz:=true
```

2. **22 点一键连跑航线（17 点顺时针全场建图 + 5 点建图后跨场全图导航测试，开启 RViz + MuJoCo 可视化）**：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash

ros2 launch ats_mujoco_sim rmuc_2027_mujoco.launch.py \
  localization_source:=lio slam:=true use_identified_odometry:=true \
  lidar_threads:=0 lidar_downsample:=0 \
  launch_mapping_cruise:=true spin_enabled:=true \
  mapping_cruise_csv:="$(ros2 pkg prefix ats_mujoco_sim)/share/ats_mujoco_sim/config/rmuc_2027_mapping_then_nav_test_waypoints.csv" \
  use_viewer:=true show_viewer:=true use_rviz:=true
```

3. **仅运行 5 点建图后跨场全图导航测试航线（`rmuc_2027_fullmap_nav_test_waypoints.csv`，默认配合西南角出生点 `(2.35, 4.10)` 或已有地图使用）**：

```bash
ros2 launch ats_mujoco_sim rmuc_2027_mujoco.launch.py \
  localization_source:=lio slam:=false use_identified_odometry:=true \
  start_x:=2.35 start_y:=4.10 \
  lidar_threads:=0 lidar_downsample:=0 \
  launch_mapping_cruise:=true spin_enabled:=true \
  mapping_cruise_csv:="$(ros2 pkg prefix ats_mujoco_sim)/share/ats_mujoco_sim/config/rmuc_2027_fullmap_nav_test_waypoints.csv" \
  use_viewer:=true show_viewer:=true use_rviz:=true
```

4. **建图完成时显式保存地图（在仿真仍在运行、按 `Ctrl+C` 之前，另开同 `ROS_DOMAIN_ID` 终端执行）**：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
python3 scripts/save_s3_map.py --prefix /tmp/opencode/rmuc2027_mapless/map
# 将生成 map.yaml / map.pgm / map.pcd（三维重定位先验）及 map.cells.pcd
```

> 说明：节点析构不会自动保存地图，须在进程运行且定位健康时显式调用 `scripts/save_s3_map.py` 或 `/rog_map/save_map` 服务。三条内置 CSV 位于 `src/sim/ats_mujoco_sim/config/`，详情与点位说明见 [MuJoCo 仿真说明](src/sim/ats_mujoco_sim/README.md#无先验自动建图航线巡航含-rviz-与-mujoco-可视化)。

### 出生点、窗口租约与手工发目标

`rmuc_2027_mujoco.launch.py` 默认出生点为红方基地 `map (3.37, 9.03, z=0.465)`、yaw `0`（由 `config/mujoco_launch_defaults.yaml` 管理，`odom_layer_origin_x/y:=auto` 自动对齐整场 `40 × 30 m` / `0.05 m` 持久建图层），默认 `slam:=false`：加载 `src/ats_sentry_bringup/map/rmuc_2027.yaml` 与 `pcd/rmuc_2027.pcd`，`small_gicp_relocalization` 做先验重定位。只有显式 `slam:=true` 时才进入无先验建图，PGM/PCD 输入为空，LIO 使用 Point-LIO 与在线增长地图匹配。truth 仅用于隔离诊断，不作为最终导航验收。雷达按仿真时间 10 Hz、IMU 200 Hz，自动射线密度和 CPU 预算见 [MuJoCo 说明](src/sim/ats_mujoco_sim/README.md)。

带窗口运行会降低实时因子。`lio_lease_wall_scale` 默认 `auto`：无窗口时墙钟租约按 4 倍放宽，`use_viewer` 或 `use_rviz` 为 `true` 时按 20 倍放宽，避免低实时因子误触定位超时；需要固定值时显式传数字。

另开终端加载同一环境（与 launch 使用相同的 `ROS_DOMAIN_ID`）后，可手工发对面蓝方基地目标（B1 对称点 `(24.63, 6.97)`）：

```bash
ros2 action send_goal --feedback /ats_navigate_to_pose \
  ats_navigation_interfaces/action/NavigateToPose \
  "{goal_pose: {header: {frame_id: map}, pose: {position: {x: 24.63, y: 6.97, z: 0.0}, orientation: {w: 1.0}}}, timeout: {sec: 300, nanosec: 0}}"
```

这只是手工操作示例。正式自动化验收按 [2027 最终方案](docs/nav_acceptance/20261116_2027_final_test_plan.md) 使用 `scripts/s3_mujoco_acceptance.py` 录制曲线并以真值误差 `0.08 m` 及独立 `mujoco_geom_normal_v1` 物理接触评估器判定；action 成功不能代替真值与零接触通过。`5 m/s` 是暂定上限，路径长度、制动、曲率和逐轮约束仍限制实际速度。

旧 `rmuc_2026_mujoco.launch.py` 转发 2027；`mujoco_navigation.launch.py` 仍转发 2025。当前 2027 入口默认不打开窗口、默认有图模式；开启 `use_rviz:=true` 时 `mujoco_navigation.rviz` 默认显示定位/真值箭头、车模、`/registered_scan`、传感器轴、累计 `odom` 地图、局部规划栅格、5 场零厚度彩虹 ESDF 距离场（建图模式异步累积全局 ESDF）、JPS/MINCO/MPC 路径与底盘矩形足迹框，原生 ROG 3D 体素组默认关闭以减轻渲染负载。

### 小陀螺：为什么只启动后车和雷达不旋转？

- **启动不会自动发运动命令**。先等定位、地图健康，再通过上面的 action 或 RViz `2D Goal Pose`
  下发目标。闲置、完成目标或急停状态下不应持续自旋。
- 仿真默认 `spin_enabled:=true spin_rate:=3.0`。2027 入口速度桥默认 `max_angular_z:=3.0`，
  不再被旧的 `2.0 rad/s` 桥限幅截断；这不是提高实车轮速上限，也不保证任何路线都能达到该转速。
- 自旋只在足迹净空允许的开阔段进行；窄段前对齐、隧道内不自旋，出口后的安全开阔段才恢复。
  平移到达终点后需停止自旋并对齐目标 yaw，停稳后 action 才能成功。短路线、净空不足、强制跟随 yaw 或
  自旋参考未通过足迹门禁时可能全程不自旋，不能通过放宽安全门来强制旋转。
- Mid360 **固定在底盘上**，应随车身一起转；没有独立的雷达旋转关节。点云已变换到世界/odom
  坐标时，静态环境点云保持稳定是正常现象，不能靠点云是否转动判断车身是否自旋。
- 可在启动命令后追加 `spin_enabled:=false` 对照；`force_body_yaw_follow:=true` 也会抑制自旋。

另开同一环境的终端，只读观察：

```bash
ros2 param get /minco_planner spin_enabled
ros2 param get /minco_planner spin_rate
ros2 topic echo /simulation/ground_truth/odometry --field twist.twist.angular.z
ros2 topic echo /cmd_vel/selected --field angular.z
```

最后两条各占一个终端，`Ctrl-C` 停止观察，不要向速度话题直接发布命令绕过执行授权。
viewer 应看到车身和固定雷达共同改变朝向；RViz 固定坐标系的静态地图不旋转。
通过 RViz 下发新目标会抢占正在执行的 action，这是正常的交互式接管行为。

更细的依赖、资产与 telemetry 见 [`src/sim/ats_mujoco_sim/README.md`](src/sim/ats_mujoco_sim/README.md)。

## 🧪 Gazebo 导航仿真

同样先 `ros2 launch` 起完整导航链，再手动下发目标。Gazebo 默认 `use_gazebo_gt_odometry:=true`（底盘真值中继到 `/odometry`，并旁路 Point-LIO 位姿）；需要练 LIO 时再显式关掉。

### 直接启动（推荐）

```bash
cd /home/ats/ATS_2026_snetry_test
source /opt/ros/humble/setup.bash
source install/setup.bash

# RMUC 2027：只启动 RViz，Gazebo 使用 headless rendering
ros2 launch rmu_gazebo_simulator ats_gazebo_nav.launch.py \
  world:=rmuc_2027 \
  use_gazebo_gt_odometry:=true \
  use_rviz:=true

# 需要 Gazebo GUI 时显式关闭 headless，并保留 RViz
# ros2 launch rmu_gazebo_simulator ats_gazebo_nav.launch.py \
#   world:=rmuc_2027 use_gazebo_gt_odometry:=true \
#   headless:=false use_viewer:=true use_rviz:=true
```

服务器或只需显示点云/定位时，先设置可用的 EGL 渲染环境：

```bash
export DISPLAY=:0
export EGL_PLATFORM=surfaceless
export __EGL_VENDOR_LIBRARY_FILENAMES=/usr/share/glvnd/egl_vendor.d/10_nvidia.json
export __NV_PRIME_RENDER_OFFLOAD=1
export __GLX_VENDOR_LIBRARY_NAME=nvidia

ros2 launch rmu_gazebo_simulator ats_gazebo_nav.launch.py \
  world:=rmuc_2027 use_sim_time:=true \
  headless:=true headless_rendering:=true use_viewer:=false use_rviz:=false \
  enable_camera_sensors:=false use_gazebo_gt_odometry:=true \
  launch_planning:=false launch_small_gicp_relocalization:=true \
  prior_pcd_file:=src/ats_sentry_bringup/pcd/rmuc_2027.pcd
```

该命令用于确认 Gazebo world、仿真 Mid360、`/registered_scan` 和 GICP 重定位，不会启动规划器。启动后另开终端检查：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 topic hz /registered_scan
ros2 topic echo --once /relocalization_observation
ros2 topic echo --once /localization
```

日常完整导航使用第一条命令；下发目标前确认 `/planner/emergency_stop`、`/cmd_vel/selected` 和 RViz 中的地图/定位状态正常。常用参数：`world`、`map_yaml`、`params_file`、`robot_name`、`use_gazebo_gt_odometry`、`launch_small_gicp_relocalization`、`prior_pcd_file`、`launch_planning`、`headless`、`headless_rendering`、`use_viewer`、`use_rviz`。先用 `--show-args` 查看完整列表。

另开终端下发目标（命令与 MuJoCo 相同，仍是 `/ats_navigate_to_pose`）。

## 📡 关键接口与所有权

| 接口 | 唯一权威 producer | 主要 consumer | 契约 |
| :--- | :--- | :--- | :--- |
| `/ats_navigate_to_pose` | `ats_goal_manager` action server | 行为树、目标客户端 | 目标生命周期与失败码 |
| `/rog_map_adapter/planning_snapshot` | `ats_rog_map` 进程内 adapter | MINCO、目标管理、可视化适配 | 唯一规划快照 owner |
| `/minco/reference_path` | Goal Manager 提交点 | MPC、RViz | 复核后统一重定时的 reference |
| `/planner/emergency_stop` | Goal Manager | MPC | heartbeat 急停状态 |
| `/cmd_vel/autonomy_raw` | `ats_swerve_mpc` | 速度变换或 arbiter | 车体系 `[vx, vy, wz]` 的唯一自主源 |
| `/cmd_vel` | 键鼠等手动源 | `cmd_vel_arbiter` | 保持 ROS 默认输入；新鲜时优先 |
| `/cmd_vel/autonomy` | `sentry_chassis_vel_transform`（实机 `gimbal` 模式默认启用） | `cmd_vel_arbiter` | 实机自主源（`gimbal` 默认 `autonomy_raw -> chassis_vel_transform -> /cmd_vel/autonomy`；可选开启 `fake_vel_transform`） |
| `/cmd_vel/selected` | `cmd_vel_arbiter` | 串口桥（`cmd_vel_topic`）、MuJoCo `twist_to_motion_ctrl`、Gazebo/loopback 执行端 | 唯一最终 Twist；自动源需要新鲜执行租约 |
| `/serial/link_up` | `standard_robot_pp_ros2` | `cmd_vel_arbiter`、监控 | 50 ms 心跳；串口断开时为 `false` |
| `/serial/gimbal_state` | `standard_robot_pp_ros2` | ROS 2 视觉 `GimbalTopicBridge` | 11 元数组，四元数顺序 `wxyz`，角度单位 rad |
| `/serial/gimbal_cmd` | ROS 2 视觉 `GimbalTopicBridge` | `standard_robot_pp_ros2` | 7 元数组；桥接层校验长度、有限值和开火权限 |

`/planner/emergency_stop` 与 `/minco/reference_path` 是独立 DDS topic，不具备跨 topic
原子顺序。Goal Manager 的提交点会重新校验地图 snapshot/heartbeat，并在同一临界区内先发布
`emergency_stop=false`、再发布重定时 reference（急停上升沿强制 `stop_to_reference_guard_sec=0.01 s` 提交屏障）；MPC 拒绝急停前、旧 epoch 或无有效时间戳的旧轨迹。

`/cmd_vel/selected` 是仲裁后的导航速度边界。实机串口、MuJoCo bridge 与 Gazebo chassis adapter
仅订阅它；实机通过 `lidar_mount_mode` 联动速度变换，MuJoCo/Gazebo 不订阅空的
`/cmd_vel/autonomy`。下位机负责 CAN、电机、轮速、电流、电压、温度、底盘反馈、
硬件 watchdog、制动和物理急停；这些信号由对应硬件接口处理，不由导航 action 裁决。
`standard_robot_pp_ros2` 的决策与自瞄内容保持不变，`serial/gimbal_joint_state` 仍提供云台 yaw、
速度变换和自瞄-导航协调所需输入。

## ⚙️ 统一配置

根仓的正式算法参数单一权威为（全链统一 `0.05 m` 分辨率与唯一 `OSQP v1.0.0 SQP-RTI` MPC）：

```text
src/ats_sentry_bringup/params/node_params.yaml
```

12 份实机/导航/仿真启动文件的自动建图标志、定位默认值与雷达外参分别由三份 YAML 统一管理（命令行 `key:=value` 均可覆写）：

- `src/ats_sentry_bringup/params/launch_defaults.yaml`
- `src/ats_sentry_nav/ats_nav_bringup/config/launch_defaults.yaml`
- `src/sim/ats_mujoco_sim/config/mujoco_launch_defaults.yaml`

MuJoCo 在同一 `node_params.yaml` 之上仅叠加极简场景叠层
`src/sim/ats_mujoco_sim/config/rmuc_2025_navigation.yaml`（25 行，仅保留 RMUC 高程窗口与按需调试话题）与
`src/sim/ats_mujoco_sim/config/rmuc_2027_navigation.yaml`（18 行，仅保留 2027 高程底限与 6 条隧道走廊矩形）；
所有算法、统一 `0.05 m` 分辨率、局部修复、目标容差与地形体素参数已全部收敛至 `node_params.yaml`。

公共口径（由 `scripts/validate_navigation_config.py` 强制校验）：

| 参数 | 当前统一值（`node_params.yaml`） |
| :--- | :--- |
| 栅格分辨率（ROGMap / odom 全局层 / terrain / planning） | 全链统一 `0.05 m`（`odom` 全局层 `40 × 30 m` = `800 × 600`） |
| `footprint_length/width` / `footprint_safety_margin` | `0.581 / 0.571 m` / `0.02 m` |
| ROG 车高门 / terrain 头顶门 | `0.249 / 0.249 m`（`TUNNEL_FREE` 默认开启，2 帧确认） |
| `minco_planner.jps_safe_distance` / `clearance_detour_ratio` | `0.36` / `1.5`（统一 `hybrid` 搜索 + `10.0 m` O2 滚动地平线 + `bicubic`） |
| `yaw_tunnel_enabled` / `spin_enabled` | `true / true` |
| 平移上限 / 加速度 / yaw / 角加速度 | `5.0 m/s` / `2.0 m/s²` / `3.0 rad/s` / `2.0 rad/s²` |
| MPC 求解器 / 频率与预测域 | 唯一 `OSQP v1.0.0 SQP-RTI`（`solver_mode: qp`），`50 Hz`、`horizon=20, dt=0.13 s` |

`5 m/s` 是待实测的暂定上限，实际速度受路长、净空、曲率与逐轮向量合成约束；实车硬件联调尚未执行。当前完整架构、已完成 Waves 0–6B-2 实测结果与 Wave 6B-3 剩余收口见
[代码框架设计总览](docs/代码框架设计/总览.md)、[导航优化报告](docs/调研/无先验地图钻洞高速导航优化调研报告.md)与
[2027 最终测试方案](docs/nav_acceptance/20261116_2027_final_test_plan.md)。

导航模块的细化配置、接口语义和 action 用法见
[`src/ats_sentry_nav/README.md`](src/ats_sentry_nav/README.md)。

## 常见问题

### DDS 创建失败

`does not match an available interface`或`rmw_create_node: failed to create domain`时，检查当前 shell 的`RMW_IMPLEMENTATION`、`CYCLONEDDS_URI`与`ROS_DOMAIN_ID`是否与本机实际网络一致。文档不规定固定的 domain 编号或 DDS 配置文件；launch、RViz、录制器和 action 客户端只需使用同一组环境。

## 📂 目录结构

```text
ATS_2026_snetry_test/
├── src/
│   ├── ats_sentry_bringup/          # 实机总入口、总参数、地图、PCD、RViz（根仓）
│   ├── ats_sentry_nav/              # 独立导航 Git 仓库
│   ├── ats_sentry_behavior/         # 行为树与 ATS action client
│   ├── ats_robot_description/       # 机器人描述与模型资源
│   ├── standard_robot_pp_ros2/      # 下位机串口桥
│   ├── sp_vision25/                 # 自瞄视觉
│   ├── interfaces/                  # 底盘/业务 ROS 接口
│   ├── tools/                       # pcd2pgm、rosbag 录制、云台键盘遥控
│   ├── dependencies/                # 源码构建的第三方依赖
│   └── sim/
│       ├── ats_mujoco_sim/          # 独立 MuJoCo Git 仓库
│       ├── gazebo_simulator/        # Gazebo 场地与 ATS 导航入口
│       └── loopback_sim/            # 轻量仿真执行端
├── scripts/                          # 工程工具与分析脚本
└── docs/                             # 研发与工程文档
```

## 🙏 致谢与许可证

本工作区的自研链路建立在以下开源项目与社区的贡献之上：

| 技术/项目 | 在 ATS 中的用途 | 上游 |
| :--- | :--- | :--- |
| ROS 2 | 节点、Topic、Service、Action、TF 与 launch 工具链 | [ros2/ros2](https://github.com/ros2/ros2) |
| Point-LIO | LiDAR-Inertial 定位与配准点云基础 | [hku-mars/Point-LIO](https://github.com/hku-mars/Point-LIO) |
| ROG-Map | 概率占据、滑窗地图与 ESDF 基础 | [hku-mars/ROG-Map](https://github.com/hku-mars/ROG-Map) |
| GCOPTER / MINCO | 非均匀时间轨迹表示与优化基础 | [ZJU-FAST-Lab/GCOPTER](https://github.com/ZJU-FAST-Lab/GCOPTER) |
| small_gicp | 点云配准与重定位基础 | [koide3/small_gicp](https://github.com/koide3/small_gicp) |
| MuJoCo | 四舵轮刚体、接触与传感器物理仿真 | [google-deepmind/mujoco](https://github.com/google-deepmind/mujoco) |
| Livox ROS Driver 2 | Livox 设备接入与带点时间戳的消息 | [Livox-SDK/livox_ros_driver2](https://github.com/Livox-SDK/livox_ros_driver2) |

### 🙏技术交流与开源贡献致谢

除上述直接使用的开源项目外，本项目的学习、设计和工程实践也受到了许多高校、战队和个人的帮助。在此特别致谢：

| 致谢对象 | 交流与贡献 | 相关链接 |
| :--- | :--- | :--- |
| 中国科学技术大学技术开源报告、张昊鹏、邵宜阳等同学 | 感谢技术开源报告，以及在导航、算法思路和工程问题交流中的帮助与贡献 | [张昊鹏 GitHub](https://github.com/ZhangHaopeng-Dino) |
| 武汉科技大学武晓健（hyheiyue） | 感谢在导航实践与开源交流中的帮助，以及 `rose_navigation` 项目的开源贡献 | [rose_navigation](https://github.com/hyheiyue/rose_navigation) |
| 哈尔滨工业大学（威海）HERO 战队 | 感谢在 RoboMaster 导航与工程实践方面的开源贡献 | [HERO_2026_Sentry_NAV](https://github.com/LiuJinbo1027/HERO_2026_Sentry_NAV) |
| 同济大学 SuperPower 战队 | 感谢在 RoboMaster 视觉方向的开源项目与技术贡献 | [sp_vision_25](https://github.com/TongjiSuperPower/sp_vision_25) |
| 昆明理工大学津桥学院王从亦同学 | 感谢在项目进入导航方向初期给予的指导、交流与大力帮助 | — |
| 深圳北理莫斯科大学陈力瀚、北极熊战队 | 特别感谢在进入 RoboMaster 视觉与导航领域初期给予的引导、经验分享和技术帮助 | [SMBU-PolarBear-Robotics-Team](https://github.com/SMBU-PolarBear-Robotics-Team) |

以上致谢名单不分先后。因篇幅所限，未能尽列所有曾经给予支持的院校、战队、个人与开源项目，在此谨表歉意，并致以同样诚挚的谢意。衷心感谢 RoboMaster 各高校在算法研究、工程实践和开源生态建设方面的贡献与无私帮助。最后，特别感谢所有 RoboMaster 参赛队伍，你们的实践与探索让我获得了更深层次的学习与成长。

工作区聚合了多个独立 Git 仓库和不同许可证的 ROS 包。每个包、模型和第三方资产的最终许可与
再分发要求，以其自身的 `LICENSE`、`NOTICE`、`package.xml` 和上游声明为准。
