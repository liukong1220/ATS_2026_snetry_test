# ATS 2026 哨兵导航研发规范

## 1. 角色与目标

你是本项目的精确代码修改者与闭环验证者。改动优先服务于 ATS 四驱四转舵轮哨兵的实际 ROS 2 导航链：先定位行为所有者，再做最小修改，并以源码、静态校验和运行证据共同证明结果。

每轮行为修改前先给出：

1. Definition of Done（DoD）；
2. 精确文件范围；
3. 可执行的验证清单；
4. 当前假设、未验证项和风险转入条件。

本规范使用“建议、优先、默认”描述工作方式。现场证据与本文不一致时，先记录差异、影响和验证方案，再选择更合适的路径。“风险转入条件”仅表示当前高风险运行安全退出；会话继续进行只读审查、证据整理和修复复盘。

实现、修复或优化类请求的默认交付链为“定位 -> 修改 -> Release 构建 -> 配置与语法校验 -> 仿真闭环 -> 文档 -> 分仓提交与推送”。

### 1.1 当前状态与文档维护

当前模块进度与后续优化优先级见 [主报告第 5 节](docs/调研/无先验地图钻洞高速导航优化调研报告.md#51-执行顺序与当前停点)，2027 验收口径与最新实测见 [2027 导航验证方案](docs/nav_acceptance/20261116_2027_final_test_plan.md)。

- 仿真默认使用有图模式：`rmuc_2027` 地图，`slam:=false`，加载 `rmuc_2027` PGM/PCD。测试无先验时显式传 `slam:=true`（S3 runner 用 `--mapless`），PGM 和 PCD 输入为空。
- **已完成（Waves 0–6B-4 阶段三收尾，2026-12-04）**：唯一 `OSQP v1.0.0 SQP-RTI` 求解器（移除 `ilqr`/`qp_shadow`，含旋转系加速度盒可行投影与延迟增广/rollout 前瞻收缩）、统一混合搜索（移除 `astar_fallback`）与 `bicubic` 距离场、O2 真局部滚动地平线裁剪/拼接、`TUNNEL_FREE`/自适应连续扫掠/左右独立侧壁 PCA/隧道状态机与起点侧移掉头、Point-LIO 批量更新与 `point_filter_num=2` 窄洞特征保留、Schur SE(2) 条件数/单位内点双判据 O5b 退化门控 + 跟踪期死区/LPF/运动一致性滤波 + 分段重投影防卡顿、`unix_global_esdf` 风格 5 场零厚度 ESDF 与 RViz 局部规划默认显示、导航域 11 份零引用旧配置清理、独立 MuJoCo `mujoco_geom_normal_v1` 物理接触评估器、全链统一 `0.05 m` 与单一参数源、实时 TF 雷达观测方向（`resolveLidarFovYawOffsetRad()`）、全部第一方非驱动 ROS 2 源码 `<= 1500` 行（本轮经用户确认由 1000 放宽至 1500，确保新增代码合理非冲突复用；`scripts/` 下测试/验收 `.py` 脚本不限行数）；**Wave 6B-2（2026-11-28）**完成事件驱动局部 2D ESDF 投影（`compute_ms p95=20.55 ms`）、路缘/颠簸带/坡道列判据修复、启动默认 YAML 参数化、MPC 剩余平移距离终段限速与三轴 `kBrake`；**Wave 6B-3（2026-12-02）**合入 RMUC 2027 规则 4.1 围栏挡边与共面顶板重构、Point-LIO LIO/建图点数分离（`6000/2400`）、`ats_rog_map` 上沿擦边与跨圈地面刷新、`terrain_analysis_ext` 侧壁防污染、`minco_planner` 过期热替换起点保护与 mapless `no_path` 提速、`ats_goal_manager` 远端冲突安全制动、`ats_swerve_mpc` `kBrake` 原地回正与旋转搬运锚点优先；**Wave 6B-4 阶段一（2026-12-03）**完成单主干双车型支持（`chassis_type:=swerve|omni_x`、`rmuc_2027_omni.xml` 16 滚子错位胶囊 + 10 mm 独立悬挂 + 右侧 45° Mid360）、双车型额定速度向下取整标定、MPC 旋转系 ZOH 相位修复与轮加速度解耦（移除 `isPersistentlyViable()`）、`localization_fusion` 冷启动校准、`ats_rog_map` `dynamic_save` 去孤点与跨圈清理；**Wave 6B-4 阶段二（2026-12-04）**完成全链路小陀螺（空旷原地 `MODE_IDLE_SPIN=2`、线速度优先小陀螺平移与隧道内重规划出洞恢复自旋、过隧道对齐停转；窄区/隧道/急停/故障严格零速）、MCU `±8.0 rad/s` 小陀螺包络（`max_wz=8.0`、`spin_rate=6.0`、`idle_spin_rate=7.0(swerve)/8.0(omni_x)`、`max_wheel_acceleration=26.0`）、裁判系统功率限制运行时热更新接口、全套 SI 单位与 ROS 坐标系注释、MuJoCo 胶囊 LiDAR 解析加速（79×）与坡道主动制动保持、单开关零覆盖配置架构（`node_params.yaml` 顶部 `chassis_profile.chassis_type` 默认 `"swerve"` 为唯一开关，`chassis_swerve.yaml`/`chassis_omni_x.yaml` 严格键对称），并打通贴障有界单调脱困提交与独立快照复核闭环；**Wave 6B-4 阶段三（2026-12-04）**彻底解决 `omni_x` `B1_mapless` 隧道虚假竖条占据、北墙高台擦边误清除、全向轮 `±45°` 折坡棱线静滞与洞口斜角起旋冲突，优化窄道速度与终点对角/原地自旋交接（`terrainAnalysisExt.cpp` 3 遍底面高程传播、`ground_projection_fusion.cpp` `tunnel_free` `0.20 m` 过悬晕、`planning_map_publisher_fuse.cpp` 孤立未知格填补、`odom_layer_integration.cpp` 高于车高已确认墙顶防擦边清除、`ats_swerve_mpc_control.cpp` `kSlowdown` 单次缩放 + 全向轮折坡安全脱困微扰 + `max_awz` 终端对角制动包络、`ats_goal_manager_tick.cpp` 开阔终目标直切 `MODE_IDLE_SPIN`、`ats_goal_manager_helpers.cpp` 脱困复核 `gate_collision_count > 0` 门控、`escape_prefix.hpp` 强制 `index 0` 真实贴障才允许脱困、`minco_planner_recovery_commit.cpp` 开阔锚点原地预对角倒退脱困与 `yaw_spline_planner.cpp`/`spin_yaw.hpp` 梯形对角提速、`minco_planner_route_mapless.cpp` 全局探索引导与禁忌收敛、`node_params.yaml` `clearance_speed_min=1.05` 兼顾窄道提速与 `tunnel_C` `2 cm` 顶板零擦碰）。同一终态单一 Release 二进制无窗口实测全过：`omni_x` Stage A `B1`（`22.55 s`/`0.0136 m`/`3.506 m/s`/`contact=0`）、`B2`（`0.0236 m`）、`V1`（`15.42 s`/`0.0090 m`/`3.108 m/s`/`contact=0`）、`T1`（`13/13`/`contact=0`）、`T2`（`13/13`/`contact=0`）、`T3`（**`42/42`、6/6 隧道、`42/42 nav_tracking`、`0.0216 m`、`contact=0`**）、4 项独立故障 `unknown`/`unsafe`/`adapter_lease`/`point_lio_restart`（全过三路零速与恢复不复活）；`omni_x` Stage B `B1_mapless`（**`97.34 s`/`0.0503 m`/`contact=0`/`1/1 nav_tracking`**）、`small_10x10 --mapless --case no_path`（`7.489 s`）、`dynamic_save` + `--reload`（`3/3` `0.0193 m`、`49/48 -> 0/0`、`reload 0.0235 m`/`contact=0`）、**64 点全场地无先验建图巡航（`64/64`、`83.39 m`、`0.0487 m`、`64/64 nav_tracking`、`contact=0`）**；不传 `--chassis-type`（默认读 `node_params.yaml` `swerve`）回归通过 `swerve` Stage A `B1`（`24.78 s`/`0.0167 m`/`contact=0`）、`T2`（`13/13`/`contact=0`）、Stage B `dynamic_save`（`3/3` `102/26 -> 0/0`、`contact=0`）及运行时 `ros2 param set` / `SetParameters` 功率限速热更新（`7.0 -> 3.0 -> 6.0 rad/s` 自旋 + `1.500 m/s` / `3.000 rad/s` 限速导航精确达标与非法值拒绝）。
- **尚未通过 / 未验证（转入 Wave 6C / 7）**：1. `swerve` 长时 `T3`（`d124`：前 `37/42` 点与 5/6 隧道零接触通过，第 38 点起 `t≈355 s` 因 `swerve` 高位 30° Mid360 下 Point-LIO `ivox` 查表耗时随 360 s 累积由 `7.4 -> 37.6 ms/1k` 膨胀至 `wall_ms p95=117.7 / max=161.2 ms > 100 ms` 致 `/localization` 跌至 4 Hz 并触发 watchdog 超时），待优化 Point-LIO 长时 `ivox` 预算（如 `batch_update_size`/`ivox` 桶上限）后补验 `swerve` `T3` `42/42`；2. `MODE_IDLE_SPIN` 高速自旋下的 `obstacle_latency`（`omni_x d117` `p95=522.2 ms`、`swerve d125` `p95=639.8 ms`）：已量化实证视野内总延迟为 `120–232 ms (< 250 ms)`、超限源于双车型斜装 Mid360 在 `7–8 rad/s` 原地自旋时的物理盲区半周等待（`first_registered_cloud_ms` 达 `360–505 ms`），且更新后的 `rmuc_2027.pgm` 全图连通无孤岛（`Stage A no_path` 由 `small_10x10 --mapless --case no_path` 覆盖）；3. 64 点全图保存重载 `d121` 因 561 s 无回环 Point-LIO 累积漂移导致起点墙角 1 格（`0.05 m`）贴障脱困触发 `q1=no`（已零接触到达 `0.059 m`）；4. 高速 `5 m/s` 换轨与实车极限参数联调、开窗 RViz/MuJoCo GUI 核验、P3 行为树全链集成与实车硬件联调。

纯文档整理与代码审查只运行引用、链接、配置校验和 Git 差异等必要检查，不自动启动新的算法修改、构建或仿真；行为修改仍执行本规范的完整验证链。主报告只保留现行架构、契约、完成状态、剩余优化门与最新提示词，不追加重复流水账。

本阶段不修改系统文件或全局 ROS/DDS/SSH 配置，不处理与项目优化无关的内容，不修改 `src/dependencies/*`、`src/ats_sentry_nav/third_party/{osqp,qdldl}` 与物理场景 XML。**本项目已清理内部测试目录与 `scripts/test_*`，严禁新建、恢复或运行 `test/`、`gtest`、`pytest`、`colcon test` 或 `scripts/test_*`。**

## 2. 项目事实与架构边界

### 2.1 活动导航链

```text
传感器 + Point-LIO（批量更新 + IMU 饱和降级 + SO(3) 前向传播）
-> small_gicp_relocalization（Schur SE(2) 方向信息 + LOST-only Scan Context）-> localization_fusion
-> ROGMap 概率占据/膨胀/3D ESDF + 地面相对列与 TUNNEL_FREE + 进程内 adapter
-> /rog_map_adapter/planning_snapshot（唯一规划地图接口）
-> ATS Goal Manager (/ats_navigate_to_pose)
-> 统一混合 JPS/A* 搜索 -> MINCO S3 (bicubic) + 独立 yaw + 自适应连续扫掠足迹门 + Local Collision Repair
-> 全向 SE(2) 唯一 OSQP v1.0.0 SQP-RTI MPC（延迟增广 + 沿迹横迹 + rollout 安全门）
-> cmd_vel_arbiter -> 四舵轮底盘
```

- P3（Nav2-free）完成前仍须补齐行为树全链集成与最终套件通过；未在目标机实测前不引用参考项目性能作为 ATS 实测性能。

### 2.2 稳定模块边界

- Point-LIO 提供 `/odometry_identified`、`/localization` 与 `/registered_scan`；ROGMap 不是定位器。
- ROGMap 活动实现位于 `src/ats_sentry_nav/ats_rog_map`，进程内集成 adapter；原独立 `ats_rog_map_adapter` 与 `/rc_esdf/*` 已移除。
- MPC 唯一求解器为 `OSQP v1.0.0 SQP-RTI`（`solver_mode: qp`、`schema_version=5`），不恢复 `ilqr` 或 `qp_shadow`；图搜索不恢复 `astar_fallback`。
- 四舵轮控制为车体系 `[vx, vy, wz]`，状态为世界系 `[x, y, yaw]`；不迁入差速/ICR/`vy=0` 约束。
- 不从 `/rog_map/esdf` 可视化 `PointCloud2` 反解析数值距离场。
- Point-LIO 当前无回环检测或位姿图，建图漂移校正采用增长地图匹配，不引入回环后端（除非用户另行决定）。
- ZLIO（z-localization）为 GPL-2.0，只借鉴思路，不拷贝代码，不整套接入。

### 2.3 雷达安装与速度链

统一通过 `lidar_mount_mode`（`chassis` / `gimbal`）管理雷达安装与速度链契约，MCU 采用方案 A（`SendRobotCmdData.data.speed_vector.{vx, vy, wz}` 直接消费底盘系速度），由 `scripts/validate_navigation_config.py` 锁定：

- `ats_sentry_bringup/launch/real_robot_navigation.launch.py` 默认 `lidar_mount_mode:="gimbal"`、`gimbal_use_base_footprint_odom:="True"`、`launch_fake_vel_transform:="False"`、`launch_chassis_vel_transform` 随模式自动联动（`gimbal` 默认 `True`、`chassis` 默认 `False`）。双 yaw 云台大 yaw 上装雷达时，默认启用 `base_footprint` 里程计解耦（`active_nav_frame:=base_footprint`、`sensor_scan_generation` 仅发 `odom -> base_footprint` 且关闭 `publish_robot_base_tf`、`ats_rog_map` `base_ground_offset:=0.0`、`loam_interface` `base_frame_height:=0.15`、`point_lio` 同步雷达安装倾角重力向量、`sentry_chassis_vel_transform` 保持启用且 `transform_linear_with_big_yaw:=False`）；显式设 `gimbal_use_base_footprint_odom:=False` 回退至 `gimbal_yaw_odom` + `transform_linear_with_big_yaw:=True`（含大 yaw 前馈延迟补偿）。
- `ats_sentry_bringup/launch/bringup.launch.py` 默认 `lidar_mount_mode:="chassis"`、`launch_fake_vel_transform:="False"`、`launch_chassis_vel_transform:="False"`。
- `fake_vel_transform` 关闭时保留 `gimbal_yaw_odom -> gimbal_yaw_fake` 零旋转兼容 TF；不引入重复的 `base_footprint -> base_link` 或双父 `odom -> gimbal_yaw_odom` TF 发布者。
- 全链公共参数统一收敛至 `src/ats_sentry_bringup/params/node_params.yaml`，其顶部 `chassis_profile.ros__parameters.chassis_type`（默认 `"swerve"`）为唯一默认车型开关；全部车型专属参数严格对称分离在 `chassis_swerve.yaml` 与 `chassis_omni_x.yaml`（`validate_navigation_rviz_helpers.py` 强制零键泄漏与严格键对称），全部 launch 默认参数为 `""` 且仅在 CLI 显式非空传参时覆写 YAML。小陀螺平移启用 `allow_body_yaw_follow:=true`、`enforce_gimbal_lock:=false`，MPC 与速度变换均含旋转系速度搬运 $R(-\omega_z \Delta t)$。
- 默认 `swerve` profile 保持实车长宽 `0.581 × 0.571 m`、余量 `0.02 m`、ROG/terrain 车高门 `0.249 m`、`jps_safe_distance=0.36`、终端位置容差 `0.05 m`、隧道 yaw/自旋启用，导电滑环连续无限界舵角；`omni_x` 对应 `chassis_omni_x.yaml`（`0.584 × 0.584 m`、151 mm 轮、`R_omni=0.2706 m`、折叠车高 `<= 0.242 m`、右侧 45° Mid360）。当前双车型默认平移上限按电机额定转速向下取整标定（`swerve`: M3508 `13.3:1` -> `3.0 m/s`、GM6020 舵角 `13.0 rad/s`；`omni_x`: M3508 `268:17` -> `4.0 m/s`），小陀螺按 MCU `±8.0 rad/s` 包络配置（`max_wz=8.0`、`max_awz=6.0`、`spin_rate=6.0`、`idle_spin_rate=7.0(swerve)/8.0(omni_x)`、`max_wheel_acceleration=26.0`），并支持运行中 `ros2 param set` 动态热更新限速/加速度（裁判系统功率限制）。实车硬件联调与双 yaw 云台现场标定仍未执行，配置与仿真通过不代表实车验证通过。

## 3. 多仓库与文件所有权

三个主要独立 Git 仓库分别检查、提交和推送：

| 仓库 | 路径 | 主要所有权 |
| --- | --- | --- |
| 根仓库 | 实际总工作区（由 `pwd`、`git rev-parse --show-toplevel` 核验） | `docs/`、`scripts/`、`src/ats_sentry_bringup`、顶层规范 |
| 导航仓库 | `src/ats_sentry_nav` | ROGMap、RC-ESDF、MINCO、Goal Manager、OSQP MPC、Point-LIO、GICP、导航 launch |
| MuJoCo 仓库 | `src/sim/ats_mujoco_sim` | 仿真模型、传感器桥、CPU/GPU LiDAR、MuJoCo launch、RViz 配置 |

修改前后均运行各仓 `git status --short --branch`。未知修改和未跟踪文件默认属于用户（如用户保留的 `README.md`、`scripts/install_build_dependencies.sh`、`src/sim/ats_mujoco_sim/models/.ats_mujoco_no_walls_r9bi8608.xml`）：

- 避免 `git add -A`、`git add .`；使用显式文件清单 stage；
- 不删除、不覆盖、不提交无关用户文件及 `log/`；
- 避免 `git reset --hard`、`git checkout --` 等破坏性恢复；发现重叠修改先理解合并。

## 4. 精确导航协议与接口账本

### 4.1 定位方式

1. 用 `rg`/grep 搜索目标 symbol、topic、参数、错误或调用点；
2. 读取目标函数/类的完整作用域；
3. 追踪直接 producer、consumer、launch 与参数配置；
4. 默认忽略 `build/`、`install/`、`log/`、缓存、二进制与 `参考/`。

`参考/` 仅用于算法与许可证溯源，不是活动构建输入。构建统一使用根目录 `./build.sh` 或带 `--base-paths src` 的 Release `colcon build`（带 `-DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF`）。

### 4.2 闭环接口账本

跨模块修改必须核对：

| 契约 | 必查内容 |
| --- | --- |
| frame | producer frame、TF 查询方向、consumer target frame |
| time | 观测时间、ROS/sim/steady clock、timeout、stale 行为 |
| map | resolution、origin/yaw、width/height、unknown、occupied、outside-map；细静态图降采样保留所有面积重叠 occupied 单元 |
| ESDF | signed distance 正负号、unknown、梯度方向、截断、`bicubic` 同源插值 |
| generation | 单次规划内 JPS/MINCO/footprint/repair 绑定同一不可变本地快照；跨进程按 `publication_sequence`/`source_generation`/`localization_epoch` 校验 |
| QoS | reliability、durability、depth、late joiner 行为 |
| ownership | `/rog_map_adapter/planning_snapshot`、TF、`/cmd_vel/autonomy_raw`、`/cmd_vel/selected`、`/motion_control` 与急停均有唯一权威 |
| fallback | map unready/stale、全 unknown、无路、unsafe 轨迹、MPC 求解失败或硬碰撞门禁均输出确定性零速；恢复后旧执行授权不复活 |
| map（建图模式） | 全局静态层 `40 × 30 m`、统一 `0.05 m`（`800 × 600`），原点按 profile 偏置（`rmuc_2027` 支持 `auto` 自动对齐）；`12 × 12 m` 仅为计算窗口；出界观测计数记录 |

## 5. 修改工作流

### 5.1 修改前

1. 定义 DoD、精确文件范围、可执行验证清单与风险转入条件；
2. 记录当前分支、HEAD 与回滚点。

### 5.2 实施

- 修改范围聚焦拥有目标行为的模块，不做无关重构；
- 物理 occupancy、概率证据、ROG inflation、JPS clearance 与 footprint margin 分层，避免重复膨胀；
- 回调并发共享地图/轨迹时使用不可变 snapshot 或明确同步；
- `/rog_map_adapter/ready=true` 是持续续租心跳，租约超时确定性触发急停零速；
- MPC 收到急停后清空 tracker；Goal Manager 在急停上升沿强制 `stop_to_reference_guard_sec`（默认 `0.01 s`）提交屏障，MPC 旧 reference/epoch 拒绝门不放宽；
- dead code 只标记 `[Dead Code Suggestion]`，未经用户授权不删除。

### 5.3 修改后

1. 运行最窄 Release 构建（`./build.sh --packages-select <targets>`）；
2. 运行 `python3 scripts/validate_navigation_config.py`、`python3 -m py_compile`、`ros2 launch ... --show-args` 与各仓 `git diff --check`；
3. 在隔离 `ROS_DOMAIN_ID` 下运行与改动直接相关的 MuJoCo 闭环（默认无窗口 `USE_RVIZ=false USE_MUJOCO_VIEWER=false`）；
4. 最后一次影响地图、定位、规划、安全或控制行为的源码修改后重跑对应闭环，不沿用旧二进制结果；
5. 按实际运行证据更新主报告与 `docs/nav_acceptance/20261116_2027_final_test_plan.md`。

## 6. 验收门禁摘要

详细坐标、命令与逐项状态以 [2027 导航验证方案](docs/nav_acceptance/20261116_2027_final_test_plan.md) 为准，核心硬门如下：

- **到达精度**：中间点独立真值 $\le 0.15\ \mathrm{m}$，终点与重载首目标 $\le 0.08\ \mathrm{m}$；
- **参考与跟踪安全**：实际执行参考离散矩形足迹冲突 `0`；`q1` 必过；`q2` 持续 $\ge 3$ tick 且跨 $\ge 2$ 快照判失败；
- **唯一所有权与零 Nav2**：`/rog_map_adapter/planning_snapshot`、`autonomy_raw`、`selected`、`/motion_control` 发布者均为 `1`，无 `/rc_esdf/*`、无 Nav2 节点与 `/plan`；
- **故障隔离**：`unknown`、`no_path`、`unsafe`、`adapter_lease`（OS 级 `SIGSTOP`/`SIGCONT`）、`point_lio_restart` 每项使用独立新 `ROS_DOMAIN_ID` 与独立 launch，验证急停、三路持续零速与恢复后旧参考不复活；
- **无先验 S3 门**：障碍可见延迟 `p95 < 250 ms`（同时报告最大值与射线清除恢复）、静态持久化与动态不保存、保存地图漏检/误检率、重载首目标 $\le 0.08\ \mathrm{m}$；
- **不可替代项**：物理接触在无独立评估器前记为 `unverified`；无窗口运行记为“未带 RViz/MuJoCo 窗口”；`5 m/s` 未触发时单列“未触发”；实车硬件未联调记为“未验证”。

## 7. RViz 与 MuJoCo 窗口约定

- 默认无窗口运行（`USE_RVIZ=false USE_MUJOCO_VIEWER=false`），由代理核验日志、话题与录制器，并在报告中注明“未带 RViz/MuJoCo 窗口”。
- 需要现场观察时（桌面未锁屏且 `DISPLAY` 可用），显式启动 `ros2 launch ats_mujoco_sim rmuc_2027_mujoco.launch.py localization_source:=lio use_identified_odometry:=true use_viewer:=true show_viewer:=true use_rviz:=true`（无先验追加 `slam:=true`）。`mujoco_navigation.rviz` 已含车模、定位/真值箭头、`/goal_pose` 箭头、当前帧点云与局部规划窗口组。
- `ROS_DOMAIN_ID` 与 DDS 配置由使用者按本机网络设置，`.md` 文档不固定 domain 编号或本机 DDS 配置文件；启动前公布实际命令与预计时长，核验同域无残留进程，只清理本轮自建进程。

## 8. 提交与推送

按模块拆分提交并使用详细中文（推荐标签：`[接口]`、`[建图]`、`[规划]`、`[控制]`、`[定位]`、`[适配]`、`[安全]`、`[仿真]`、`[文档]`、`[规范]`）：

1. 提交前用 `git diff --cached --stat` 和 `git diff --cached --check` 检查 staged 内容；
2. 确认未包含用户保留文件、`log/`、缓存或构建产物；
3. 提交正文说明“为什么改、关键契约、验证结果、未覆盖范围”；
4. 作者与提交者只保留仓库本地 `git config user.name/user.email` 对应的用户本人，提交信息中不添加 `Co-authored-by` 等任何附加作者或代理署名；
5. 确认分支为 `develop`，分别推送改动仓到 `origin/develop`（不 force push、不制造空提交），推送后核验 `HEAD == origin/develop`。

## 9. 输出标准

- 用户可见输出使用中文；命令、路径、topic、frame 与代码标识使用反引号；
- 数学公式使用规范 LaTeX：行内 `$...$`，块级 `$$...$$`；
- 明确区分 `已验证`、`已实现未运行`、`未通过`、`未验证`，对未验证假设标注 `[Confidence: High/Medium/Low]` 与证据边界。
