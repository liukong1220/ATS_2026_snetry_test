# 2027 导航验证方案：基地到基地、隧道与对称点速度

更新日期：2026-12-04。本文件是 RMUC 2027 仿真导航验收的唯一任务坐标、执行入口与当前状态账本。

- 默认仿真入口为有图模式：`rmuc_2027_mujoco.launch.py` 默认 `slam:=false`，加载 `src/ats_sentry_bringup/map/rmuc_2027.yaml` 与 `pcd/rmuc_2027.pcd`；唯一 MPC 求解器为 `OSQP v1.0.0 SQP-RTI`（`solver_mode:=qp`）。
- 无先验建图测试显式传 `slam:=true`（`scripts/s3_mujoco_acceptance.py` 加 `--mapless`），PGM 和 PCD 输入置空，两种模式分开记录。
- 当前默认无窗口运行（`USE_RVIZ=false USE_MUJOCO_VIEWER=false`）；未带窗口时画面项记为未验证。自 Wave 6A 起已落地独立 MuJoCo `mujoco_geom_normal_v1` geom-pair 物理接触评估器，按轮地/桥面合法接触与车体/轮侧/顶板/障碍非法碰撞精确判定 `physical_contact_acceptance`。
- 后续优化路线与新会话提示词见 [主报告第 5 节](../调研/无先验地图钻洞高速导航优化调研报告.md#51-执行顺序与当前停点) 与 [提示词选择](../调研/无先验地图钻洞高速导航优化调研报告.md#97-提示词选择新会话可直接复制)。

---

## 1. 固定场景与坐标

| 项 | 现行约定 | 说明 |
| --- | --- | --- |
| 场景与定位 | `rmuc_2027`，`localization_source:=lio`，`use_identified_odometry:=true` | 不用真值定位替代 Point-LIO |
| 实际模型范围 | $x \in [0, 28]$、$y \in [0, 16]\ \mathrm{m}$，场地中心 `map (14, 8)` | 与 560×320、0.05 m PGM 同框（不套用 28×15 m 概念尺寸） |
| 基地起点（B1/T1–T3） | `(3.37, 9.03, 0.465, 0)` | [s3_mapping_routes.yaml](../../src/sim/ats_mujoco_sim/config/s3_mapping_routes.yaml) 显式起点 |
| 对面基地目标（B1） | `map (24.63, 6.97, yaw=0)` | 中心对称点，XY 位移 `(21.26, -2.06) m`，直线距离 `21.36 m` |
| S3 `odom` 全局层覆盖 | `40 × 30 m`（统一 `0.05 m`，`800 × 600`），2027 偏置原点 `(-8, -15)`（launch 默认 `auto` 自动对齐） | `odom` 覆盖 $x \in [-8, 32]$、$y \in [-15, 15]\ \mathrm{m}$，包含整场与远目标 |
| V1 对称点速度起点/目标 | `(13.40, 2.00, 0.550, 0)` -> `map (14.60, 14.00, yaw=0)` | 直线距离 `12.060 m`，静止到静止 `2 m/s²` 理想峰值约 `4.911 m/s` |

中心对称目标公式（场地原点 $(x_0, y_0)$、尺寸 $(W, H)$、起点 $S=(x_s, y_s)$）：

$$
C = \left(x_0 + \frac{W}{2},\; y_0 + \frac{H}{2}\right), \qquad G = 2C - S, \qquad D = \lVert G - S \rVert_2.
$$

---

## 2. 验收任务矩阵

| ID | 任务 | 正式入口（`scripts/s3_mujoco_acceptance.py`） | 必报指标 |
| --- | --- | --- | --- |
| **B1** | 基地到基地 | `--profile rmuc_2027_tunnels --route base_to_base --case route`（无先验加 `--mapless`） | 单 action 终点真值（$\le 0.08\ \mathrm{m}$）、实走里程、q1/q2、MINCO/OSQP 墙钟、`0` QP 告警 |
| **B2** | 动态障碍绕行接回 | `--profile rmuc_2027_tunnels --route base_to_base --case b2_detour`（无先验加 `--mapless`） | 在线实体箱投放、触发 `local_rejoin` 绕行、终点真值与 `0` 碰撞；独立全堵目标验证有界失败与三路零速 |
| **T1** | 真实 `tunnel_B` 往返 | `--profile rmuc_2027_tunnels --route tunnel_b_roundtrip --case route --waypoint-control-tolerance-m 0.08` | 全部 13 点到达、`tunnel_ramp_bridge`（正 1）与 `tunnel_B`（正/反各 1）侧偏/航向误差、末点 $\le 0.08\ \mathrm{m}$、q1/q2 |
| **T2** | 南坡/南侧通道往返 | `--profile rmuc_2027_tunnels --route ramp_south --case route --waypoint-control-tolerance-m 0.08` | 全部 13 点、`tunnel_south_plate` 正/反各 1、坡道支撑与顶板净空、独立物理接触归因 |
| **T3** | 六隧道完整路线 | `--profile rmuc_2027_tunnels --route six_tunnels --case route --waypoint-control-tolerance-m 0.08` | 全部 42 点与 6 声明通道正反向计数；运行前声明重复次数 $N$ |
| **V1** | 对称点导航速度 | `--profile rmuc_2027_tunnels --route symmetry_speed --case route` | 经 `/ats_navigate_to_pose` 到达，记录参考/MPC/仲裁/底盘/真值速度曲线与终点 $\le 0.08\ \mathrm{m}$ |
| **F** | 独立安全故障矩阵 | `--case {unknown,no_path,unsafe,adapter_lease,point_lio_restart}`（一项一独立 domain、一新 launch） | 故障触发急停、三路持续零速、恢复后 epoch/seq 递增且旧 `ExecutionCommand` 拒绝不复活 |
| **S3** | 无先验建图与保存/重载 | `--profile rmuc_2027 --mapless --case route --post-route-case obstacle_and_dynamic` 及 `--reload <prefix>` | 建图到达精度、障碍可见延迟（`p95 < 250 ms`）与射线清除、保存漏检/误检、动态不保存、重载 `TRACKING` 与首目标 $\le 0.08\ \mathrm{m}$ |

> T1 第 7 点为前置 `ramp_bridge`，不计作 `tunnel_B` 通过（真实 B 位于第 10–13 点）；禁止用 `--max-goals` 片段替代完整 T1/T2/T3 通过。

---

## 3. 速度与安全门口径

- 暂定平移上限 `5.0 m/s`、加速度 `2.0 m/s²`、yaw 上限 `3.0 rad/s`、角加速度 `2.0 rad/s²`；`5 m/s` 为允许上限，未在当前几何下触发高速段时如实标注“未触发”，严禁直接给 `/motion_control` 发速度替代导航 action。
- 终点独立真值门：中间点 $\le 0.15\ \mathrm{m}$，终点与重载首目标 $\le 0.08\ \mathrm{m}$；当前规划/控制终端容差收紧为 `0.05 m` 以留足裕量。
- 跟踪门：`q1`（参考发布无冲突）必过；`q2`（实际足迹进入后续占据格）持续 $\ge 3$ tick 且跨 $\ge 2$ 快照判失败；`q3` 仅诊断。所有批次断言单一发布者所有权与零 Nav2（无 `bt_navigator`/`planner_server`/`controller_server`/`/plan`）。

---

## 4. 正式执行模板

运行前完成 `./build.sh`（Release）与 `python3 scripts/validate_navigation_config.py`，按本机网络加载 ROS/DDS 环境并导出未占用的 `ROS_DOMAIN_ID`（运行前用 `pgrep` 确认无残留进程）：

```bash
source /opt/ros/humble/setup.bash && source install/setup.bash
export ROS_DOMAIN_ID="${ATS_DOMAIN:?选择未占用的隔离 domain}"
export USE_RVIZ=false USE_MUJOCO_VIEWER=false

# 1) Stage A 有图核心路线（T1/T2/T3/B1/V1）
python3 scripts/s3_mujoco_acceptance.py \
  --profile rmuc_2027_tunnels --route tunnel_b_roundtrip \
  --case route --waypoint-control-tolerance-m 0.08 --registration-details \
  --output "${ATS_OUT:?独立输出目录}"

# 2) Stage A 动态绕行与 5 项独立故障（每项换新 domain 与新输出目录）
python3 scripts/s3_mujoco_acceptance.py \
  --profile rmuc_2027_tunnels --route base_to_base \
  --case b2_detour --output "${ATS_OUT:?独立输出目录}"
# --case 可换为：unknown / no_path / unsafe / adapter_lease / point_lio_restart

# 3) Stage B 无先验建图（空 PGM/PCD）与保存/重载
python3 scripts/s3_mujoco_acceptance.py \
  --profile rmuc_2027 --mapless --case route \
  --post-route-case obstacle_and_dynamic --output "${ATS_OUT:?独立输出目录}"
python3 scripts/s3_mujoco_acceptance.py \
  --profile rmuc_2027 --reload "${SAVED_PREFIX:?保存地图前缀}" \
  --output "${ATS_OUT:?独立输出目录}"
```

需要现场观察时（桌面未锁屏且有可用 `DISPLAY`），将 `USE_RVIZ=true USE_MUJOCO_VIEWER=true` 或直接运行 `ros2 launch ats_mujoco_sim rmuc_2027_mujoco.launch.py localization_source:=lio use_identified_odometry:=true use_viewer:=true show_viewer:=true use_rviz:=true`（无先验追加 `slam:=true`）。

---

## 5. 当前验收状态（Waves 6A / 6B-2 无窗口实测）

下方 5.1 节保留 2026-11-24 Wave 6A（`0.1 m` 阶段）Stage A 11/11 全过基线；**最新主干实测结果以 5.2 节 2026-11-28 Wave 6B-2 统一 `0.05 m` 终态二进制为准**。所有批次均在独立隔离 `ROS_DOMAIN_ID` 下无窗口运行（`USE_RVIZ=false USE_MUJOCO_VIEWER=false`；因本机桌面锁屏，开窗 RViz/MuJoCo 画面项与实车硬件均记为未验证），全部通过批次均满足单一发布者所有权、零 Nav2 断言与 `footprint_gate_collisions = 0`。

### 5.1 历史基线：Wave 6A（2026-11-24，`0.1 m`）Stage A 有图模式 — 11/11 全过

| 批次 | 入口与路线 | 结果 | 关键实测指标与边界 |
| --- | --- | --- | --- |
| **T1** (`stageA_T1_d151`) | `rmuc_2027_tunnels / tunnel_b_roundtrip` | **通过** | `13/13` 到达，里程 `20.85 m`，末点真值误差 `0.0423 m`，足迹冲突 `0`，`13/13` q1/q2 全过；`tunnel_ramp_bridge`（正 1、侧偏 `0.0103 m`、`yaw_err=0.0345 rad`）与 `tunnel_B`（正/反各 1、侧偏 `0.0296 m`、`yaw_err=0.0252 rad`）全过；`physical_contact_acceptance=passed`（`illegal=0`）；`qp_backend p50/p95=0.311/0.998 ms`，MINCO `p50/p95=0.39/0.99 ms`，`retarget=0`（注：1 拍调度抖动 `time_limit` 确定性零速后恢复，`0` 硬约束拒绝） |
| **T2** (`stageA_T2_d152`) | `rmuc_2027_tunnels / ramp_south` | **通过** | `13/13` 到达，里程 `21.02 m`，末点真值误差 `0.0262 m`，足迹冲突 `0`，`13/13` q1/q2 全过；`tunnel_ramp_bridge`（正 1、侧偏 `0.0108 m`、`yaw_err=0.0283 rad`）与 `tunnel_south_plate`（正/反各 1、侧偏 `0.0327 m`、`yaw_err=0.0041 rad`）全过；`physical_contact_acceptance=passed`（`illegal=0`，原 `46940` 接触归因为 `legal_wheel_drivable_deck=23425` 与 `legal_wheel_ground=420145`）；`0` QP 告警，`qp_backend p50/p95=0.321/0.965 ms`，MINCO `p50/p95=0.42/0.86 ms`，`retarget=0` |
| **T3** (`stageA_T3_d150`) | `rmuc_2027_tunnels / six_tunnels` | **通过**（`42/42`） | `42/42` 到达，里程 `74.04 m`，末点真值误差 `0.0025 m`（`post_stop=0.0053 m`），足迹冲突 `0`，`42/42` q1/q2 全过；**6/6 隧道全过**（`tunnel_ramp_bridge` 侧偏 `0.0162 m`、`tunnel_B` `0.0336 m`、`tunnel_south_plate` `0.0363 m`、`tunnel_south_plate_mirror` `0.0624 m`、`tunnel_B_mirror` `0.0295 m`、`tunnel_ramp_bridge_mirror` `0.0180 m`，全部接触增量 `0`）；`physical_contact_acceptance=passed`（`illegal=0`）；`0` QP 告警，`qp_backend p50/p95=0.285/0.801 ms`，MINCO `p50/p95/max=0.32/6.48/8.58 ms`，全程仅 `3` 次 retarget |
| **B1** (`stageA_B1_d153`) | `rmuc_2027_tunnels / base_to_base` | **通过** | 单 action `1/1` 到达，里程 `27.21 m`，末点真值误差 `0.0225 m`，足迹冲突 `0`，q1/q2 通过；峰值指令/真值速度 **`3.423 / 3.404 m/s`**（较 Wave 5 `1.389 m/s` 提升 `+145%`；`5 m/s` 上限未触发），峰值自旋 `1.556 / 1.515 rad/s`；`physical_contact_acceptance=passed`（`illegal=0`，消除原 `267` 未归因接触）；`0` QP 告警，`qp_backend p50/p95=0.336/0.709 ms`；**长段 MINCO `p50/p95/max=5.72/6.48/7.84 ms`**（原 `34.01/184.43 ms`，远低于 `< 20 ms` 预算），`retarget=0` |
| **V1** (`stageA_V1_d154`) | `rmuc_2027_tunnels / symmetry_speed` | **通过** | 单 action `1/1` 到达，里程 `15.91 m`，末点真值误差 `0.0294 m`，足迹冲突 `0`，q1/q2 通过；峰值指令/真值速度 **`3.164 / 3.053 m/s`**（较 Wave 5 `2.223 m/s` 提升 `+37%`；`5 m/s` 高速段未触发）；`physical_contact_acceptance=passed`（`illegal=0`）；`0` QP 告警，`qp_backend p50/p95=0.427/1.613 ms`，MINCO `p50/p95/max=5.06/5.06/6.89 ms` |
| **B2** (`stageA_B2_d156`) | `rmuc_2027_tunnels --prior rmuc_2027 --case b2_detour` | **通过** | 在线投放实体箱触发 `local_rejoin` 绕行到达，真值误差 `0.0058 m`，`physical_contact_acceptance=passed`（`illegal=0`），`qp_backend p50/p95=0.297/0.577 ms` |
| **F（5 项）** (`d157`/`d158`/`d169`/`d160`/`d161`) | `unknown` / `no_path` / `unsafe` / `adapter_lease` / `point_lio_restart` | **5/5 通过** | `unknown`（`stop=3.25 s`）、`no_path`（`2.13 s`）、`unsafe`（目标阻断，`3.57 s`）、OS `SIGSTOP`/`SIGCONT` `adapter_lease`（`stop=4.67 s`、`recovery=2.38 s`、`pub_seq 871->876`、旧授权拒绝）与 `point_lio_restart`（`death_to_stop=2.06 s`、`recovery=6.73 s`、`epoch 1->2`、旧授权拒绝）全过，且 5 项均 `physical_contact_acceptance=passed`（`illegal=0`） |
| **S3 连续修正回归** (`d175`/`d176`/`d177`) | `small_10x10 --case correction_0.05 / 0.15 / 0.30` | **3/3 通过** | `0.05 m`（`epoch 1->1`、`err=0.0137 m`）、`0.15 m`（`epoch 1->1`、`err=0.0020 m`）与 `0.30 m`（`epoch 2->3`、`err=0.0011 m`）均在 `10 s` 内 `< 0.002 m` 收敛并保持 `S3 endpoint retarget` 与 `odom` 连续性契约（注：`small_10x10` 合成地板名 `s3_floor` 未纳入 `rmuc_2027` 地面白名单，物理接触门以 2027 全套 11/11 实测为准） |

### 5.2 Wave 6B-2（统一 `0.05 m` + 启动 YAML 参数化 + 双阶段收口）终态二进制无窗口实测（2026-11-28）

2026-11-28 Wave 6B-2 在统一 `0.05 m` 分辨率与全部第一方非驱动源码 `<= 1000` 行（最高 `999` 行，0 超长）基础上，完成事件驱动局部 2D ESDF 投影（消除 Stage A 5 cm `~180 ms` 全静态图重算瓶颈，压降至 `p95=20.55 ms`）、`ground_column` / `terrain_analysis_ext` 路缘与颠簸带判据修复、12 份启动文件自动建图与定位默认值 YAML 参数化（`launch_defaults.yaml` / `mujoco_launch_defaults.yaml`）、MPC 剩余平移终段限速与三轴 `kBrake`、MuJoCo 舵角有限界控制。以下均为同一冻结终态二进制在独立隔离域下无窗口（`USE_RVIZ=false USE_MUJOCO_VIEWER=false`）实测结果（每轮前后均校验零残留进程）：

| 批次 | 入口与用例 | 结果 | 关键实测指标与边界 |
| --- | --- | --- | --- |
| **Stage A B2** (`vfinal_stageA_b2_d171`) | `rmuc_2027_tunnels --prior rmuc_2027 --route base_to_base --case b2_detour` | **通过** | 动态绕行到达，真值误差 **`0.0037 m`**，最小箱距 `0.753 m`，绕行墙钟 `14.55 s`，`A=True`，**`physical_contact_acceptance=passed`（`illegal=0`）**（较 6B-1 `contact=528` 彻底归零） |
| **Stage A B1** (`vfinal_stageA_b1_d172`) | `rmuc_2027_tunnels --prior rmuc_2027 --route base_to_base --case route` | **通过** | `1/1` 到达，里程 `27.00 m`，末点真值误差 `0.0249 m`（停后 `0.0309 m`），真值峰值速度 **`3.561 m/s`**，`footprint_gate_collisions=0`，`nav_tracking=1/1`，`contact=0`（`passed`），`hd/qp=0/0` |
| **Stage A V1** (`vfinal_stageA_v1_d173`) | `rmuc_2027_tunnels --prior rmuc_2027 --route symmetry_speed --case route` | **通过** | `1/1` 到达，里程 `15.42 m`，末点真值误差 `0.0151 m`（停后 `0.0474 m`），真值峰值速度 **`3.148 m/s`**，`footprint_gate_collisions=0`，`nav_tracking=1/1`，`contact=0`（`passed`），`hd/qp=0/0` |
| **Stage A T1** (`vfinal_stageA_t1_d174`) | `rmuc_2027_tunnels --prior rmuc_2027 --route tunnel_b_roundtrip --waypoint-control-tolerance-m 0.08` | **通过** | `13/13` 到达，里程 `20.79 m`，末点真值误差 `0.0118 m`（停后 `0.0115 m`），`tunnel_ramp_bridge`/`tunnel_B` 接触增量均为 `0`，`13/13` `nav_tracking`，`contact=0`（`passed`），`hd/qp=0/0` |
| **Stage A T2** (`vfinal_stageA_t2_d175`) | `rmuc_2027_tunnels --prior rmuc_2027 --route ramp_south --waypoint-control-tolerance-m 0.08` | **路点与 q1/q2 通过；物理接触未过** | `13/13` 到达（`21.11 m`，`0.0105 m`，`13/13` `nav_tracking`，`footprint_gate=0`），`tunnel_ramp_bridge=0`；仅 `tunnel_south_plate` 在 `y=1.0787..1.0792` 触发 `10` tick 零侵入底板接缝余量触碰（`audited_roof_8737`，`d=+0.52..+0.85 mm`，`nz=0.506..0.717`，`penetration=0.0`） |
| **Stage A T3** (`vfinal_stageA_t3_d184`) | `rmuc_2027_tunnels --prior rmuc_2027 --route six_tunnels --waypoint-control-tolerance-m 0.08` | **42/42 路点与 q1/q2 通过；物理接触未过** | `42/42` 到达（`73.78 m`，`0.0057 m`，`42/42` `nav_tracking`，`footprint_gate=0`，MINCO `p95=5.90 ms`）；`ramp_bridge`/`south_plate`/`B_mirror`/`ramp_bridge_mirror` 4 洞为 `0`；`tunnel_B` `28` tick（`y=1.988`，`d=-3.1 mm`）与 `south_plate_mirror` `19` tick（注：22 点收紧参数改动前同轮 `stageA_t3_d161` 曾 `42/42` `contact=0` 全过，归入 Wave 6B-3 统一收敛） |
| **Stage A 故障 `unknown` / `adapter_lease`** (`d179` / `d182`) | `rmuc_2027_tunnels --prior rmuc_2027 --route base_to_base --case {unknown,adapter_lease}` | **2/2 通过** | `unknown`（`stop_wall_s=3.124 s`，`contact=0`）与 `adapter_lease`（`stop=5.369 s`，`recovery=0.259 s`，`old_execution_rejected=True`，`contact=0`）均满足急停与三路零速 |
| **Stage A 故障 `no_path` / `unsafe` / `point_lio_restart`** (`d180` / `d181` / `d183`) | `rmuc_2027_tunnels --prior rmuc_2027 --route base_to_base --case {no_path,unsafe,point_lio_restart}` | **未通过（根因已定位，归入 6B-3）** | `no_path`：搜索已耗尽 `95771` 节点并停车零接触，但 5 cm 全图搜索（`~110 ms`）慢于 `~100 ms` 快照发布导致上报 `FAILURE_SNAPSHOT_CHANGED (11)` 而非 `FAILURE_NO_PATH (6)`；`unsafe`：`+0.28 s` 已急停，但快速投影在 `+0.58 s`（早于 `0.40 s` 持续零速窗结束）即完成开阔地绕行重规划并擦箱；`point_lio_restart`：击杀后急停零接触通过，但重启的 `pointlio_mapping` 在 `sim_s=4.63 s` 仅打印参数后 30 s 无里程计输出（`epoch` 未递增） |
| **Stage B `B1_mapless`** (`vfinal_stageB_b1_mapless_d176`) | `rmuc_2027_tunnels --route base_to_base --mapless --case route` | **通过** | 单 action `1/1` 到达，里程 `36.85 m`，末点真值误差 **`0.0128 m`**（停后 `0.0432 m`），峰值 `2.416 m/s`，`footprint_gate=0`，`nav_tracking=1/1`，**`contact=0`（`passed`）**，`hd/qp=0/0` |
| **Stage B 障碍延迟与动态保存** (`vfinal_stageB_obs_dyn_d177`) | `rmuc_2027 --mapless --max-goals 3 --post-route-case obstacle_and_dynamic` | **通过** | `3/3` 到达（`7.72 m`，末点 `0.0079 m`，`3/3` `nav_tracking`，`contact=0`），障碍可见延迟 **`p50=186.9 / p95=196.3 (< 250 ms) / max=197.2 ms`**，**`dynamic_save passed=True`**（移除前 `166 pts / 61 cells` -> 移除后 `0 pts / 0 cells`） |
| **Stage B 重载首目标** (`vfinal_stageB_reload_d178`) | `rmuc_2027 --reload d177/map --max-goals 1` | **通过** | 重载后 `1/1` 到达，里程 `4.20 m`，末点真值误差 **`0.0196 m`**（停后 `0.0079 m`），`nav_tracking=1/1`，`contact=0`（`passed`） |
| **Stage B 建图 `no_path`** (`final_nopath_mapless_d170`) | `small_10x10 --mapless --case no_path` | **通过（耗时待压回）** | `passed=True`、`A=True`、有界失败与三路零速通过；但 `stop_wall_s=8.404 s`（受 `isLocalDirectNoPathSealed` 放宽 `lat<=3.50 m` 影响，较改动前 `1.034 s` 变慢，归入 6B-3 压回） |
| **Stage B 22 点建图巡航 + 重载** (`final_mapping_22pt_d168` / `d169`) | 22 点无先验建图（Phase 1 17 点 + 保存 + Phase 2 5 点）及 `--reload` | **Phase 1、质量与重载通过；Phase 2 未全过** | Phase 1 `17/17` 到达（`210.1 s` sim / `262.9 s` wall `< 420 s`，前 18 点 `contact=0`），保存成功（`6067` 栅格占据格 / `30428` 持久体素），`s3_map_quality`（`tp=4532`、`fp=1535`、位置误差均值/p95=`0.0412/0.0814 m`），`reload` `d169` 通过（`0.0143 m`，`contact=0`，`1/1` `nav_tracking`）；总计 `21/22`（Phase 2 WP 19 因 `tunnel_south_plate_mirror` 内参考失效引发 `known_only=0/1` 振荡超时 `121 s` 且 `6` tick 轮侧触碰；WP 20 在 `y=14.948` 出现 `10` tick 零侵入接缝触碰） |

### 5.3 Wave 6B-3 阶段收尾实测（2026-12-02）

2026-12-02 Wave 6B-3 阶段收尾在保留 RMUC 2027 规则 4.1 围栏挡边与共面顶板资产前提下，合入 Point-LIO `6000/2400` 估计/建图分流、`ats_rog_map` 上沿擦边与跨圈陈旧地面 bin 刷新、`terrain_analysis_ext` 侧壁防污染、`minco_planner` 过期热替换保护与 mapless `no_path` 提速、`ats_goal_manager` 远端障碍冲突替换失败安全制动、`ats_swerve_mpc` `kBrake` 原地回正与旋转搬运锚点优先，并彻底移除未提交阶段误加的自旋向心限速（不新增任何额外限速，保持当前默认速度配置）。以下为最终推送二进制在独立隔离域下的无窗口（`USE_RVIZ=false USE_MUJOCO_VIEWER=false`）实测结果（每轮前后均核验零残留进程）：

| 批次 | 入口与用例 | 结果 | 关键实测指标与边界 |
| --- | --- | --- | --- |
| **Stage A B1** (`stageA_b1_d175`) | `rmuc_2027_tunnels --prior rmuc_2027 --route base_to_base --case route` | **通过** | `1/1` 到达，里程 `26.79 m`，末点真值误差 **`0.0196 m`**（停后 `0.0284 m`），真值峰值速度 **`3.607 m/s`**，`footprint_gate=0`，`nav_tracking=1/1`，**`contact=0`（`passed`）**，`qp_diag/fail=0`；日志暴露 `【控制饱和】=12`、`max_abs_lateral_error=0.193 m`（归因于 MPC 自旋 ZOH 偏置与轮加速度/可行域约束，转入 6B-4） |
| **Stage B 建图 `no_path`** (`mapless_nopath_d176`) | `small_10x10 --mapless --case no_path` | **通过** | `passed=True`、`A=True`，**`stop_wall_s=2.242 s`**（较 6B-2 的 `8.404 s` 显著压回；注：`small_10x10` 合成地板名 `s3_floor` 未纳入 `rmuc_2027` 地面白名单） |
| **Stage B 障碍延迟与动态保存** (`stageB_obs_dyn_d177`) | `rmuc_2027 --mapless --max-goals 3 --post-route-case obstacle_and_dynamic` | **路由与延迟通过；`dynamic_save` 未过** | 路由 `3/3`（`7.55 m`、`0.0126 m`、`3/3` `nav_tracking`、`contact=0`），障碍可见延迟 **`p50=194.5 / p95=224.5 (< 250 ms) / max=324.0 ms`** 通过；`dynamic_save` 报 `cloud_obstacle_points=0`、`pgm_obstacle_cells=1` 单格残留（转入 6B-4） |
| **中间态参考（非终态二进制）** (`v12_mapping_22pt_d171`) | 22 点无先验建图巡航（移除自旋限速前） | **参考：`22/22` 到达，Phase 2 接触与隧道重封未过** | 首次 `22/22` 全部到达（`err=0.002–0.022 m`，Phase 1 `17/17`、`201.98 s`、`contact=0`），但 Phase 2 `WP20/WP21` 出现 `57` tick 轮侧触碰（`chassis=0`）且 `North_tunnel`/`South_tunnel` 二次经过被跨圈 Z 漂移标记占据条带（`0.050/0.112 m`）；未在终态二进制复验 |

### 5.4 Wave 6B-4 阶段一收尾实测（2026-12-03）

2026-12-03 完成单主干双车型支持（`chassis_type:=swerve|omni_x`，默认 `swerve` 零退化，新增 `chassis_omni_x.yaml`/`chassis_swerve.yaml` 轻量化覆写与 `rmuc_2027_omni.xml` 16 滚子错位胶囊 + 10 mm 独立悬挂模型）、按电机额定转速向下取整标定默认速度上限（`swerve`: `3.0 m/s` + 舵角 `13.0 rad/s` + 导电滑环连续旋转；`omni_x`: `4.0 m/s`）、MPC 旋转系 ZOH 步长/中点偏航相位修复与轮加速度解耦（`max_wheel_acceleration=16.0`，移除 `isPersistentlyViable()`）、`localization_fusion` 冷启动亚阈值校准与机器人位姿死区、`ats_rog_map` `dynamic_save` 前后去孤点与 `ground_column` 跨圈 Z 漂移/顶棚残影清理、`minco_planner` `narrow_start_hold` 与 `omni_x` 无先验 `robot_unknown_clear_margin=0.18`。本阶段应用户要求先收尾提交，由新对话继续纠正与补齐全链路小陀螺后做终态全量验收：

| 批次 | 入口与用例 | 结果 | 关键实测指标与边界 |
| --- | --- | --- | --- |
| **Stage A B1 (`omni_x`)** (`omni_stageA_b1_d185`) | `rmuc_2027_tunnels --prior rmuc_2027 --route base_to_base --case route --chassis-type omni_x` | **通过（`minco_planner` 末次 `narrow_start_hold` 微调前）** | `1/1` 到达，里程 `27.04 m`，`sim_s=28.125 s`，末点真值误差 **`0.0106 m`**，峰值 **`3.404 m/s`**，`max_abs_lateral_error=0.0565 m`，`q1=yes`/`q2=no`，**`contact=0`（`passed`）**，`qp_diag=0`，`sat_warn=0`；日志暴露隧道内重规划跳过后段 `applySpinYaw` 致出洞后 10 m 零自旋 |
| **Stage A B1 (`swerve`)** (`swerve_stageA_b1_d187`) | `rmuc_2027_tunnels --prior rmuc_2027 --route base_to_base --case route --chassis-type swerve` | **通过（`minco_planner` 末次 `narrow_start_hold` 微调前）** | `1/1` 到达，里程 `27.04 m`，`sim_s=36.39 s`，末点真值误差 **`0.0061 m`**（停后 `0.0144 m`），峰值 `2.676 m/s`，`max_abs_lateral_error=0.1615 m`（较 6B-3 `0.193 m` 下降），`q1=yes`/`q2=no`，**`contact=0`（`passed`）**，`qp_diag=0`，`sat_warn=7` |
| **Stage B mapless 起步验证 (`omni_x`)** (`omni_stageB_obs_dyn_d191`) | `rmuc_2027 --mapless --max-goals 3 --post-route-case obstacle_and_dynamic --chassis-type omni_x` | **首目标通过；Goal 2 进行中 300 s 超时中止（未完成全用例）** | 终态二进制验证 `robot_unknown_clear_margin=0.18` 修复右侧 45° 雷达 mapless 起步：Goal 1 到达 **`0.0377 m`**（`sim_s=15.60 s`），Goal 2 正常推进至 `sim_s=25.1 s` 时触达 300 s 壳超时；`obstacle_latency` 与 `dynamic_save` 待下一轮放宽超时完整复验 |

### 5.5 Wave 6B-4 阶段二收尾实测与配置收口（2026-12-04）

2026-12-04 完成全链路小陀螺闭环（`MODE_IDLE_SPIN=2` 空旷原地自旋、线速度优先旋转平移、修复 `minco_planner_recovery_commit.cpp` 隧道内重规划出洞恢复自旋、过隧道对齐停转；窄区/隧道/急停/故障严格零速）、MCU `±8.0 rad/s` 小陀螺包络（`max_wz=8.0`、`max_awz=6.0`、`spin_rate=6.0`、`idle_spin_rate=7.0(swerve)/8.0(omni_x)`、`max_wheel_acceleration=26.0`）、裁判系统功率限制运行时热更新回调（`minco_planner`/`ats_goal_manager`/`ats_swerve_mpc`/`ats_cmd_vel_arbiter`/`sentry_chassis_vel_transform`）、全套 SI 单位与 ROS 坐标系注释、MuJoCo 胶囊 LiDAR 解析加速（79×）与坡道主动制动保持，以及单开关零覆盖配置重构（`node_params.yaml` 顶部 `chassis_profile.chassis_type` 为唯一默认开关，`chassis_swerve.yaml`/`chassis_omni_x.yaml` 严格键对称分离，全部 launch 默认 `""` 经 `OpaqueFunction` 读取 YAML 且仅在 CLI 非空时覆写）。本阶段按用户指令收尾提交，以下区分“YAML/launch 重构前实况 MuJoCo 闭环”与“YAML/launch 重构后静态/离线验证”：

| 批次 | 入口与用例 | 结果 | 关键实测指标与边界 |
| --- | --- | --- | --- |
| **Stage A B1 (`omni_x`)** (`omni_stageA_b1_d181`) | `rmuc_2027_tunnels --prior rmuc_2027 --route base_to_base --case route --chassis-type omni_x` | **通过（YAML 重构前）** | `1/1` 到达，末点真值 **`0.0088 m`**（停后 `0.0036 m`），`v_max=3.311 m/s`，出洞后 `|wz|_max=5.490 rad/s`，无缝切入 `MODE_IDLE_SPIN`（`|wz|_med=8.017 rad/s`），**`contact=0`** |
| **Stage A B2 (`omni_x`)** (`omni_stageA_b2_d179`) | `rmuc_2027_tunnels --prior rmuc_2027 --route base_to_base --case b2_detour --chassis-type omni_x` | **通过（YAML 重构前）** | 在线实体箱绕行到达，末点真值 **`0.0243 m`**，**`contact=0`** |
| **Stage A V1 (`omni_x`)** (`omni_stageA_v1_d180`) | `rmuc_2027_tunnels --prior rmuc_2027 --route symmetry_speed --case route --chassis-type omni_x` | **通过（YAML 重构前）** | 末点真值 **`0.0047 m`**，**`contact=0`** |
| **Stage A T1 (`omni_x`)** (`omni_stageA_t1_d182`) | `rmuc_2027_tunnels --prior rmuc_2027 --route tunnel_b_roundtrip --case route --waypoint-control-tolerance-m 0.08 --chassis-type omni_x` | **通过（YAML 重构前）** | `13/13` 到达，末点真值 **`0.0091 m`**，**`contact=0`** |
| **Stage A T2 (`omni_x`)** (`omni_stageA_t2_d183`) | `rmuc_2027_tunnels --prior rmuc_2027 --route ramp_south --case route --waypoint-control-tolerance-m 0.08 --chassis-type omni_x` | **通过（YAML 重构前）** | `13/13` 到达，末点真值 **`0.0125 m`**，**`contact=0`**（坡道停稳不溜坡） |
| **Stage A T3 (`omni_x`)** (`omni_stageA_t3_d184`) | `rmuc_2027_tunnels --prior rmuc_2027 --route six_tunnels --case route --waypoint-control-tolerance-m 0.08 --chassis-type omni_x` | **通过（YAML 重构前）** | `42/42` 到达，末点真值 **`0.0226 m`**，**`contact=0`** |
| **Stage A 独立故障 (`omni_x`)** (`d185`/`d187`/`d188`/`d189`) | `unknown`、`unsafe`、`adapter_lease`、`point_lio_restart`（一项一独立 domain） | **4/4 通过（YAML 重构前）** | 均触发急停三路严格零速（不触发 `MODE_IDLE_SPIN`）且恢复后旧参考不复活；Stage A `no_path` 待下一轮补跑 |
| **Stage B `small_10x10` `no_path` (`omni_x`)** (`d190`) | `small_10x10 --mapless --case no_path --chassis-type omni_x` | **通过（YAML 重构前）** | `passed=True`，`stop_wall_s=5.702 s`，三路零速无原地自旋 |
| **Stage A B1 (`swerve`)** (`swerve_stageA_b1_d174`) | `rmuc_2027_tunnels --prior rmuc_2027 --route base_to_base --case route --chassis-type swerve` | **通过（YAML 重构前）** | 末点真值 **`0.0188 m`**，`7.0 rad/s` 原地自旋闭环，**`contact=0`** |
| **Stage B `B1_mapless` (`omni_x`)** (`omni_stageB_b1_mapless_d191`) | `rmuc_2027_tunnels --route base_to_base --mapless --case route --chassis-type omni_x` | **未通过（超时，`sim_s=302.84 s`）** | 卡在 `tunnel_B_mirror`（`truth=[12.11, 13.92]`）；已初步定位 `t≈51 s` 起 `final_traversability_grid` 在 `x≈12.6..13.05, y=13.68..13.93` 出现虚假竖条占据（净空压至 `0.250 m < 0.347 m`），引发反复 `planner_transient_failure` 与 `24 s` 前沿禁忌循环，按用户指令转入下一对话修复 |
| **YAML/launch 单开关重构静态与离线解析校验** | Release 构建 + `validate_navigation_config.py` + `py_compile` + `ros2 launch --show-args` + 离线 `LaunchContext` 测试 | **全部通过（终态代码）** | 验证单改 `node_params.yaml` `chassis_profile.chassis_type` 即可全局切换 `swerve`/`omni_x`、零键泄漏与严格键对称、零 launch 默认值遮蔽用户 YAML 编辑、显式 CLI 覆写生效；全部第一方非驱动 ROS 2 源码 `<= 1000` 行 |
| **终态贴障脱困专项 (`omni_x`)** (`escape_verify_d195`) | `rmuc_2027` 起点 `(2.65, 9.20, 0.465, 0.0)`（`depth=0.052 m` 贴墙）-> `(4.50, 9.20)` | **通过（终态二进制）** | `minco_planner` 放行有界无旋脱困（`prefix_length=0.070 m`、`yaw_sweep=0.000 rad`），`ats_goal_manager` 独立快照复核通过，无 `【小陀螺回退】`/`【QP诊断】`，`5.83 s` 到达且真值误差 **`0.0347 m`** |
| **终态 Stage A `unsafe` (`omni_x`)** (`escape_verify_unsafe_d196`) | `rmuc_2027_tunnels --prior rmuc_2027 --route base_to_base --case unsafe --chassis-type omni_x` | **通过（终态二进制）** | `passed=True`、`A=True`，`stop_wall_s=2.998 s`，验证脱困放行不削弱动态障碍安全门与三路持续零速 |
| **终态 Stage A `B1` (`omni_x`)** (`escape_verify_b1_d197`) | `rmuc_2027_tunnels --prior rmuc_2027 --route base_to_base --case route --chassis-type omni_x` | **通过（终态二进制）** | `1/1` 到达，末点真值 **`0.0098 m`**（停后 `0.0052 m`），`footprint_gate_collisions=0`，**`contact=0`（`passed`）**，`nav_tracking=1/1` |

### 5.6 Wave 6B-4 阶段三终态单一二进制全量复验（2026-12-04）

2026-12-04 完成 `omni_x` `B1_mapless` 隧道虚假竖条占据与高墙擦边误清除根因修复（`terrainAnalysisExt.cpp` 3 遍底面高程传播、`ground_projection_fusion.cpp` `tunnel_free` `0.20 m` 过悬晕、`planning_map_publisher_fuse.cpp` 孤立未知格填补、`odom_layer_integration.cpp` 高于车高已确认墙顶防擦边清除）、全向轮 `±45°` 折坡棱线安全微扰脱困 + `kSlowdown` 单次缩放 + `max_awz` 终端对角制动（`ats_swerve_mpc_control.cpp`）、开阔终目标直切 `MODE_IDLE_SPIN`（`ats_goal_manager_tick.cpp`）、`escape_prefix.hpp` 强制 `index 0` 真实贴障门控与 `ats_goal_manager_helpers.cpp` `gate_collision_count > 0` 脱困复核守卫、`minco_planner_recovery_commit.cpp` 开阔锚点原地预对角倒退脱困与 `yaw_spline_planner.cpp`/`spin_yaw.hpp` 梯形对角提速、`minco_planner_route_mapless.cpp` 全局引导与禁忌收敛，以及 `node_params.yaml` `clearance_speed_min=1.05`（兼顾窄道提速与 `tunnel_C` `2 cm` 顶板零擦碰）。以下全部为同一终态单一 Release 二进制（所有修改第一方 C++ 源码均 `<= 1079` 行，严守放宽后 `<= 1500` 行上限）在独立隔离域下无窗口（`USE_RVIZ=false USE_MUJOCO_VIEWER=false`）实测结果（每轮前后核验零残留进程；`swerve` 回归均不传 `--chassis-type` 验证 YAML 默认单开关）：

| 批次 | 入口与用例 | 结果 | 关键实测指标与边界 |
| --- | --- | --- | --- |
| **Stage A `B1` (`omni_x`)** (`final_v3_omni_stageA_b1_d104`) | `rmuc_2027_tunnels --route base_to_base --case route --chassis-type omni_x` | **通过** | `1/1` 到达，`22.55 s`（`27.04 m`），末点真值 **`0.0136 m`**（停后 `0.0261 m`），`v_max=3.506 m/s`，`wz_max=7.86 rad/s`，`footprint_gate=0`，`nav_tracking=1/1`，**`contact=0`（`passed`）** |
| **Stage A `B2` (`omni_x`)** (`final_v3_omni_stageA_b2_d105`) | `rmuc_2027_tunnels --prior rmuc_2027 --route base_to_base --case b2_detour --chassis-type omni_x` | **通过** | 在线实体箱绕行到达，末点真值 **`0.0236 m`**，`min_center_to_box=0.894 m`，`detour_wall_s=7.01 s`，`A=True` |
| **Stage A `V1` (`omni_x`)** (`final_v3_omni_stageA_v1_d106`) | `rmuc_2027_tunnels --route symmetry_speed --case route --chassis-type omni_x` | **通过** | `1/1` 到达，`15.42 s`（`15.67 m`），末点真值 **`0.0090 m`**（停后 `0.0099 m`），`v_max=3.108 m/s`（`5 m/s` 上限未触发），`footprint_gate=0`，`nav_tracking=1/1`，**`contact=0`（`passed`）** |
| **Stage A `T1` (`omni_x`)** (`final_v3_omni_stageA_t1_d107`) | `rmuc_2027_tunnels --route tunnel_b_roundtrip --waypoint-control-tolerance-m 0.08 --chassis-type omni_x` | **通过** | **`13/13`** 到达（`21.96 m`，`113.5 s`），末点真值 **`0.0114 m`**（停后 `0.0103 m`），`tunnel_ramp_bridge` + `tunnel_B` 正反全过，`13/13 nav_tracking`，**`contact=0`（`passed`）** |
| **Stage A `T2` (`omni_x`)** (`final_v3_omni_stageA_t2_d108`) | `rmuc_2027_tunnels --route ramp_south --waypoint-control-tolerance-m 0.08 --chassis-type omni_x` | **通过** | **`13/13`** 到达（`22.02 m`，`107.8 s`），末点真值 **`0.0197 m`**（停后 `0.0048 m`），`tunnel_south_plate` 侧偏最大 `0.0099 m`，`13/13 nav_tracking`，**`contact=0`（`passed`）** |
| **Stage A `T3` (`omni_x`)** (`final_v3_omni_stageA_t3_d102`) | `rmuc_2027_tunnels --route six_tunnels --waypoint-control-tolerance-m 0.08 --chassis-type omni_x` | **通过（`42/42`）** | **`42/42`** 到达（`77.41 m`，`385.0 s`），末点真值 **`0.0216 m`**（停后 `0.0213 m`），**6/6 隧道全过且接触增量全 `0`**，`footprint_gate=0`，**`42/42 nav_tracking`**，**`contact=0`（`passed`）** |
| **Stage A 独立故障 (`omni_x`)** (`d109`/`d111`/`d113`/`d114`) | `unknown`、`unsafe`、`adapter_lease`（OS `SIGSTOP`/`SIGCONT`）、`point_lio_restart`（一项一独立 domain） | **4/4 通过** | `unknown`（`stop=3.129 s`）、`unsafe`（`stop=2.972 s`）、`adapter_lease`（`stop=5.423 s`、`recovery=0.247 s`、`old_execution_rejected=True`）、`point_lio_restart`（`death_to_stop=2.035 s`、`recovery=5.370 s`、`epoch 1->2`、`old_execution_rejected=True`），三路持续零速；注：`rmuc_2027 --prior --case no_path`（`d110`）核实更新后 `rmuc_2027.pgm` 全图连通无孤岛（`0.30..0.35 m` 净空 `find_unreachable=None`），`no_path` 门禁由下方 `small_10x10` `d115` 覆盖 |
| **Stage B `B1_mapless` (`omni_x`)** (`final_v3_omni_stageB_b1_mapless_d103`) | `rmuc_2027_tunnels --mapless --route base_to_base --case route --chassis-type omni_x` | **通过（彻底解决 `d191`）** | 单 action `1/1` 到达，`97.34 s`（`47.14 m`），末点真值 **`0.0503 m`**（停后 `0.0643 m`），`v_max=2.363 m/s`，`footprint_gate=0`，`nav_tracking=1/1`，**`contact=0`（`passed`）** |
| **Stage B `small_10x10` `no_path` (`omni_x`)** (`final_v3_omni_stageB_nopath_d115`) | `small_10x10 --mapless --case no_path --chassis-type omni_x` | **通过** | `passed=True`、`A=True`，`stop_wall_s=7.489 s`，`failure_reason=6`，三路零速无原地自旋 |
| **Stage B `dynamic_save` + `--reload` (`omni_x`)** (`d118` / `d119`) | `rmuc_2027 --mapless --max-goals 3 --post-route-case dynamic_save` 及 `--reload d118/map --max-goals 1` | **通过** | `3/3` 到达（`0.0193 m`，停后 `0.0166 m`，`3/3 nav_tracking`，`contact=0`），**`dynamic_save passed=True`**（`49 pts/48 cells -> 0/0`）；**`reload d119`** `1/1` 到达 **`0.0235 m`**（停后 `0.0065 m`、`1/1 nav_tracking`、`contact=0`） |
| **Stage B 64 点全场地无先验建图 (`omni_x`)** (`final_v3_omni_stageB_22pt_d120` / `d121`) | `rmuc_2027 --mapless --case route --chassis-type omni_x` 及 `--reload d120/map --max-goals 1` | **64/64 建图通过；全图重载首目标到达但起点 1 格漂移触发 `q1=no`** | **`64/64`** 到达（`83.39 m`，`561.4 s`），末点真值 **`0.0487 m`**（停后 `0.0434 m`），`footprint_gate=0`，**`64/64 nav_tracking`**，**`contact=0`（`passed`）**，保存 `7812` 占据格 / `68494` 持久体素；重载 `d121` 首目标到达 `0.0591 m`（停后 `0.0393 m`、`contact=0`），因 561 s 无回环 Point-LIO 累积漂移使起点墙角重叠 1 格（`0.05 m`）触发首帧 `escape_commit`（后续 ref 3/5 零冲突） |
| **Stage A `B1` (`swerve` 默认开关)** (`final_v3_swerve_stageA_b1_d122`) | `rmuc_2027_tunnels --route base_to_base --case route`（不传 `--chassis-type`） | **通过** | 自动解析 `node_params.yaml` `swerve`；`1/1` 到达，`24.78 s`（`26.91 m`），末点真值 **`0.0167 m`**（停后 `0.0156 m`），`v_max=2.465 m/s`，`wz_max=7.03 rad/s`，`nav_tracking=1/1`，**`contact=0`（`passed`）** |
| **Stage A `T2` (`swerve` 默认开关)** (`final_v3_swerve_stageA_t2_d123`) | `rmuc_2027_tunnels --route ramp_south --waypoint-control-tolerance-m 0.08`（不传 `--chassis-type`） | **通过** | **`13/13`** 到达（`23.16 m`，`128.0 s`），末点真值 **`0.0142 m`**（停后 `0.0063 m`），`tunnel_south_plate` 侧偏最大 `0.0203 m`，`13/13 nav_tracking`，**`contact=0`（`passed`）** |
| **Stage B `dynamic_save` (`swerve` 默认开关)** (`final_v3_swerve_stageB_dynsave_d126`) | `rmuc_2027 --mapless --max-goals 3 --post-route-case dynamic_save`（不传 `--chassis-type`） | **通过** | `3/3` 到达（`0.0226 m`，停后 `0.0127 m`，`3/3 nav_tracking`，`contact=0`），**`dynamic_save passed=True`**（`102 pts/26 cells -> 0/0`） |
| **运行时功率限速热更新 (`swerve`)** (`final_v3_param_hot_update_d129`) | `ros2 param set` + `SetParameters` 在线阶跃调整 `idle_spin_rate` / `max_velocity` / `max_acceleration` / `spin_rate` / `max_vx..max_wheel_acceleration` | **通过** | 初始原地自旋 `7.000 rad/s` -> 3 项非法参数（`-1.0`/`0.0`/`-2.0`）全部拒绝 -> 热下调后自旋精确降至 **`3.000 rad/s`**、限速导航到达 `result_code=0` 且峰值精确钳位于 **`1.500 m/s` / `3.000 rad/s`** -> 热恢复至 **`6.000 rad/s`**，全程无急停/无崩溃 |
| **Stage B `obstacle_latency`（自旋开启下）** (`omni_x d117` / `swerve d125`) | `rmuc_2027 --mapless --max-goals 3 --post-route-case obstacle_and_dynamic` | **未通过（物理自旋盲区根因已量化）** | 路由 `3/3` 到达零接触；当箱体落在斜装 Mid360 可见半球时总延迟为 **`120–232 ms (< 250 ms)`**（首帧云到达 `48–112 ms`、建图投影延迟 `44–113 ms`）；在默认 `MODE_IDLE_SPIN`（`7–8 rad/s`、`0.785–0.90 s/圈`）下箱体落入斜装雷达盲区半球需等待半周旋转（`first_registered_cloud_ms` 达 `360–505 ms`），导致总延迟 `p95=522.2 ms`（`omni_x`）/`639.8 ms`（`swerve`） |
| **Stage A `T3` (`swerve` 默认开关)** (`final_v3_swerve_stageA_t3_d124`) | `rmuc_2027_tunnels --route six_tunnels --waypoint-control-tolerance-m 0.08`（不传 `--chassis-type`） | **未通过（37/42 到达、5/6 隧道零接触；`t≈355 s` 起 Point-LIO 超实时）** | 前 37 点与 5/6 隧道（`ramp_bridge`/`B`/`south_plate`/`south_plate_mirror`/`B_mirror`）零接触通过；自 `t≈355 s` 起 `swerve` 高位 30° Mid360 致 Point-LIO `ivox` 查表耗时随 360 s 累积由 `7.4 -> 37.6 ms/1k` 膨胀（`wall_ms p95=117.7 / max=161.2 ms > 100 ms`），`/localization` 跌至 `4 Hz` 并伴随 `±15–29 cm` 跳变（`v_loc=0.37–2.18 m/s`），致 Goal 38 速度无法收敛直至 watchdog 中止（转入 Wave 6C 优化 Point-LIO 长时 `ivox` 预算） |

### 5.7 Wave 6C 终态单一二进制收口实测（2026-12-04）

2026-12-04 完成 Point-LIO `IVoxNode` 单体素空间/点数上限（`ivox_min_point_dist=0.10 m`、`ivox_max_points_per_voxel=24`）与 `thread_local` 候选复用、`ats_rog_map` Stage A 3D 倾角高程补偿 + `kTunnelFree` 顶板单向钳位 + 建图 10 m 射线截断与稳定自由格直通更新、`minco_planner_recovery_commit.cpp` 窄区起步原地转向重定位与近起点（`<= 0.35 m`）冲突脱困、`ats_swerve_mpc_control.cpp` `braking_from_idle_spin_` 精准门控与 `swerve` 坡道静滞安全微扰、`ats_goal_manager` 临界台沿 `idle_spin_unsafe_latch_xy_` 防抖重入、`chassis_swerve.yaml` 净空对齐（`0.465/0.340 m`）、`node_params.yaml` `idle_spin_min_clearance=0.08 m`，以及 `s3_fault_fixture_helpers.py`/`s3_mujoco_acceptance.py` 基于实时 `front_mid360` TF 与 100 ms 扫描窗的 FOV 分类及 `--latency-static-baseline`/`--latency-gate-mode`。全部改动第一方非驱动 C++ 源码 `<= 1500` 行，静态门禁（Release 构建、`validate_navigation_config.py`、`py_compile`、`ros2 launch --show-args`、各仓 `git diff --check`）全过。以下为 Wave 6C 实测记录（除 GUI 项外均为无窗口 `USE_RVIZ=false USE_MUJOCO_VIEWER=false`；`swerve` 项均不传 `--chassis-type` 验证单开关默认配置）：

| 批次 | 入口与用例 | 结果 | 关键实测指标与边界 |
| --- | --- | --- | --- |
| **Stage A `T3` (`swerve` 默认开关)** (`swerve_t3_d174`) | `rmuc_2027_tunnels --route six_tunnels --case route --waypoint-control-tolerance-m 0.08` | **通过（终态二进制 `42/42`）** | **`42/42`** 到达（`77.16 m`，`401.84 s`），末点真值 **`0.0281 m`**（停后 `0.0227 m`），**6/6 隧道全过**，`footprint_gate=0`，**`42/42 nav_tracking`**，**`contact=0`（`passed`）**；Point-LIO 402 s 全程 `wall_ms p50/p95/max=17.67/26.70/28.93 ms`（`ivox_max=24`，原 `117.7/161.2 ms`） |
| **Stage A `B1` (`swerve` 默认开关)** (`swerve_b1_d171`) | `rmuc_2027_tunnels --route base_to_base --case route` | **通过（终态二进制）** | `1/1` 到达（`26.88 m`，`26.99 s`），末点真值 **`0.0200 m`**（停后 `0.0216 m`），`footprint_gate=0`，`1/1 nav_tracking`，**`contact=0`（`passed`）** |
| **Stage A `T3` (`omni_x`)** (`omni_stageA_t3_d145`) | `rmuc_2027_tunnels --route six_tunnels --case route --waypoint-control-tolerance-m 0.08 --chassis-type omni_x` | **通过（同批次 `42/42`）** | **`42/42`** 到达（`76.07 m`，`402.95 s`），末点真值 **`0.0222 m`**，**6/6 隧道全过**，`42/42 nav_tracking`，**`contact=0`（`passed`）** |
| **Stage B 静态基线 `obstacle_and_dynamic` (`swerve` 默认开关)** (`swerve_static_d176`) | `rmuc_2027 --mapless --max-goals 3 --post-route-case obstacle_and_dynamic --latency-static-baseline` | **通过（终态二进制）** | `3/3` 到达（`0.0182 m`，`3/3 nav_tracking`，`contact=0`）；原始延迟 **`p50/p95/max=184.7/196.8/209.1 ms < 250 ms`**（云后管线 `p50/p95=74.0/96.5 ms`）；**`dynamic_save` `203 pts/50 cells -> 0/0`** |
| **Stage B 静态基线 `obstacle_and_dynamic` (`omni_x`)** (`omni_static_d177`) | `rmuc_2027 --mapless --max-goals 3 --post-route-case obstacle_and_dynamic --latency-static-baseline --chassis-type omni_x` | **通过（终态二进制）** | `3/3` 到达（`0.0189 m`，`3/3 nav_tracking`，`contact=0`）；原始延迟 **`p50/p95/max=178.9/194.5/201.6 ms < 250 ms`**（云后管线 `p50/p95=71.1/76.0 ms`）；**`dynamic_save` `92 pts/26 cells -> 0/0`** |
| **Stage B 自旋分项 `obstacle_and_dynamic` (`swerve` `7 rad/s`)** (`swerve_spin_d170`) | `rmuc_2027 --mapless --max-goals 3 --post-route-case obstacle_and_dynamic --latency-gate-mode visible_window` | **通过（终态二进制）** | `3/3` 到达（`0.0176 m`，`3/3 nav_tracking`，`contact=0`）；视野窗 **`vis(n=6) p50/p95=140.3/234.0 ms < 250 ms`**（`vis_pipe p50/p95=42.4/125.1 ms`）、盲区半球 `blind(n=14) p95=536.2 ms`（`first_cloud p95=353.6 ms`）；**`dynamic_save` `106/26 -> 0/0`** |
| **高速冲刺 + 中途动态插箱换轨 (`omni_x`)** (`highspeed_omni_5mps_d155`) | 运行时 `SetParametersAtomically` 设 `5.0 m/s / 4.0 m/s²`（物理 XML 未改） | **通过（`5 m/s` 未触发）** | Phase 1 27 m `B1` `17.55 s` 到达（`0.0129 m`，真值峰值 **`3.965 m/s`**；受未改 XML `ctrlrange=±59.824 rad/s` 上限限制 **`5 m/s` 未触发**）；Phase 2 巡航 **`3.204 m/s`** 中途距前 `3.8 m` 插入 `(20.4, 5.5)` 障碍箱，平滑侧绕 **`1.378 m`**、`min_obs_dist=0.800 m`、`0.0065 m` 到达，**`contact=0`（`passed`）** |
| **P3 `ats_sentry_behavior` 零 Nav2 全链闭环** (`behavior_p3_d157`) | `ats_sentry_behavior` + 全导航栈 + MuJoCo（`/ats_navigate_to_pose`） | **通过** | 图审计 **`nav2_nodes=[]`、`has_legacy_plan_topic=false`、`has_ats_navigate_action=true`**；Step 1 `NOT_START` 零移动（`0.0047 m`）、Step 2 `RUNNING` 巡逻至 `(6.0, 6.0)`、Step 3 `hp=100` 低血量抢占返补给区 `(3.37, 9.03)`、Step 4 `GAME_OVER` 三路（`/cmd_vel/autonomy_raw`、`/cmd_vel/selected`、`/motion_control`）严格 **`0.0`**，**`contact=0`（`passed`）** |
| **开窗 RViz + MuJoCo GUI 联合核验** (`gui_verify_d158`) | `DISPLAY=:1` `use_viewer:=true show_viewer:=true use_rviz:=true` | **通过（带窗口）** | `rviz2`（`mujoco_navigation.rviz`，OpenGL 4.6）与 `MuJoCo` 查看器均正常拉起并完成 `/rog_map_adapter/planning_snapshot` 就绪与优雅退出 |
| **Stage B `B1_mapless` (`omni_x`)** (`omni_b1_mapless_d165`) | `rmuc_2027_tunnels --mapless --route base_to_base --case route --chassis-type omni_x` | **到达与物理零接触通过；`q2` 1 次 6 tick 瞬态 `q3` 翻转** | 末点真值 **`0.0453 m`**（停后 **`0.0545 m`**，验证 `idle_spin_unsafe_latch_xy_` 消除临界台沿自旋漂移），`footprint_gate=0`、`q1=yes`、**`contact=0`（`passed`）**；仅 `tunnel_C` 出现 1 次 6 tick（`0.12 s`、跨 2 快照）`q3` 地图翻转 |

### 5.8 离线 Point-LIO A/B 评估（`scripts/evaluate_lio_frontend_ab.py`）

跨 `stageA_T1_d205`、`stageA_B1_d208`、`stageA_V1_d207`、`stageB_rmuc2027_save_d215` 实测：`APE RMSE = 0.0202–0.0784 m`，`APE p95 = 0.0288–0.1732 m`，`RPE-1m = 0.0088–0.0718 m`，`Spin p95 = 0.0294–0.1068 m`，`LIO p95 = 6.32–7.05 ms`。

### 5.9 未通过与未验证总界

- **待下一轮处理（转入 Wave 7 实车联调与可选专项）**：
  1. **实车硬件联调与双 yaw 云台标定（Wave 7 主线）**：`real_robot_navigation.launch.py` 实车传感器 TF 与速度链现场标定、真实执行器纯滞后辨识、电控串口/视觉联调与 H2/H3 实车钻洞均**未验证**；
  2. **高速 `5 m/s` 物理段**：未改 XML 执行器 `ctrlrange=±59.824 rad/s` 上限下实测最高 `3.965 m/s`，`5 m/s` 物理段**未触发**；
  3. **无先验边角稳健性（可选专项）**：`omni_x` `B1_mapless` 终态 `d165` 在 `tunnel_C` 存在 1 次 6 tick 瞬态 `q3` 翻转（零物理接触），64 点全图保存重载 `d121` 存在 561 s 无回环累积漂移致起点 1 格贴障脱困。
- 历史基线保留原则：2025 场景 `q2`、早期 2027 `south` 漂移与未复验的历史兼容项不因场景切换或局部通过自动标为已修复。
