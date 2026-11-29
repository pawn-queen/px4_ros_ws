# Issue #46 姿态扫描补盲实施计划

本计划是 [停机包络准入](issue46-motion-envelope-admission.md) 的后续分支：在 C 基线（4.5 m 重建扫描覆盖 + 首段残余格实测）之后，用固定位置的有界 roll/pitch 扫动补首段停机包络的水平、前下和边缘未知格。姿态扫动只作为**观测手段**补 free 证据，不改变 `authorize_box`/`reserve_box` 的证书定义，也不放宽停机盒。默认关闭，只能在 `IDLE` 修改。任务跟踪见 [Issue #46](https://github.com/pawn-queen/px4_ros_ws/issues/46)。

## 目标与安全条件

- 当前 C 组在 4.5 m 已能拿到 9 个获证扫描动作，首段仍剩 576 个未知格；B 组降高后是 72/0、703 个。姿态扫动的目标是让水平、前下和边缘的残余格变成已知 free，**不是**让 unknown 变“可飞”。
- 位置/速度/高度继续由现有位置环闭环；roll/pitch 偏置叠加在位置环输出的姿态上，偏置有界、可回零，失稳/超时回退零偏置。不进入纯姿态模式。
- 姿态扫动本身、降高/横向/偏航等先行动作、首段平移和返航都必须走现有 `build_motion_plan`/`certify_leg`/`authorize_box` 和同一套任务准入；预测视点不等于获证扫描。
- 实测占据继续否决；姿态扫动新看到的 occupied 与既有候选相交时，按现有规则拒绝。
- 仿真真值只供验收评估。 [运行与验证边界](../adr/0001-runtime-validation-seam.md)

## 共识与边界

| 决策 | 结论 |
| --- | --- |
| 与 C 基线的关系 | 先修 C 基线（4.5 m 重建覆盖、扫描锚点、首段 576 实测），姿态飞行在 C 基线之后；一次只改一个变量 |
| 控制接口 | 位置环保持闭环；roll/pitch 偏置叠加在位置环输出的姿态上（`SET_ATTITUDE_TARGET` / `VehicleAttitudeSetpoint`） |
| 姿态包络 | 先做机体/旋翼/地面/估计器审计，反推最大 roll/pitch；包络值写进显式参数和证书 |
| “开放式”含义 | 有界大开角内的连续扫动，不是角度无界 |
| 扫描轨迹 | 固定位置、yaw 固定、roll/pitch 有界栅格/螺旋；高度/yaw/横向先不动 |
| 证书 | 按停机盒变化分段；每段停机盒/返航证书；并集覆盖整个扫动；首段用并集，扫描动作逐段证 |
| 增益 | 射线模型对残余格做可见性；双指标；门槛在量化后由项目负责人定；达不到不飞 |
| 验收 | 硬判定；姿态安全证据和原首段/跨柱/停稳/无故障一起验收 |
| 回退 | 由项目负责人判断 |

## 系统架构

### 混合控制

- 位置环继续输出姿态/推力；扫描模块在姿态输出上叠加一个**姿态偏置**。偏置是一对 roll/pitch（以及可选 yaw 补偿），由 `AttitudeScanPlan` 的段给出，段间按 S 曲线过渡，角速率/角加速度受参数约束。
- 新增的运行时接口只在 `IDLE` 可启用。偏置为 0 时行为与现状一致；超时、跟踪误差、估计器不可用、地图失鲜、操作员接管都回退零偏置，位置环继续工作。
- 不引入纯姿态模式；不做 unbounded 连续姿态；不改变现有 `TrajectorySetpoint` 的位置/速度/加速度/yaw 语义。
- 姿态偏置的语义、限幅和回退在 [attitude_scan.hpp](../../src/px4_powerplant_mission_cpp/include/px4_powerplant_mission_cpp/attitude_scan.hpp) 的骨架中定义；PX4 接口留到实现阶段。

### 扫描轨迹

- 在严格 `HOLD` 上，固定 x/y/yaw，roll/pitch 在包络内做栅格（或螺旋）扫描。栅格间距由相机 FOV、激光平面和体素分辨率决定；驻留时间由融合率/观测门控决定；角速率/角加速度由估计器可用域和分段证书决定。
- 每个栅格点是一个姿态段；段间的过渡也计入证书。扫描总时长计入首段、返航和降落预算。
- 只有纯 roll/pitch 仍不能补掉残余格时，才进入“同时改变 yaw/高度/横向”的后续分支；该分支单独设计、单独验收，不和第一版混在一起。

## 安全案例

### 包络审计

审计输入：

- 机体/旋翼：SDF 碰撞盒、旋翼完整 yaw 扫掠、总倾角锥；
- 地面：最低支撑点/起落架、地面平面误差、离地间隙；
- 估计器：实际使用的 EKF/光流/测距/姿态误差；只接受审计过的可用倾角域；
- 位置保持：偏置下位置环的保持误差、恢复时间、超时。

输出：最大 roll/pitch、对应的机体 z/xy 包络、地面间隙、估计器可用域、绑定/回退参数。审计工具在 [attitude_envelope.py](../../validation/model/attitude_envelope.py)，结果写入 [验证记录](../validation/issue46-attitude-scan.md)。

### 分段证书

- 姿态扫动按姿态区间分段：步进后停机盒 min/max 变化超过 `segment_box_delta_m` 才切新段；每段生成 `MotionSafetyBox` 和返航证书；并集覆盖整个扫动。
- 首段准入使用整段扫描动作的并集（保守）；扫描动作本身逐段证明，和现有 `prepare_airborne_leg` 的 outbound+return 语义一致。
- 分段、过渡、并集和校验在 [attitude_scan.hpp](../../src/px4_powerplant_mission_cpp/include/px4_powerplant_mission_cpp/attitude_scan.hpp) 中定义；单测覆盖空段、越界偏置、并集不覆盖、box 变化切段和段序。

### 恢复、位置保持与估计器

- 偏置回零由独立超时和跟踪误差触发；回零期间位置环继续闭环；回零后重新走严格 `HOLD`/准入。
- 位置保持容差沿用现有跟踪容差；姿态扫动期间如果实测漂移超出容差，按现有跟踪门控制动/故障路径处理。
- 估计器可用性（姿态/速度/高度）不满足时禁止进入姿态扫动；已有扫动中不可用则立即回零并退出。

## 增益门槛

- 输入：首段残余格（C 基线事件中的 unknown 格；实际飞行时按位姿/时间配对导出）；实际相机/激光外参、FOV、有效量程、遮挡。
- 方法：对每个残余格，在每个候选 roll/pitch 姿态下，从相机/激光原点沿射线检查 FOV、量程、遮挡、已知 free/unknown；统计能变成 free 的格。
- 指标：`free_fraction`（残余格中能变成 free 的比例）+ `envelope_volume_reduction`（首段包络体积减少量）。
- 门槛：由项目负责人在量化后确定；达不到则不飞姿态，先改高度/降高/横向或柱体证据。工具在 [attitude_visibility.py](../../validation/sensors/attitude_visibility.py)，结果写入 [验证记录](../validation/issue46-attitude-scan.md)。

## 验收

| 验收项 | 通过条件 |
| --- | --- |
| 首段 | 实际首段授权、实测停稳 |
| 跨柱 | 至少两个后续跨柱航段并实测停稳 |
| 姿态安全 | 分段证书、恢复回水平、位置保持、机体/旋翼/地面包络、估计器可用性全部通过 |
| 故障 | 无任务故障；回退零偏置/位置保持有记录 |
| 增益 | 姿态扫动的 free_fraction 和包络体积减少量有记录，达到门槛 |
| 回归 | 现有 C++/Python/验收工具回归通过 |

任一项不过即失败；不做事后解释。验收入口沿用 [run_acceptance.py](../../validation/sitl/run_acceptance.py)。

## 实施顺序

1. **C 基线**：已接受 4.935 m 实测重扫基线（754 个实际残余格，60° 包络 91.2%）；4.5 m 的 576 格/9 动作未复现，作为对照记录。
2. **本轮 A 交付（不飞）**：本设计文档、安全案例参数、包络审计、增益量化、[attitude_scan.hpp](../../src/px4_powerplant_mission_cpp/include/px4_powerplant_mission_cpp/attitude_scan.hpp) 代码骨架和单测。
3. **代码实现**：混合姿态偏置、分段证书、PX4 接口、恢复/回退、运行时参数（默认关闭）。
4. **增益复核**：实际 754 格已跑；60° 在 4.935/5.2/5.5 m 分别为 91.2%/95.4%/98.9%；门槛由项目负责人确认。
5. **实际飞行**：在 C 基线之后，一次只改一个变量；先短扫动，再全包络；验收按上表。

## 参数表

| 参数 | 含义 | 初值/来源 |
| --- | --- | --- |
| `attitude_scan_max_roll_rad` / `max_pitch_rad` | 有界包络 | 采用 60° 总倾角：单轴 42.4°/42.4°（机体已扩到 `z_min=-0.184`、`radius=0.489`、`z_max=0.489`） |
| `attitude_scan_rate_radps` / `accel_radps2` | 段内角速率/角加速度 | 估计器/执行器审计 |
| `attitude_scan_segment_step_rad` | 姿态步进 | 设计 |
| `attitude_scan_segment_box_delta_m` | 切段阈值 | 设计 |
| `attitude_scan_spacing_m` / `dwell_s` | 栅格间距/驻留 | 传感器/融合 |
| `attitude_scan_recovery_timeout_s` | 回零超时 | 设计 |
| `attitude_scan_position_tolerance_m` | 位置保持容差 | 现有跟踪容差 |
| `attitude_scan_estimator_max_tilt_rad` | 估计器可用域 | 60°（本轮输入；独立审计待做） |
| `attitude_scan_body_z_min_m` / `body_radius_m` | 大开角机体包络 | 已按 60° 设置为 -0.184/0.489；`body_z_max=0.489`；传感器不变 |
| `attitude_scan_ground_clearance_m` | 离地间隙 | 0.30 m（4.5 m 下不绑定） |
| `attitude_scan_gain_free_fraction` / `volume_reduction` | 增益门槛 | 4.935 m 实际残余 754 格：60° 91.2%；5.2 m 95.4%；5.5 m 98.9%；门槛待项目负责人定 |

## 明确 deferred

- 包络数值：本轮审计给出初步值，最终值由实际机体/估计器配置审计确认；
- 增益门槛：量化后由项目负责人确定；
- 条件性多自由度扩展（yaw/高度/横向同时改）：纯 roll/pitch 不过时才进入；
- 回退方向：由项目负责人判断；
- 纯姿态模式：不做。

## 参考

- [Issue #46 停机包络准入](issue46-motion-envelope-admission.md)
- [运动与巡检](motion-and-inspection.md)
- [建图与观测证据](mapping-and-frontier.md)
- [运行与验证边界](../adr/0001-runtime-validation-seam.md)
- [本轮验证记录](../validation/issue46-attitude-scan.md)
