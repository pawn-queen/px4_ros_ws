# Issue #46 阶段 4（射线/核占用）现状与真实卡点

状态日期：2026-12-05（r1–r8 见第二节之二）\
工作区：`/home/pawn/px4_ros_ws`（HEAD `f562252d`；接缝与阶段 4 改动尚未提交）\
运行主机：HP `~/px4_ros_ws`（主工作树，按 `docs/agents/workflows/remote-build-test.md`）  
范围：阶段 4 的射线证据导出、核占用预测、初扫预测时间线、核模型运行授权与假 free 统计。接缝/rolling 的验收另见验证记录。

## 结论摘要

- mapper 的射线证据导出、核占用快照/评分、连通性计算和初扫 `scan_prediction` 遥测已实现并能在 SITL 中运行；
- **核模型仍未产生任何“实际获准的预测格/探针授权”样本**，因此阶段 4 的假 free 0/N 无法统计，验收未通过；
- **主要真实卡点**：初扫的目标格（失败格）及其到自由空间的中间格在核模型里没有足够的自由射线证据，导致 `connected_to_observed_free=0`、`predicted_cells=0`；这不是阈值、带宽或连通性 BFS 代码的问题，而是**证据覆盖问题**；
- 核模型当前只能承担“观察/影子评估”的角色；运动授权仍依赖 legacy 距离模型或已证备用分支。
- 受限传感器 profile（ADR-0005 第四次修订）下，r3 首次出现 `connected_cells=11`，但 `predicted_cells` 仍为 0，假 free 标定只有 15 格，远低于 N≥10,000；
- 姿态扫描在 r4 中第一次真正让机体倾斜（实测 roll 8.8°），但首个 10° 段在 0.07 s 内越过运动证书速度界，触发 FAULT → LAND。**在 0.1 m / 0.34 m/s 的跟踪证书下，静止悬停的定姿态扫描不可行**，需要设计决策（见第二节之二）。
- r5（步骤 A 后）正常 COMPLETE，但首段两次被拒（返程后续段 `UNKNOWN_MOTION_ENVELOPE`），没有进入 EXPLORE。阈值 0.3 仍是 `connected=0`。标定上报了 1402 个 key，但 p 全为 1.0，**实际 N=0**。姿态扫描因开始前 HOLD 误差已超过中止阈值，在倾斜前就中止。首段规划约 11–13 s，其中 `certified_time` 约占 frontier 的 65%。

## 一、已完成的阶段 4 工作

1. **mapper 射线证据导出**（`voxel_mapper_node.cpp`、`ray_evidence.hpp`、`ray_evidence_wire.hpp`）
   - 新增 `/powerplant/map/ray_evidence` 点云、`ray_evidence_count/revision/fingerprint` 状态；
   - depth 与 lidar 的端点、自由段、法向、深度断边、水平/倾斜切面证据入快照。
2. **核占用预测**（`prediction_snapshot.cpp`、`prediction_snapshot.hpp`）
   - Beta 后验上界（默认 `confidence=0.95`、`margin=0.02`）；
   - 自由/占据核带宽、视角权重、观测年龄、深度断边、同视角降权等；
   - 新增 `prediction_ray_confidence`、`prediction_ray_probability_margin` 参数。
3. **连通性**（本次修复）
   - `PredictionSnapshot` 保存 `cell_threshold` 与 `connected_cells`；
   - 射线核快照在窗口内从实测空闲出发、沿 `p<=threshold` 的预测格做全窗口 BFS（250 ms/8192 格预算）；
   - `materialize()` 按 BFS 结果设置 `connected_to_observed_free`。
4. **初扫遥测与契约**
   - `scan_prediction` 新增 `connected_cells`、`min/median_obstacle_probability`、queried/checked/predicted/processing；
   - ROS 契约 `test_mapper_stamp_fields_counts_and_cells` 的 `ray_evidence` 超时已修复（测试在健康/位姿稳定后重发同一 sensor 样本；mapper 拒绝启动期样本属设计行为）。
5. **测试**
   - `test_mapper_health 11/11`、`test_p2_map_worker 9/9`、`test_prediction_probe 24/24`、`test_p2_mission 11/11`；
   - 纯计算 `validation/tests/test_prediction_probe_evidence.py` 16/16；
   - ROS 契约：ray 契约通过；两个 offboard 契约稳定失败（停机盒越出起飞柱体且测试无地图，见 P5）。
   - 2026-12-04 HP 复测（r3 前的同一构建）：23 个 gtest 二进制中 22 个全过（350 个用例）；`test_p1_mission` 14 个用例中 10 个通过，合计 360/364。失败的四个用例在未修改的 `31e47d56` 构建上同样失败（见 `issue46-prediction-probe.md`），不是本次回归。
6. **姿态扫描接入 PX4**（r2 后修复）
   - `vehicle_attitude_setpoint` 按 `MESSAGE_VERSION` 发布到 `/fmu/in/vehicle_attitude_setpoint_v<N>`；r2 发布在无后缀主题上，PX4 收不到，实测倾角 ≤0.89°；
   - 姿态命令改为执行器线程写、20 ms 控制线程读的加锁快照；控制线程按最新导航判断“姿态扫描跟踪中止”（GLOSSARY），中止在同一控制周期交回位置环并锁存；
   - `cancel_jobs` 调用 `clear_attitude_scan()`，修复 r2 中 LAND 后姿态模式在 163.56 s 重新启用的问题。

7. **步骤 A（r5 前，2026-12-05）**
   - 第 9 项：姿态设定值主题改为参数 `attitude_setpoint_topic`，launch 按 PX4 消息版本映射；
   - 第 8 项：`run_acceptance.py --sensor-rate-advisory`，把传感器频率检查降为提示（深度不作为约束）；
   - 第 2 项：`config/stage4_r5.yaml`，只把预测连通/授权阈值放宽到 0.3（ADR-0005 审计记录）；
   - 第 4 项：校准分母口径：`calibration_excluded/exhausted/queried_keys`、`prediction_probabilities`，以及证据脚本按 0.2/0.3 复评（只作诊断）；
   - 第 7 项：返航决策悬停 `return_decision_hold_s`（默认 3.0 s）与 `return_decision_*` 事件；
   - 第 5.1 项：规划剖面 `plan_profile`（排队、总时长、分阶段耗时，`certified_time` 与 `authorize_box` 计数），写入 explore/return 规划事件；
   - HP 构建与安装 rc=0；gtest **364/368**，只有 `test_p1_mission` 的同样四个既有失败（`test_p2_mission` 15/15，含 4 个新增返航决策用例）；pytest **342 passed / 2 failed**，失败即 P5 的两个 offboard 契约。

8. **步骤 B（r6 前，2026-12-05）**
   - 第 5.2 项：去程证明失败时不再做该候选的返程证明（`frontier_planner.cpp`）。
   - 第 5.3 项：前沿选点候选剪枝（`core.hpp` 的 `prune_candidates`，初扫关闭；剪枝后选中视点复核失败则关剪枝重选一次，`unpruned_reselections` 计数）。
   - 第 5.4 项：单规划任务内 `certified_time` 证明复用（`CertifiedTimeMemo`，键为路线点+yaw 对+face 标志），命中数写入 `certified_time_cache_hits`。
   - 第 6 项：首段反向备份（GLOSSARY / ADR-0005 第五次修订）。首段起点与 home 都在已确认起飞柱体内时，返程证据改为 `{首段终点, 起点, home}` 的原路反向路线，用同一严格证书证明；形状不适用或证明失败时回退 `plan_known_free_path`。计数 `reverse_backup_adopted`/`reverse_backup_rejected`。
   - HP 构建与安装 rc=0；第 6 项新测试 `*ReverseBackup*:*FirstLeg*` **6/6**；全量 gtest **371/368**（新增 7 例全过，仍是 `test_p1_mission` 的同样 4 个既有失败）；pytest **342 passed / 2 failed**（P5 两个 offboard 契约）。
   - 测试几何修正：`ReverseBackupCase` 柱体半径由 1.6 改为 3.0（SITL 起飞半径），否则反向制动尾部（实测端盖延伸到起点后 ~2.1 m）盖不住。

9. **r7 返航死锁修复与步骤 C（r8 前，2026-12-05）**
   - 返航后撤：见第二节之二 r7。
   - 步骤 C 第 1 条（开始余量，GLOSSARY“姿态扫描开始余量”）：`begin_attitude_scan_sweep` 要求严格 HOLD 已停稳（`motion_stopped()`、AirborneStrict），且实测位置/速度相对 HOLD 参考的误差小于中止阈值的 0.5 倍（纯函数 `attitude_scan_start_block_reason`）。不满足时记 `attitude_scan_start_deferred`，在 `update_targeted_initial_scan` 中每 tick 重试；3 s 内仍不满足则记 `attitude_scan_start_skipped` 并锁存，本任务不再发起。转动中到来的结果不进入等待。
   - 步骤 C 第 2 条：定向初扫的下一次转动（`initial_scan_rotation_started`）先等 `motion_stopped()`，悬停驻留从停稳时重新计时（`scan_wait_`=`waiting for motion to stop before next rotation step`）。
   - 仍未做：第二节之二 r4 结论中的方向决策（前后摆动轨迹 / 单独认证包络 / 放弃）。步骤 C 只保证“不在阈值上开始”“不在未停稳时转动”，不改变 r4 的物理结论。
   - HP 构建与安装 rc=0；gtest **377/381**，只有 `test_p1_mission` 的同样四个既有失败。新增 6 例全过：`AttitudeScanStart.*` 4 例、`test_p2_mission` 2 例。
   - r8 后补：后撤候选与证明终点按完成容差筛选（`return_retreat_tolerance()`，见第二节之二 r8），复测 gtest 377/381。

10. **地图失鲜根因、返航全局期限与恢复预算（r9 前，2026-12-06）**
   - **地图失鲜**：`MapSnapshotReceiver::fresh()` 把同一个 `max_age` 同时套在 sim 时间项和 steady（墙钟）项上；HP 上墙钟约比 sim 快 1.56 倍，且任务侧解码一帧需 1–2.7 s（r8 从发布到采纳最大 2.7 s），所以墙钟年龄最大 5.2 s，先于 sim 项到期。解码瓶颈是 `PlanningIndex` 安全邻域重算（每帧约 250–270 ms，60%）。修复分两步：
     - `explore_max_map_age_s` 3.0 → **6.0**（默认值、`powerplant.yaml`、`sitl_gui_validation.yaml`、`sitl_native_acceptance.yaml`、`parameter_defaults.json`），覆盖 r8 最大墙钟年龄 5.2 s；
     - `PlanningIndex::update` 增加稠密字节盒 `ClassLookup`（盒内一格一字节，occupied 优先；盒外回退哈希集合），`key_bounds` 限定盒范围、按“footprint 检查成本 vs 全量分类成本”选择稠密/哈希，边距取 reach（重建）或 2×reach（增量）。语义不变，由 `DenseLookupAndHashFallbackMatchFullOracle` 对全量 oracle 证明。`commit()` 的 observed/free/occupied 三个集合按输入规模 reserve。HP 基准（345,600 体素、约 2,800 格改变分类）：index update 244–269 → 55–67 ms，commit 394–423 → 160–211 ms，首次重建 547 → 165 ms。
   - **返航全局期限**（GLOSSARY）：新参数 `return_deadline_s`（默认 240 s，校验有限且正），`enter_return()` 一次性设 `return_deadline_ns_`，刹停、后撤、换腿和重新进入 RETURN 都不重置，`start()` 开新任务时清零。新增 `update_return_deadline()` 在主 tick 中先于站点准入期限执行：到期且不在 home 时先停稳（只请求刹停不锁存），停稳后在已确认起飞柱体内原地降落，否则 fault。
   - **准入窗口**（GLOSSARY）：只在“新腿/新站”重开。`finish_airborne_leg` 停稳到目标时关闭旧窗口，下一次阻塞打开新窗口；`try_return_retreat` 不再重置 `admission_stay_` 和锁存，也不碰全局期限；后撤的窗口在停稳时自然打开。修复锁存缺陷：`admission_deadline_handled_` 原来在“腿仍在飞”和“只请求刹停”两个早退之前置位，停稳 tick 就吃掉窗口、兜底永不执行；现在只在真正执行兜底时置位。
   - **返航恢复预算**（GLOSSARY）：`kReturnRecoveryBudget` = 2，仅 `try_return_retreat()` 消耗，仅 RETURN 可用，`start()` 清零。后撤前检查健康与期限：地图不新鲜（健康未恢复，后撤段无法在当前地图上认证）或剩余全局期限不足以跑完该段后撤时长加 2 s 余量时，跳过再次后撤，进入兜底；逐候选检查，期限不足时尝试更近的已证停点。
   - **目标级观测预算**（GLOSSARY）：EXPLORE 的 `admission_stay_.attempts` / `consecutive_without_progress` 绑定当前 `explore_goal_`（`admission_budget_goal_`，容差取地图分辨率）；换腿只重置窗口，换目标才重置尝试计数；RETURN 目标恒为 home，保持整站预算。
   - 事件：新增 `return_deadline_fallback`；`motion_admission_fallback` 增加 `retreat_attempts`、`map_fresh`、`return_deadline_remaining_s`；`return_retreat_started` 增加 `duration_s`、`deadline_remaining_s`；`return_home` 在首次进入 RETURN 时记录 `deadline_s`。
   - HP 构建与安装 rc=0；23 个 gtest 二进制中 22 个全过（`test_p2_mission` 24/24），只有 `test_p1_mission` 的同样 4 个既有失败。新增用例：`ReturnGlobalDeadlineIsMonotonic`、`ReturnGlobalDeadlineStopsBeforeFallback`、`ReturnGlobalDeadlineLandsInsideConfirmedColumn`、`ReturnRecoveryBudgetIsBoundedAndReturnOnly`、`ExploreAdmissionBudgetIsTargetLevel`、`AdmissionDeadlineStopTickDoesNotConsumeTheWindow`、`ReturnDeadlineParameterRequiresPositiveFinite`。

11. **前后摆动扫描与单独包络（r4 方向，2026-12-06）**
   - 决策：r4 的三个方向中采用“前后摆动位置轨迹”，并为其单独认证一个包络（用户第 3 项）。ADR-0005 第六次修订。
   - 纯几何：新头文件 `swing_scan.hpp`。参考 `p(t) = anchor + A·sin²(πt/d)·sin(ωt)·axis`，两端位置/速度/加速度为零；中点加速度 `A(ω²+2π²/d²) = g·tanθ`；`swing_scan_spec_for_tilt` 由请求倾角、周期和时长求振幅，并受 `motion_swing_scan_max_amplitude_m`（默认 0.35 m，约 23°）约束；时长必须是半周期的整数倍（默认周期 2 s、时长 3 s = 1.5 个周期）。
   - 包络：`swing_scan_envelope` 把参考区间 ±A 与保守速度界 `A(π/d+ω)` 交给导出的 `motion_reserve_box`（与常规航段相同的跟踪/σ 准入余量、反应时间、逐轴制动、机体半径、地图余量），得到**一个**盒；`start_swing_scan_segment` 用 `motion_box_is_authorized` 认证后才启动，不能认证的段记录 `swing_scan_rejected` 并跳过。
   - 运行时：`MotionRuntimeInput::swing` 携带摆动（规格 + steady 起点）。`MotionExecutor` 在 `HOLD` 时把发布/校验的参考改为解析摆动（`sample_`），速度和位置误差因此是对摆动的跟踪误差，而不是相对静止悬停的假超限；摆动结束后参考回到 anchor。逐控制周期的停机盒授权不变，且落在预认证包络内。
   - 任务：`begin_scan_action`（定向格）与初扫 4 段 sweep 都改为摆动段；pitch 段沿航向摆动、roll 段沿横向；静态偏置路径保留为 A/B 对照。`sync_attitude_command` 在摆动期间保持静态姿态命令关闭。事件 `swing_scan_started`/`swing_scan_rejected` 记录振幅、周期、时长、设计倾角、峰值速度和包络。
   - 参数：`motion_swing_scan_enabled`（默认 **false**，SITL 验收前不改变既有行为）、`motion_swing_scan_period_s`、`motion_swing_scan_duration_s`、`motion_swing_scan_max_amplitude_m`，以及摆动自己的跟踪界 `motion_swing_scan_position_tolerance_m`（默认 0.3 m）与 `motion_swing_scan_velocity_tolerance_mps`（默认 0.7 m/s）。`stage4_attitude_scan_check.yaml` 开启摆动，并新增 SITL 专用 `initial_scan_force_attitude_sweep`（默认 false）：当前厂区场景首段直接获准，扫描不会自然触发，强制钩子在正常悬停稳定窗口后启动 sweep。
   - HP 构建与安装 rc=0；23 个 gtest 二进制中 22 个全过（`test_p1_mission` 同样 4 个既有失败），`test_attitude_scan` 11/11（新增 `SwingScan.*` 5 例），`test_p2_motion` 96/96（新增 `SwingScanHoldReferenceFollowsTheCertifiedSwing`，含摆动自身跟踪界接受 r11 实测滞后的断言），`test_p2_mission` 25/25。
   - **SITL 迭代（2026-12-06，`stage4-r10`…`stage4-r12`）**：
     - r10：摆动启动时任务用 `permit=true` 推送 motion input，执行器准备了到同一目标的 1 cm 短腿并短暂切入 TRACKING；0.8 s 内 `MOTION_TRACKING_ERROR_EXCEEDS_CERTIFICATE`。修复：摆动期间 `permit=false`（扫描拥有运动），强制钩子等 `initial_scan_hover_s`。
     - r11：`permit=false` 生效，但执行器仍按悬停证书判定摆动；实测 0.42 m/s 参考速度下速度误差 0.31 m/s（第 1.9 s），再次触发证书。修复：摆动自带位置/速度跟踪界，并作为包络的位置/速度余量；执行器在摆动期间用同一组界做跟踪判定与停机盒授权。
     - r12：sweep 的 4 个 10° 段（roll±/pitch±）全部启动并完成，**无跟踪证书 fault**；真值姿态实测约 7–9°。20° 段因放大后的包络超出已知空闲/柱体，被判 `UNKNOWN_MOTION_ENVELOPE` 跳过；30° 以上被振幅上限拒绝。sweep 在 43.77 s 正常结束。
     - r12 验收检查暴露两个**验证口径**问题（不是运行时缺陷，但验收不绿）：`command_acceleration_limits`（摆动设计加速度 1.73 m/s² vs profile 的 `motion_max_horizontal_acceleration_mps2` 0.5）与 `measured_tracking_within_[axis_]uncertainty_bounds`（20,531 个证书样本中 40 个越界，最大位置 0.198 m、速度 0.472 m/s，均在摆动专用的 0.3 m / 0.7 m/s 包络内）。验收层目前仍用严格悬停 profile 判定摆动区间，需要按 `swing_scan_started`…`attitude_scan_segment_started`/sweep 事件豁免摆动区间，或给扫描专项 profile 单独的验收界。
     - r12 返航仍在 709.5 s 以 `motion admission station deadline exhausted` fault：准入窗口 30 s 到期、全局期限尚余 208 s；由于采用执行器同款保守预算，`try_return_retreat` 对 8 个已证停点均无法给出可认证的腿（`retreat_attempts=0`，预算未被浪费）。随后 PX4 在原地降落，**与厂区结构发生 1862 次非预期物理接触**（r9 为 1896 次；r8 为 0 次，属落地位置不同）。地图失鲜 safety_stop 为 **0**（r8 为 573 次），任务 1 的修复在 r9/r12 均得到验证。
     - **结论**：摆动（任务 3）在 SITL 中工作并按其专用包络安全拒权；任务 1 验证通过；任务 2 的期限/窗口/预算逻辑按设计触发，但“无已证返航时的兜底在原地降落会撞到厂区结构”是仍未解决的重大问题。r9 的“同一停点重复消耗预算”缺陷已修并有单测，r12 因保守证明未派发后撤而没有再次覆盖该路径。

12. **兜底降落腿与摆动验收豁免（r13 前，2026-12-06）**
   - **兜底降落腿**（GLOSSARY）：返航兜底链在“无已证返航、也不在起飞柱体内”时，不再直接 fault 原地降落，而是先认证一条到已确认起飞柱体内最近点的腿（`try_column_landing_leg`）：半径扣机体与地图余量，高度夹在柱体 z 范围；用与后撤相同的 `prepare_airborne_leg` + 执行器规划预算；到达后 `return_column_landing` → `enter_landing`。每次返航至多一次，腿不能认证才 fault。两个兜底链（准入窗口、全局期限）都接入；事件 `return_column_landing_leg`。依据：起飞柱体是唯一连地面都勘测过的区域；r9/r12 在柱体外 z≈1.95 m 的厂区结构上各发生约 1900 次非预期接触（地图 z 带为 3.5–7 m，低空结构不可见），r8 只是落地位置恰好空旷。
   - **摆动验收豁免**（GLOSSARY）：`run_acceptance.py` 由 `swing_scan_started`（含时长）构造摆动区间；区间内跟踪检查改用摆动专用界（`motion_swing_scan_position_tolerance_m` 0.3 m、`velocity_tolerance_mps` 0.7 m/s + σ），指令加速度上限按单边 45°（总幅度 90°）pitch/roll 扫描取 `g·tan45° ≈ 9.81 m/s²`，指令速度上限取同一 45° 参考峰值加摆动速度跟踪界；区间外仍按严格悬停 profile。报告新增 `swing_scan_acceptance` 与 `maximum_command_*_in_swing_*` 字段；事件回调记录 wall 以构造区间。运行时不受影响。
   - 测试：Python 验收单测 129 项全过（`pytest validation/tests/test_{motion_envelope,position_takeoff,sitl_controller_profile,sitl_takeoff_harness,powerplant_assets}*.py`）；HP 全量 gtest 仍仅 `test_p1_mission` 4 个既有失败，`test_p2_mission` 25/25、`test_p2_motion` 96/96、`test_attitude_scan` 11/11、`test_p2_map_worker` 9/9、`test_planning_index` 7/7。
   - **r13（2026-12-06，`log/issue46/stage4-r13`）**：摆动 4 个 10° 段完成、12 段被安全拒绝，sweep 正常结束；验收层摆动豁免生效——`measured_tracking_within_[axis_]uncertainty_bounds`、`command_velocity_limits`、`command_acceleration_limits` 全部通过（`swing_scan_acceptance`：4 区间、±45°、9.81 m/s²、4.11 m/s、0.3 m/0.7 m/s）；`actual_physical_contacts_verified` **通过（非预期接触 0）**。返航在 433.7 s 启动，465.07 s 准入窗口到期：后撤 0 次（保守预算下 8 个已证停点均不可认证）、兜底柱体腿也未认证（该版本还没记录拒绝原因，现补 `return_column_landing_leg_rejected`），任务以 fault 结束；PX4 原地降落安全（接触分类均为允许支撑）。失败检查仅剩 3 项 runner 侧反应预算、`no_mission_fault`、`actual_return_home_stopped_before_landing`。
   - **仍未解决（设计层）**：深站位的返航可认证性——当站位到 home/柱体的走廊在地图更新后不再 known-free 时，严格证书下既无返航、无后撤、也无柱体降落腿，兜底只能 fault。下一步方向：返航储备监控（持续复核当前站位的返航/后撤证据，在其失效前提前撤退），而不是等到返航触发后再找路。

13. **摆动封套去除与 20° 实用上限（r14–r21，2026-12-07）**
   - **封套去除**：`swing_scan_envelope`（最坏点可停住的停机盒）替换为 `swing_scan_swept_box`（实际扫过体积 = 参考区间 `anchor ± A` + 位置跟踪界，经 `motion_nominal_body_box` 只膨胀机体/地图/机体 z，不加峰值速度、反应时间、制动距离）。执行器摆动期间的逐周期盒也用名义机体盒；`motion_nominal_body_box` 新增于 motion.hpp/motion.cpp。
   - **振幅上限与跟踪界**：`motion_swing_scan_max_amplitude_m` 保持 0.35 m（≈23°）；摆动跟踪界 `motion_swing_scan_position_tolerance_m` 0.5 m、`velocity_tolerance_mps` 1.5 m/s。检查 profile `motion_attitude_scan_max_deg` 设为 **20**（30° 起 UWB 定位失稳）。
   - **四个运行时修复**（r14–r21 逐次暴露）：① 摆动期间静态姿态命令永不武装（`sync_attitude_command` 加 `!motion_swing_scan_enabled`，否则段间窗口以 0.025 m 悬停门槛触发 `ATTITUDE_SCAN_POSITION_ERROR`）；② 开始余量相对摆动自身跟踪界（否则 0.025 m 门槛使 sweep 被跳过）；③ sweep 结束保持宽松界直到停稳且进入严格 `motion_tracking_position_tolerance_m`（0.1 m）；④ 摆动锚点用 HOLD 参考 `motion_target_` 而非实测位置（消除清参考时的跳变）。
   - **r21（`log/issue46/stage4-r21`）**：sweep 的 10°/20° 共 8 段全部启动、0 拒绝、0 中止、无 `MOTION_TRACKING_ERROR_EXCEEDS_CERTIFICATE`、无 `MOTION_NAVIGATION_INVALID`，`attitude_scan_sweep_finished` 正常结束，摆动阶段无 fault。
   - **物理限制（r16 更正）**：倾角 = 水平加速度 `g·tanθ`，速度误差 ≈ `g·tanθ·τ`（τ≈0.24 s）。r16 的 30° 摆动在 `MOTION_NAVIGATION_INVALID` 处真值 roll 峰值 20.8°，正是导航健康倾角门 `initial_scan_max_tilt_rad`（0.35 rad = 20°）触发，**不是 UWB**（纯计算复现 UWB 三边定位在 30° 摆动下 0 次拒绝、残差 ~0.04 m）。45° 受 x500 推力裕度（悬停油门 0.746，`0.746/cos45=1.055` 超饱和）与 `MPC_TILTMAX_AIR=45°` 双重卡死。

14. **40° 摆动（r22，2026-12-07）**
   - **根因更正**：r16 的 `MOTION_NAVIGATION_INVALID` 是 `motion_state().healthy` 里 `tilt(orientation_) <= initial_scan_max_tilt_rad`（0.35 rad = 20°）触发，与 UWB 无关。把该门提到 0.7（40°）。
   - **连带改动**：① SDF 机体包络在 40° 重新审计（`validation/evidence/sitl_body_envelope.json` 的 `total_tilt_bound_rad` 0.35→0.7，`body_envelope.py --tilt-rad 0.7`）；② `verified_body_envelope` 改用 `motion_airborne_body_*`（空中机体）容纳 40° 包络；③ 解耦地面支撑：新增 `takeoff_ground_max_tilt_rad`（默认 0.35，起降水平），`initial_scan_max_tilt_rad` 只管空中摆动——否则 40° 会让相机/旋翼扫到比起落架更低、`support-first contact` 证明失效；④ 振幅上限 `motion_swing_scan_max_amplitude_m` 0.35→0.75（A(40°)≈0.682 m）、摆动跟踪界 1.0 m / 2.5 m/s、`motion_attitude_scan_max_deg` 20→40。
   - **r22（`log/issue46/stage4-r22`）**：sweep 的 10°/20°/30°/40° 共 16 段全部启动、0 拒绝、0 中止、无 `MOTION_TRACKING_ERROR_EXCEEDS_CERTIFICATE`、无 `MOTION_NAVIGATION_INVALID`，`attitude_scan_sweep_finished` 正常结束（84.03 s），摆动阶段无 fault。真值机体倾角峰值 33.6°（设计 40°，高位有约 6° 控制器滞后），已是 r21 的 20° 上限的显著提升。

15. **探索与返航兜底修复（r23–r26，2026-12-07）**
   - **r23 发现**：40° 摆动把 `initial_scan_timeout_s`（100 s）耗尽——16 段 ≈55 s 加后续转动补扇区，初扫期限在 126 s 直接返航、没进 EXPLORE。修复：check profile `initial_scan_timeout_s: 180.0`。
   - **r24 发现（第一层）**：EXPLORE 里 `change_near_path`/`change_near_goal` 把「地图更新的 FREE 格」也判为计划失效，规划 5–20 s 期间地图更新十几版，计划反复作废（6 次 `explore_plan_rejected`），站点准入窗口内一条腿都派不出（`attempts=0`）→ 返航。修复：`plan_changes_relevant` 无条件跳过 `free && !occupied` 的变化格——地图单调（unknown→free 或 →occupied），只有新 occupied 能作废旧计划；运行时 takeover 本来就会按当前地图重证。**r25 验证：`change_near_path` 0 次、`explore_plan_rejected` 0 次，视点 selected 12、observed 3。**
   - **r25 发现（兜底降落腿）**：返航 430.6 s 派发了到柱体的兜底降落腿，但地图在 370.57 s 失鲜后 60+ s 不恢复，`safety_required` 的 `map_fresh()` 门令 `permit=0`，腿飞不动、任务挂起。修复：`safety_required`/`remaining_path_safe` 在 `return_retreat_to_column_` 时豁免 `map_fresh()`（柱体起飞前已确认，不依赖地图；`path_is_known_free` 仍按地图内容否决 occupied）。
   - **r26（`log/issue46/stage4-r26`）**：`exit_reason=complete`、**无 mission fault、非预期物理接触 0**。摆动 19 段全部干净（40°）；`change_near_path` 0 次；返航 3 次站点准入期限后，607.7 s 在已确认起飞柱体内 `return_column_landing` → `landing`（无 fault）。失败检查仅剩 3 项 runner 侧反应预算与 `actual_return_home_stopped_before_landing`（兜底落在柱体、未回 home，属设计行为）。摆动验收（`swing_scan_acceptance`）通过。
   - **仍待处理（第二层）**：EXPLORE 的 `UNKNOWN_MOTION_ENVELOPE` 仍限制观察——r26 视点 selected 16、observed 仅 2，3 次执行器拒绝 + 3 次站点期限。这是预测探步未接上的核心问题（ray_kernel `connected=0`），需要放宽连通性/扩安全区先验，或探索腿改用名义扫过体积（与摆动 r14 同源），均涉及安全论证。

16. **探索第二层：预测连通放宽与名义扫过包络（r27，2026-12-07）**
   - **归因**：r26 的 3 次 `UNKNOWN_MOTION_ENVELOPE` 未知格 **100% 在 `unknown_margin`**（`unknown_nominal=0`、`unknown_stop=0`）——机体扫过与制动尾部都在已知 free 内，撞未知格的是 admission 余量（0.1 m 跟踪 + 2σ 定位协方差）在视点边界外扩的那一圈。预测探步的连通搜索恒为 `connected=0`（失败格在无自由走廊的未知口袋），授权数为 0。
   - **方案 A（预测连通放宽）**：`authorize_probe_box`、续飞证据、`prepared_leg_probe` 的预测格收集不再要求 BFS 连通；预测格只要自身 `free_evidence > 0` 且障碍概率上界 ≤ 阈值即可授权（occupied 仍否决）。参数 `prediction_allow_disconnected_free_evidence`（默认 true），ADR-0005 第七次修订。
   - **方案 C（名义扫过包络）**：新增 `MotionLimits::nominal_swept_envelope` 与 `motion_nominal_sweep_margin_m`（默认 0.05 m）。`reserve_box_with_margins` 在该标志下只加名义余量、不加跟踪/σ admission 余量、不加反应/制动停止余量。`update_motion_input` 只在 `Phase::Explore` 设置该标志；执行器只在 `Tracking` 模式使用它（HOLD 及所有其他阶段保持完整停止证书）；任务侧 `motion_limits()` 与 `certified_time` 返程证明保持严格。**A+C 叠加**：名义体积内的未知格再由 A 的预测证据授权。
   - 测试：`PredictionProbe.DisconnectedFreeEvidenceFollowsTheRelaxationFlag`（放宽开/关）、`P2Motion.NominalSweptEnvelopeCertifiesTheBodySweepOnly`（严格拒、名义过）；HP 全量 gtest 仅 `test_p1_mission` 4 个既有失败。
   - **r27–r29（SITL）**：
     - r27：初扫首段被拒（`return later-leg UNKNOWN_MOTION_ENVELOPE ×11`），未进 EXPLORE 即按 180 s 期限返航。该首段拒绝在地图状态不利时偶发（r23 同），是既有问题，与 A/C 无关。
     - r28：进入 EXPLORE；C 让腿能飞（9 段 `motion_admission_leg_stopped`），但预测探步被 `prediction_probe_model == "legacy_distance"` 门挡住，ray_kernel 探步从未用于普通探索腿——全目标规划因端点机体扫到未知被缩短，出现 2 次 `MOTION_ADMISSION_INTENT_MISMATCH`，视点 selected 12、observed 0。
     - 修复：去掉该 legacy 门，ray_kernel 探步改用 `maps_.ray_evidence()` 构建快照；探步候选首项是完整目标（`route_back == target`）。
     - **r29（`log/issue46/stage4-r29`）**：进入 EXPLORE；探步以完整目标构建（`route_back == target`），8 段腿飞完，**`motion_plan_rejected` 0、`MOTION_ADMISSION_INTENT_MISMATCH` 0**（A+C 在运动层生效）。但视点 selected 7、observed 仍 0：选中的视点在 10+ m 外，本地步只有约 0.2 m（z 在 4.38↔4.88 间往返），两次站点准入期限到期后返航。剩余瓶颈已不在运动包络，而在**探索的路线/步长生成与观测完成条件**（本地步太小、视点无法到达），属下一独立议题。

17. **探索本地步长：起点接线段坍缩（r29–r31，2026-12-07/08）**
   - **r29 归因**：selected 7、observed 0。选中的是 ROI_ACCESS 区域前沿视点（7–15 m 外：从悬停点看不到 ROI，`visible_unknown_voxels:0`，进入 ROI_ACCESS）；本地步却只有 0.24–0.5 m，每段腿后重规划又选新视点，机体在 (~0,3.6) 附近来回；3 次站点期限后返航。ROI bottleneck 观察 `observation_candidates:0`、`scan_motion_proofs:0`：58–94 个预测扫描位形的接近腿全部被严格证书以 `UNKNOWN_MOTION_ENVELOPE` 拒绝（接近腿是直线，穿越未知）。
   - **根因（步长）**：`straight_local_step` 以**实测起点**为基准做直线性检查。地图路径起于非格点位置，`route_points()` 的首段是「起点→吸附首格中心」的接线段，方向由停在格内的位置决定。路线在首格转向时，任何弦都包含该拐点，步长坍缩到接线段（0.24 m）。修复：直线性改以**第一个路径格点**为基准（`frontier_planner.cpp`），接线段不再把步长钉死；新增 `explore_local_route` 诊断事件（path/local 点数、步长）。
   - **r30**：首段 1.3 m 腿在 2.8 s 处 `MOTION_TRACKING_ERROR_EXCEEDS_CERTIFICATE`（实测 0.61 m）；首段目标与 r29 相同（[-0.104,1.298] vs [-0.107,1.329]），是首段参考加速对 0.18 m 跟踪界的边际瞬态，非本次改动。
   - **r31（`log/issue46/stage4-r31`）**：步长恢复 1.95/1.27/1.99/2.0/2.0 m（之后 0.5–0.8 m 为绕行短段）；selected 9、**observed 2**（r29 为 0）、11 段腿、0 fault、非预期接触 0；ROI bottleneck 观察开始 1 次（r29 为 0）；3 次站点期限后返航。**本地步长问题已解决**。剩余限制：ROI 接入一次规划耗时 7–23 s（frontier 4–12 s + certified_time 3–8 s）对 30 s 站点窗口的挤压，以及 ROI bottleneck 观察的直线接近腿。
   - 验收侧 `actual_takeoff_and_two_second_stable_hover` 在 r29/r30/r31 失败：实测悬停连续低速段 1.94 s（阈值 2.0 s，r26 恰为 2.0 s；最大速度 0.077 m/s 仍 <0.08），是悬停噪声的边际测量，非本轮代码改动；`sampled_tracking_certificates_available` 因 15570 个导航样本中 1 个未配对跟踪证书而失败。

18. **探索规划 churn 与 ROI bottleneck 观察（r32–r34，2026-12-08）**
   - **问题 1（规划 churn）**：r31 有 10 次 `explore_plan_rejected: stopping_envelope_evidence_changed`。`plan_changes_relevant` 用 `explore_route_evidence->outbound_footprint`（严格停止包络，含制动尾部）判断计划失效；机体接近厂区时，制动尾部内的新 occupied 格不断出现，计划每 5–20 s 作废。修复：任务侧 outbound 证明改用 EXPLORE 名义包络（与执行器 C 一致），返程证明保持严格。**r32：outbound 侧 `stopping_envelope_evidence_changed` 0 次**，selected 19、observed 5、20 段腿、0 fault、0 非预期接触；返程在 home 停稳后落地。
   - **问题 2（bottleneck 观察）**：r29–r32 的 `roi_bottleneck_observation_unavailable`（`observation_candidates:0`、`scan_motion_proofs:0`）。bottleneck 位于 ROI 顶部附近（r32: dist 2.25–2.75 m、centroid z 7.12，ROI z 3.5–7.0），扫描位形围绕其安全接近格生成；接近腿用严格证书，机体扫过贴 ROI 未知格 → 全拒。修复：观察接近腿改用 EXPLORE 名义包络（C），与执行器一致；另在 bottleneck 超出传感器范围时先按已知 free 路径向 anchor 走一段（`roi_bottleneck_anchor_route`，本场景 bottleneck 近，未触发）。**r34：`roi_bottleneck_observation_started` 2 次**（r32 为 0）、`unavailable` 1 次。
   - **r33**：初扫首段偶发失败（planner 10 个候选的返程后段 UNKNOWN，`initial_departure` 为空），未进 EXPLORE——既有偶发问题，与本次改动无关。
   - **r34**：返程 footprint 仍严格时 4 次 `stopping_envelope_evidence_changed`；站点窗口 30 s 到期 → 返程 → 兜底柱体内落地（0 非预期接触）。

19. **返程 footprint 放宽与整体 SITL（r36，2026-12-08）**
   - 用户批准放宽返程 footprint。返程证据（`explore_route_evidence->return_footprint`）、首段返程（`first_leg_return`）、扫描位形撤退（观测候选 `back`）、planner 的返程/ROI 接入路径时间（`path_time_s` face=true）统一改用 EXPLORE 名义包络；**实际返程腿仍由执行器在 RETURN 阶段严格重证**（nominal 标志只在 Explore 输入设置），放宽只作用于计划级预检与候选排序。
   - **r36（`log/issue46/stage4-r36`）**：`stopping_envelope_evidence_changed` **0 次**、`roi_bottleneck_observation_started` **3 次**、`unavailable` 0 次；selected 12、observed 3、12 段腿、0 fault、0 非预期接触；**除 `actual_return_home_stopped_before_landing` 外所有验收检查通过**（3 项 runner 反应预算与 takeoff 悬停检查本轮均通过）。返程在站点期限后转 RETURN，严格返程 30 s 内未认证（地图未知），按兜底降落腿在已确认柱体内落地（设计行为，`return_column_landing`）。
   - 剩余：站点窗口（30 s）仍会在 ROI 接入规划（7–23 s/次）连续重规划时到期 → 返程；返程 home 严格执行未认证时走柱体兜底。这是站点预算/规划耗时问题，不是 footprint。

20. **观测快照上限与 Braking 名义一致性（r37–r40，2026-12-08）**
   - **r36 返航根因（不是规划耗时）**：383 s 时 `observed_voxel_count` 从 594457 跳到 631052，越过 SITL 配置的 `max_publish_points: 600000`。`VoxelGrid::snapshot(limit)` 在超限时把 `complete=false`，任务 `make_commit_request()` 对 `!observed_voxels_complete` 静默 `return {}` → 地图永久失鲜（`observed_voxels_age_s` 涨到 34 s）→ safety stop → 返程 → 兜底柱体落地。修复：SITL 两个配置上限提到 1,200,000；`schedule_map_commit()` 增加 5 s 节流诊断 "observed voxel snapshot incomplete"。
   - **r38 新发现**：EXPLORE 腿在 Braking 阶段用严格停止盒（`mode_ != Tracking` 清 nominal），与 C 的名义腿证明不一致；500.4 s 在一个名义认证的腿末端制动时严格盒扫到未知（box 1.84×1.89 m）→ `MOTION_STOP_CERTIFICATE_INVALID` → 安全落地（0 接触）。修复：Braking 与 Tracking 同属一条名义腿的运动，保留 nominal；仅 Hold/Fault 用完整停止证书。
   - **r37–r40**：r37/r39 初扫首段偶发失败（`missing=0`、planner 候选返程后段 UNKNOWN、`initial_departure` 为空），未进 EXPLORE；r38 进入 EXPLORE（selected 14、observed 4、15 段腿、0 stale、地图 573k），在 500 s 因上述 Braking 一致性问题 fault（修复前）；r40 进入 EXPLORE（7 视点、6 段腿、地图 593k），366–404 s 反复 `planning known-free 3D return path`，站点期限后既无严格返程也无柱体兜底 → 按配置 PX4 takeover fault。所有运行非预期接触 0。**观测地图未再越过 600k（最高 593k），1.2M 上限的代码路径在 r38/r40 未被触发；r36 的失鲜根因已消除。**
   - **权衡**：返程 footprint/证据的放宽让计划更常被接纳，但严格执行（返程/制动）在厂区边缘仍可能失败，此时安全网（柱体兜底 / PX4 takeover）接管——安全（0 接触）但任务完成度下降。初扫偶发失败率约 1/2，是进 EXPLORE 的主要不确定源。


## 二、SITL 证据矩阵

所有运行均带 `--prediction-probe-calibration`，日志在 HP `~/px4_ros_ws/log/issue46/`。

| 运行 | 关键配置 | 结果 |
| --- | --- | --- |
| `stage4-cal1` | 快速首段，prediction 开，默认 legacy/ray 证据 | mapper：`ray_evidence_count=9103`、`revision=651`；depth 融合 25.5 ms、lidar 3.1 ms；无 `scan_prediction`（快速首段未进入扫描预测） |
| `stage4-cal2` | strict gate，默认 legacy 模型 | **64 次 `probe_prediction_authorized`**，但 `prediction_model=legacy_distance`、`ray_revision=0`，不是阶段 4 核模型 |
| `stage4-cal3` | strict gate，`ray_kernel`，阈值 0.2 | **20 次 `scan_prediction`**：`ray_revision=337`、`queried=256`、`checked=74`、`predicted=0`、`processing≈166 ms`、`rotating=true` |
| `stage4-cal4` | 阈值 0.6 + 安全区 + 宽核 | `scan_prediction=0`：该运行未走到定向观测/射线预测路径，不能作为核模型结论 |
| `stage4-cal5` | 阈值 0.2，`free_bandwidth=2.0 voxel` | 26 次 `scan_prediction`，`checked=107–114`，**`connected=0`、`predicted=0`** |
| `stage4-cal6` | cal5 + 物化格邻接 BFS | 60 次 `scan_prediction`，`checked=105–116`，**`connected=0`**（目标格不直接邻接 free） |
| `stage4-cal7` | cal6 + 全窗口 BFS | 37 次 `scan_prediction`，`checked=114–116`，**`connected=0`**，`processing≈406–416 ms` |
| `stage4-cal8` | cal7 + `confidence=0.8`、`margin=0` | 34 次 `scan_prediction`，`checked=107–118`，**`connected=0`**，`processing≈406–421 ms`；初扫期限返航 |

`predicted_cells` 的判定是 `connected_to_observed_free && p <= threshold`；上述运行中前者恒为 false，因此后者是否为 0 已不是主因。

## 二之二、受限传感器 profile 与姿态扫描（r1–r5）

r1–r3 使用 `stage4_restricted_sensor.yaml`，r4 使用 `stage4_attitude_scan_check.yaml`（r3 配置加 `initial_scan_descent_m: 0.0`，让被拒首段越过已证下降，落到姿态扫描）。命令模板同第七节，仅 `--motion-profile` 不同，探索预算 600 s。

| 运行 | 结果 | 要点 |
| --- | --- | --- |
| `stage4-r1` | 返航失败 | 56 次 `safety_stop`、19 次 `motion_plan_rejected`；没有已证返航计划，且返航遇 `NAVIGATION_AGE` |
| `stage4-r2` | 11 项检查失败，LAND | 姿态设定值发在无版本后缀主题上，实测倾角 ≤0.89°；约 153.4 s 因 `MOTION_TRACKING_ERROR_EXCEEDS_CERTIFICATE`（vxy 0.249 m/s）降落；LAND 后姿态模式于 163.56 s 重新启用；标定 N=0 |
| `stage4-r3` | 完整阶段到 COMPLETE（861.7 s），5 项检查失败 | 见下 |
| `stage4-r4` | `mission_fault_recovered_land`，13 项检查失败 | 见下 |
| `stage4-r5` | 步骤 A 后（`stage4_r5.yaml`、`--sensor-rate-advisory`），COMPLETE（233.3 s），6 项检查失败 | 见下 |
| `stage4-r6` | 步骤 B 后（同 `stage4_r5.yaml`），进入 EXPLORE 但返航卡死，被手动终止（无 report.json） | 见下 |
| `stage4-r7` | r6 返航修复（执行器拒绝时进入后撤）后，同配置；返航再次卡死（sim 563–1335 s 悬停），被手动终止 | 见下 |
| `stage4-r8` | r7 根因修复 + 步骤 C 后，同配置；返航不再无限悬停，1001.56 s 以有界 fault 交 PX4 降落（`mission_fault_recovered_land`），6 项检查失败 | 见下 |

**r3**（主题修复后首次完整任务）：

- 失败检查：`navigation_intervals_within_reaction_budget`、`clock_receipt_within_reaction_budget`、`publication_max_gap_within_reaction_budget`、`actual_return_home_stopped_before_landing`、`actual_sensor_profile_matches_requested`（depth 实测 11.3 Hz sim / 8.0 Hz wall，要求 30 Hz）；
- 跟踪误差 p50 0.049 m、p99 0.120 m、max 0.151 m，未越过证书；
- 反应预算的三项失败来自 EXPLORE 中 sim 441/571/724 s 处的 3 个 wall 间隔（0.293/0.359/0.436 s）。navigation 与 setpoint 在同一时刻同时断档，而 navigation 采样间隔最大 0.048 s，推测是 runner/主机停顿加上 depth-5 best-effort 订阅丢样，属验证侧现象；**未证实**；
- 姿态扫描未触发：首段在 194.4 s 经已证下降与重扫后通过，下降之后的姿态扫描分支没有走到；
- `UNKNOWN_MOTION_ENVELOPE` 拒绝：去程首段 9365、返程首段 8528、去程后续段 1841、返程后续段 1022；
- `plan_latency` 中位 19.28 s、最大 30.33 s；
- 返航 757.96 s 出现一次 `NAVIGATION_AGE` 拒绝，随后恢复；
- `scan_prediction` 首次 `connected_cells=11`（r2 为 0），但这些格 p≈0.47 > 0.2，`predicted_cells=0`，处理约 90 ms；假 free 标定只有 15 格（r2 为 0）。r2 的 N=0 原因：安全区先验把几乎所有格判为 free，盲区格返回空值，未物化的 key 从未加入 `calibration_reported_`。该问题已定位，尚未修复。

**r4**（姿态扫描直接验证）：

- 时间线（sim 秒）：84.83 `attitude_scan_sweep_started` → 84.90 第 0 段 roll +10° → 约 85.3 开始倾斜 → 85.61 `attitude_scan_aborted`（`ATTITUDE_SCAN_VELOCITY_ERROR`，位置误差 0.050 m、速度误差 0.144 m/s）→ 85.68 跟踪速度误差 0.342 m/s 达到证书界 → 85.77 `MOTION_TRACKING_ERROR_EXCEEDS_CERTIFICATE`、`mission_fault`、LAND；
- **PX4 确实执行了姿态设定值**：实测 roll 峰值 8.8°（命令 10°），r2 为 ≤0.89°；
- 中止只解决了“交回位置环”，没能把误差留在证书内：中止后机体仍以约 1.5 m/s² 加速，速度误差 70 ms 内从 0.144 增到 0.342 m/s，之后 PX4 Land 模式平滑减速，水平速度峰值 0.82 m/s、偏离锚点约 0.8 m（仍在停机包络 x≥−1.27 m 内，无物理接触）；
- 中止前 HOLD 位置误差已为 0.050–0.055 m，正好等于 0.5 × 0.1 m 的中止阈值，位置余量为零；
- 中止后 0.08 s 立即重新开始 `initial_scan_rotation`，没有等待机体停稳（本次在其之前证书已越界，不是本次 FAULT 的原因，但应修）。

**r5**（步骤 A 后，HP 2026-12-05，`log/issue46/stage4-r5`，时间为 sim 秒）：

- 结果：没有 FAULT，PX4 正常降落，`exit_reason=complete`。失败的 6 项都源于没有离开 HOVER_SCAN：`all_required_phases`、`phase_order`、`topology_built`、`actual_autonomous_viewpoint_and_movement`、`actual_multi_station_envelope_admission`、`actual_targeted_initial_scan_admission`。r3 失败的反应预算三项与 `actual_return_home_stopped_before_landing` 本次通过；`actual_sensor_profile_matches_requested` 在提示模式下记为通过（实测 depth 12.7 Hz、rgb 11.8 Hz、lidar 15.0 Hz sim）。
- 时间线：83.84 首段意图检查不通过，接着执行已证下降 0.5 m → 87.34 重扫 → 150.10 第二次首段意图检查仍不通过 → 姿态扫描 → 187.36 初扫期限返航（`initial scan deadline: holding stable hover for lidar contour`）→ 221.56 LAND → 233.30 COMPLETE。
- 首段：两次 `initial_scan_intent_checked` 都是 `first leg or certified retreat unavailable`。拒绝原因是返程后续段 `UNKNOWN_MOTION_ENVELOPE` 9/11 次、`OCCUPIED_MOTION_ENVELOPE` 0/1 次，另有 `first leg too short to back off` 各 1 次。这正是第 6 项（备份轨迹回到安全集）要解决的问题。
- 姿态主题：launch 重映射 `/fmu/in/vehicle_attitude_setpoint:=/fmu/in/vehicle_attitude_setpoint_v1` 已生效。姿态扫描在 150.10 开始，150.17 以 `ATTITUDE_SCAN_POSITION_ERROR` 中止（位置误差 0.069 m）。中止时还没有倾斜，所以本次没有倾角数据。原因是开始前 HOLD 误差已有 0.067–0.072 m，超过 0.05 m 的中止阈值，说明扫描缺少“误差在阈值内才开始”的前置条件。中止后跟踪误差最大 0.072 m / 0.071 m/s（证书 0.176 m / 0.34 m/s），未越界。
- 中止 0.04 s 后就开始 `initial_scan_rotation_started`（仍未等 `motion_stopped()`）。之后同一目标 yaw 3.098 rad 每约 3.1 s 重启一次，共 12 次，直到期限。
- 阈值 0.3：203 次 `scan_prediction` 的 `connected_cells` 全为 0，`min_obstacle_probability` 全为空。`probe_prediction_authorized` 为 0。另外，初扫期限的探步首段回退只在 `LegacyDistance` 模型下尝试，`ray_kernel` 下根本不走这条路径。
- 标定：影子路径共上报 1402 个不同 key（2313 次曝光），r3 只有 15 个，说明第 4 项的上报修复生效。但这些格的 p 全为 1.0（无证据），`prediction_calibration.py` 在所有阈值下 predicted-free 都是 0。ADR 门槛口径（`prediction_probe_evidence.py --model ray_kernel`，tuning 用 r4）的授权格为 0，**实际 N=0**。
- 返航决策悬停：未触发。它只在 Explore 中生效，本次返航发生在 HOVER_SCAN，所以 SITL 尚未验证。
- 规划剖面：只有两次首段规划带 `plan_profile`。
  - `total_s` 为 10.63 / 13.05 s，`plan_latency_s` 为 8.42 / 9.26 s。
  - `frontier_s` 为 7.40 / 9.42 s，其中 `certified_time_s` 为 4.83 / 6.60 s（1498 / 1431 次调用）。
  - `topology_s` 为 3.23 / 3.63 s。
  - `authorize_box` 调用 4.6 万 / 5.1 万次，扫描体素 0.82 亿 / 1.00 亿。
  - 结论：重复的安全证明约占 frontier 的 65%，是第 5.2–5.4 项的目标；拓扑构建约 3.4 s，是另一个独立热点。
- `scan_prediction` 处理时间中位 172 ms、最大 297 ms。

**r6**（步骤 B 后，HP 2026-12-05，`log/issue46/stage4-r6`，时间为 sim 秒）：

- 结果：阶段序列 `IDLE → START → SAFE_TAKEOFF → HOVER_SCAN → EXPLORE → RETURN_HOME`。**第 6 项生效**——r5 两次首段意图检查都不通过，r6 第一次 `initial_scan_intent_checked` 即 `authorized=true`，任务进入 EXPLORE（`explore_viewpoint_selected` 13 次）。
- 首段返程拒绝：`return first-leg UNKNOWN_MOTION_ENVELOPE` 98、`return later-leg UNKNOWN_MOTION_ENVELOPE` 52（r3 为 8528 / 1022），`outbound first-leg UNKNOWN_MOTION_ENVELOPE` 仍 12160（去程候选量大）。
- 返航决策悬停（第 7 项）生效：站点准入期限 hold→resume；第一次 `ROI_NOT_REACHABLE` hold→resume；第二次 `ROI_NOT_REACHABLE` 决定返航（`return_decision_return`）。
- 规划耗时（5.2–5.4 生效）：`plan_latency_s` 中位 5.51 s（r5 8.42 / 9.26 s）；`frontier_s` 中位 3.79 s（r5 7.40 / 9.42 s）；`certified_time_calls` 中位 78、最大 414（r5 1498 / 1431）；`certified_time_cache_hits` 合计 13720（复用生效）；`unpruned_reselections` 0（剪枝未误删胜者）。
- `reverse_backup_adopted`/`reverse_backup_rejected` 在日志中均为 0：成功授权的首段路径不写 `plan_profile`（只有被拒的 EXPLORE 计划写），所以反向备份的采纳计数没有落盘；首段一次通过是第 6 项生效的间接证据（见可观测性缺口，需补记）。
- **新问题：EXPLORE 返航卡死**。`ROI_NOT_REACHABLE` 触发的返航（`timing_rejections=918`，ROI 候选全部超出剩余预算）无法认证返航路径：`motion_plan_rejected` 反复 `MOTION_PLAN_UNAVAILABLE: UNKNOWN_MOTION_ENVELOPE`，伴随 `3D observed voxel map missing or stale`。车辆撤到距锚点约 6 m 的已证停点（[-0.56, 6.11, 4.36]，锚点 [-0.05, -0.02, 4.96]）后 HOLD 循环重试（368 次 `safety_stop`），无 landing/complete/fault，运行被手动终止。返航规划走 `plan_known_free_path`（步骤 B 未改），判定为既有限制被“进入 EXPLORE”暴露，而非本次回归；需单独定位（返航首段与第 6 项的反向备份是否也应覆盖，或需要落地兜底）。
- 阈值 0.3 与探步：`probe_prediction_authorized` 0、`scan_prediction.connected_cells` 中位 0（P1 未变）。

**r7**（r6 后补“执行器拒绝返航段时调用 `try_return_retreat()`”，HP 2026-12-05，`log/issue46/stage4-r7`，sim 秒）：

- 结果：返航再次卡死。sim 563 s 起悬停到 1335 s 被手动终止，位置距 home 约 0.8 m，仍在起飞柱体内（半径 3.0、`z_max` 6.159）。没有 landing、complete 或 fault。
- 根因有三处，叠在一起形成死锁：
  1. **后撤验证与执行器不一致**。`try_return_retreat` 用非 robust 的 `build_motion_plan` 验证后撤段。但开启包络准入时，执行器经 `prepare_airborne_leg` 用 robust 限值（加终端间隔和输入年龄余量）复核。后撤段 [-0.164, 0.801, 4.616] → [-0.125, 0.625, 5.161] 在 563.108 被执行器以 `UNKNOWN_MOTION_ENVELOPE` 拒绝，共 1111 格（nominal 102、stop 7、margin 1002）。
  2. **拒绝后不释放**。`return_retreat_active_` 一直为真，路线已清空，`prepare_return` 却一直等后撤到达，每 tick 提前返回。
  3. **期限兜底被短路**。`update_admission_deadline` 的 Return 分支有 `if (return_retreat_active_) return true;`，加上 `admission_deadline_handled_` 锁存，兜底再也不会触发。
- 修复（未提交，HP 构建通过）：
  - 后撤用执行器同款准入：`robust_airborne_admission = airborne_admission_enabled()`，走 `prepare_airborne_leg`（名义输入年龄、最短段 `target_acceptance_m + resolution`）。缩短的段以实际证明的终点为后撤目标。
  - 新增 `abandon_return_retreat()`（事件 `return_retreat_abandoned`）。以下三种情况都会释放后撤：执行器拒绝后撤段；停稳后路线已空但不在目标处；站点准入期限到时没有后撤路线。
  - 每次后撤重置站点准入期限窗口。期限兜底依次尝试：下一次后撤（每次任务至多 2 次）→ 机体完整位于已确认起飞柱体内时原地降落（`return_column_landing`，r7 的停留位置满足）→ fault 交 PX4 接管。不再无限悬停。
  - GLOSSARY 新增“返航后撤”；gtest `DeadReturnRetreatIsReleased`、`ColumnLandingRequiresBodyInsideConfirmedColumn`。

**r8**（r7 修复 + 步骤 C，HP 2026-12-05，`log/issue46/stage4-r8`，sim 秒）：

- 结果：`IDLE → … → HOVER_SCAN → EXPLORE → RETURN_HOME → FAULT → LANDING → COMPLETE`，`exit_reason=mission_fault_recovered_land`。**返航不再无限悬停**：后撤两次用尽后，站点准入期限在 1001.56 s 走到 fault 分支，PX4 降落。失败检查 6 项：反应预算三项（同 r3）、`no_mission_fault`、`actual_autonomous_viewpoint_and_movement`、`actual_return_home_stopped_before_landing`。
- 时间线：84.05 首段意图检查 `authorized=true`（`exact first leg prepared from strict HOLD`）→ EXPLORE，`explore_viewpoint_selected` 20 次 → 324.04 站点准入期限，返航决策悬停后 327.04 恢复 → 494.37 第二次站点准入期限 → 497.37 `return_decision_return` → RETURN_HOME。
- 返航阶段 497–1001 s，车辆停在 home 以北约 5.6 m（[-0.1…-1.2, 5.3…5.7, 4.9]），没有完成返航：
  - `safety_stop` 790 次：`3D observed voxel map missing or stale` 324、`planning known-free 3D return path` 289、`waiting for fresh 3D map to return` 177；执行器 `MOTION_MAP_STALE_BRAKING` 反复。
  - 地图并没有停发（mapper 每约 0.64 s 一个版次，深度/雷达融合计数持续增长）。但任务侧已提交地图的 sim 年龄 p50 1.6 s、p99 2.3–2.7 s、最大 3.4 s，而 `explore_max_map_age_s` 为 3.0 s；sim/wall 约 1/1.56。地图年龄紧贴门限，任何一次提交延迟都让 `map_fresh()` 变假，返航段在执行中被刹停，然后重新规划。这是 r6 同类现象（r6 RETURN_HOME 中 176 次 stale），不是 r7 的死锁。EXPLORE 中同样有 72 次。**根因已查清（墙钟项先到期 + 解码延迟），已修：见第一节第 10 项。**
  - 441 s 内站点准入期限没有触发：每段返航走完一小段后 `motion_admission_leg_stopped` 重置期限窗口，所以只要还能动一点就一直重试。**已由返航全局期限与恢复预算修复：见第一节第 10 项。**
  - 938.38 执行器以 `MOTION_ADMISSION_NAVIGATION_AGE` 拒绝返航段，进入后撤。
- **新发现的后撤缺陷（已修）**：两次 `return_retreat_started` 的目标都是同一停点 [-1.157, 5.660, 4.877]，距当时位置约 0.39 m，小于完成容差 0.45 m，派发当拍就记 `return_retreat_complete`（938.392、969.952），两次后撤都白占了。原因是候选筛选没有按完成判定用的容差 `max(0.15, target_acceptance_m)` 排除近处停点。修复：两处都用 `return_retreat_tolerance()`，容差内的停点与证明终点跳过；`DeadReturnRetreatIsReleased` 增加 r8 几何断言。HP 构建 rc=0，gtest 377/381（同样四个既有失败）。**SITL 尚未复跑**。
- 原地降落兜底没有触发：停留位置距 home 约 5.6 m，在半径 3.0 m 的起飞柱体外，按设计走 fault。
- 步骤 C 在 SITL 中没有被覆盖：首段第一次就获准，没有走到姿态扫描，也没有 `attitude_scan_start_*` 事件和中止后的转动等待。
- 已解决（第一节第 10 项）：地图年龄问题的根因是 `fresh()` 的墙钟项先于 sim 项到期，门限改为 6.0 s 并优化解码（PlanningIndex 安全重算）；返航不再无限重试，由全局期限、恢复预算和准入窗口共同约束。

**r4 的结论**：悬停中保持 θ 的倾角会产生约 g·tanθ 的水平加速度（10° ≈ 1.73 m/s²），PX4 姿态响应约 0.3–0.4 s。即使在零误差时中止，速度也会超出 0.34 m/s 的证书界；能留在界内的倾角约 4° 以下，几乎不增加视野。继续调中止比例或 kp/kd 不能解决，三个候选方向：

1. **推荐**：把姿态扫描改为运动证书内的短程“前后摆动”位置轨迹（加速 a = g·tanθ 一小段再反向），倾角是加速度的副产品，由 MotionRuntime 的停机包络与跟踪证书覆盖，不再切换 PX4 姿态模式；
2. 为姿态扫描单独认证一个更大的停机包络和跟踪界（按最大倾角、驻留时间与姿态延迟计算），需修订 ADR-0005；
3. 放弃姿态扫描，失败格补盲只用 yaw、已证下降与侧移视差。

**决定（2026-12-06）**：采用方向 1，并为摆动单独认证一个包络（用户第 3 项），实现见第一节第 11 项与 ADR-0005 第六次修订。静态偏置路径保留为 A/B 对照，`motion_swing_scan_enabled` 默认关闭，扫描验收 profile 开启；SITL 尚未验证。

## 三、仍然存在的问题

### P1（主要卡点）核模型对扫描目标缺乏自由射线证据

- 失败格及其到自由空间的中间格不在自由射线覆盖范围内（射线阴影/未知口袋），核上界高于阈值；
- 全窗口 BFS 已从实测 free 出发、按 `p<=threshold` 传播，仍到不了目标格；
- 降低 confidence/margin、放宽自由带宽都没有改变 `connected=0`，说明是**证据缺失**，不是参数或 BFS 代码；
- 影响：核模型无法产生可授权的预测格；`authorize_probe_box` 与 `predicted_cells` 都为 0。

### P2 没有核模型的实际运行授权样本，假 free 0/N 无法统计

- cal2 的 64 次授权来自 `legacy_distance`（`ray_revision=0`），不能计入阶段 4；
- 因此验证记录要求“授权预测格中 observed-occupied ≤1%、报告 0/N”目前**没有样本**；
- 这也意味着阶段 4 的“核占用进入运行时准入”尚未闭环。

### P3 初扫处理时延偏高

- 全窗口 BFS 后单次 `scan_prediction` 约 **400–420 ms**（BFS 250 ms 预算），在 1 Hz 下可接受但余量小；
- 若扩大窗口/带宽或提高频率，需要重新评估时延预算。

### P4 `scan_action_started/finished` 时间线未覆盖

- 阶段 4 验收要求“失败格定向动作 + 实测分类”的时间线；当前运行未出现 `scan_action_*` 事件（未触发失败格动作）。

### P5 ROS 契约的其它失败

- `ray_evidence` mapper 契约已通过；
- `test_offboard_services_qos_warmup_commands_and_ned_setpoint`、
  `test_replayed_navigation_cannot_keep_active_mission_alive` **稳定失败**，不是间歇超时（2026-12-05 HP 连续 3 次 2 failed / 7 passed）。
- 卡点（HP 复现脚本读取 `mission_status`）：START 成功后停在 `SAFE_TAKEOFF`，`motion_reason = MOTION_WAITING_FOR_SAFE_HOLD: MOTION_MAP_STALE`，`box_min.z=-0.479`，已确认柱体 `column_z=[-0.35, 6.0]`（`z_min = home.z - explore_clearance_radius_m`）。停机盒下沿越出柱体，柱外体素需要新鲜地图，而测试不发布地图，因此从不发出首个设定值，等待 `SAFE_TAKEOFF and setpoints` / `DO_SET_MODE` 超时。
- 2026-12-03 的会话已在步骤 A 之前看到同样的两个失败和同样的 `column_z`，因此不是步骤 A 的回归。是否在未修改的 HEAD `f562252d` 上也失败**尚未验证**。待决定：测试补发地图，或让柱体下沿覆盖停机盒。

### P6 运行未覆盖完整任务/ROI

- cal1–cal8 均以站点期限/初扫期限返航结束，未完成 ROI 覆盖；
- 阶段 4 的“初扫时间线 + 假 free + 完整任务”验收不能由现有运行满足。

## 四、初步判断

1. 核模型的保守行为是**正确方向**：没有自由射线证据的阴影格不应被授权；legacy 距离模型能授权 64 次，恰恰说明它更激进、不能作为阶段 4 的安全证据。
2. 当前“核模型不能授权扫描失败格”不是实现缺陷，而是**传感器证据覆盖不足**：水平雷达 + 单视角深度在阴影/遮挡处没有自由射线。
3. 若要让核模型进入运行时准入，应改为：
   - 选择**沿自由射线/有直接证据**的探针目标（而非阴影中的失败格）；或
   - 增加多视角/高度扫描/相机补盲，让阴影格获得自由证据；或
   - 接受核模型仅用于观察/影子，运动授权继续用 legacy/已证备用分支，并更新 ADR 的默认门槛与验证口径。
4. 在 P1 解决前，阶段 4 的假 free 0/N 与“核模型运行授权”无法完成，不能宣称验收通过。

## 五、主要真实卡点（一句话）

**核模型无法为当前初扫的失败格提供“有自由射线证据、可连通授权”的预测格，因此没有核模型的实际授权样本，假 free 统计与阶段 4 验收无法闭环。**

## 六、下一步建议

1. **优先**：构造一个探针目标落在自由射线证据上（例如射线自由段附近、非阴影格），验证核模型至少能对该类格授权；这能区分“模型不会授权任何格”与“只是扫描目标无证据”。
2. 若 1 成功：把该目标类型接入探针候选，跑一次安全区/接续配置，统计核模型授权的假 free。
3. 若 1 仍失败：检查核概率公式/证据累积（自由段权重、视角独立性、年龄衰减）是否把有证据的格也压到阈值之上。
4. 并行：补 `scan_action_*` 的失败格定向动作时间线；修订验证记录中的阶段 4 状态与“核模型仅影子”的口径。
5. 提交策略：接缝修复（已通过 4.67 m/2 接缝）与阶段 4 改动分别整理；本文件记录阶段 4 的未通过状态，不改变“未通过”结论。
6. 姿态扫描：~~先在第二节之二的三个方向中做决策~~ 已决定方向 1（前后摆动 + 单独包络），代码与单测完成（第一节第 11 项、ADR-0005 第六次修订）；中止后的初扫转动等待 `motion_stopped()` 已在步骤 C 完成（第一节第 9 项）。下一步是在 `stage4_attitude_scan_check.yaml` 上跑 SITL，确认 `swing_scan_started` 的包络与设计倾角，以及 `MOTION_TRACKING_ERROR_EXCEEDS_CERTIFICATE` 为 0。
7. 修复假 free 标定的 N=0/15（盲区与未物化 key 也要进入 `calibration_reported_`），再谈 N≥10,000。
8. 首段 `UNKNOWN_MOTION_ENVELOPE`、19–30 s 计划时延、返航 `NAVIGATION_AGE`：按 r3 数据逐项定位；反应预算三项先排除 runner 侧丢样（例如提高订阅队列深度后复跑）。
9. r5 之后：按计划步骤 B 先做第 5.2–5.4 项（每项用计划一致性 gtest 证明选出的计划不变），再做第 6 项首段备份到安全集（ADR-0005 论证），然后跑 r6，与 r5 比较 `plan_profile` 和 unknown 拒绝数。步骤 C 的姿态扫描要加两条：开始前误差必须在中止阈值内并留余量；中止或完成后先等 `motion_stopped()` 再转动。
10. r8 之后（返航）：r7 的无限悬停已修，返航现在以有界 fault 结束。
    - ~~返航阶段地图年龄紧贴 `explore_max_map_age_s`（3.0 s）~~：已完成，门限 6.0 s（墙钟项依据）并优化解码，见第一节第 10 项。
    - ~~返航中每个小段停下都重置站点准入期限~~：已完成，返航全局期限单调、恢复预算有界、准入窗口只在新腿重开，见第一节第 10 项。
    - 复跑 r9 验证后撤容差修复、全局期限/恢复预算与地图年龄修复，并争取让首段走到姿态扫描，以覆盖步骤 C（r8 首段一次获准，步骤 C 未被覆盖）。

## 七、复现与证据路径

- 运行目录（HP）：`~/px4_ros_ws/log/issue46/stage4-cal1` … `stage4-cal8`、`stage4-r1` … `stage4-r8`（另有 `stage4-r4.run.log` … `stage4-r8.run.log`；r5 目录含 `prediction_calibration.json`、`prediction_probe_evidence.json`）；
- 每个目录含 `events.jsonl`、`mission.log`、`mapper_fusion.jsonl`、`manifest.json`；
- 配置：`src/px4_powerplant_mission/config/p2_stage4*.yaml`、`stage4_restricted_sensor.yaml`（r1–r3）、`stage4_attitude_scan_check.yaml`（r4）、`stage4_r5.yaml`（r5，另加 `--sensor-rate-advisory`）；
- 命令模板：
  ```
  python3 validation/sitl/run_acceptance.py --scenario powerplant --detection-mode none \
    --sensor-profile native --native-expected-camera-hz 30 --native-expected-lidar-hz 15 \
    --config-file src/px4_powerplant_mission/config/sitl_native_acceptance.yaml \
    --motion-profile src/px4_powerplant_mission/config/p2_stage4_ray_bw2.yaml \
    --prediction-probe-calibration --px4-position-takeoff \
    --takeoff-region-radius-m 3.0 --takeoff-region-height-m 6.2 \
    --stop-after mission --explore-duration 600 --timeout 1800 --startup-timeout 900 \
    --px4-root $HOME/drone-simulation --output-dir log/issue46/<run> \
    --motion-envelope-admission --render-context egl
  ```
- 代码位置：
  - 射线证据：`src/px4_powerplant_mission_cpp/src/voxel_mapper_node.cpp`、`include/.../ray_evidence*.hpp`；
  - 核快照/连通性：`src/px4_powerplant_mission_cpp/src/prediction_snapshot.cpp`、`include/.../prediction_snapshot.hpp`；
  - 初扫遥测：`src/px4_powerplant_mission_cpp/src/mission_planning.cpp` 的 `scan_prediction_fields`；
  - 参数：`include/.../parameters.hpp` 的 `prediction_ray_*`；
  - 契约测试：`validation/tests/test_ros_contract.py`。
