# Issue #46 阶段 4（射线/核占用）现状与真实卡点

状态日期：2026-12-03  
工作区：`/home/pawn/px4_ros_ws`（HEAD `09af4cc1`；接缝与阶段 4 改动尚未提交）  
运行主机：HP `~/px4_ros_ws`（主工作树，按 `docs/agents/workflows/remote-build-test.md`）  
范围：阶段 4 的射线证据导出、核占用预测、初扫预测时间线、核模型运行授权与假 free 统计。接缝/rolling 的验收另见验证记录。

## 结论摘要

- mapper 的射线证据导出、核占用快照/评分、连通性计算和初扫 `scan_prediction` 遥测已实现并能在 SITL 中运行；
- **核模型仍未产生任何“实际获准的预测格/探针授权”样本**，因此阶段 4 的假 free 0/N 无法统计，验收未通过；
- **主要真实卡点**：初扫的目标格（失败格）及其到自由空间的中间格在核模型里没有足够的自由射线证据，导致 `connected_to_observed_free=0`、`predicted_cells=0`；这不是阈值、带宽或连通性 BFS 代码的问题，而是**证据覆盖问题**；
- 核模型当前只能承担“观察/影子评估”的角色；运动授权仍依赖 legacy 距离模型或已证备用分支。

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
   - ROS 契约：ray 契约通过；两个 offboard 契约仍间歇超时（既有测试时序问题，见下）。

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
  `test_replayed_navigation_cannot_keep_active_mission_alive` 仍间歇超时（重试集合变化），属既有测试/时序问题，未定位为阶段 4 回归。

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

## 七、复现与证据路径

- 运行目录（HP）：`~/px4_ros_ws/log/issue46/stage4-cal1` … `stage4-cal8`；
- 每个目录含 `events.jsonl`、`mission.log`、`mapper_fusion.jsonl`、`manifest.json`；
- 配置：`src/px4_powerplant_mission/config/p2_stage4*.yaml`；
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
