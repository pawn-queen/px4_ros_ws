# Issue #46 预测探步设计

首版通过 `prediction_probe_enabled` 启用，默认关闭，只能在 `IDLE` 修改。只在 SITL 实验分支使用；真机启用前必须重写安全案并重新验收。决策记录见 [ADR-0005](../adr/0005-prediction-probe.md)，任务跟踪见 [Issue #46](https://github.com/pawn-queen/px4_ros_ws/issues/46)。

## 目标与安全条件

前沿视点的停机包络必然触及未知格，严格证书因此拒绝探索腿。预测探步用已观测表面与自由射线的几何外推，对未知格给出障碍概率上界；在阈值、连通性、最小观测邻域、限速、刹车距离与矛盾即停约束下，允许探索腿迈出边界一小步。

- 严格证书与 `authorize_box` 保持原样；预测授权是独立证据类型，默认关闭。
- 已观测 occupied 永远压过预测 free；预测不能授权任何曾被观测 occupied 的格。
- 覆盖率的唯一证据是实际观测；预测只影响可行性与排序，不计入厂区表面覆盖率。

## 决策摘要

| 主题 | 决策 |
| --- | --- |
| 角色 | 有界授权；探索腿与首段预测优先，严格证书为矛盾/证据不足后的回退 |
| 作用域 | 站点 10 m、0.25 m 同网格、飞行高度带；授权格与已观测 free 连通；5 m 内 ≥1,000 已观测 free 格 |
| 概率 | 保守上界（置信上界 + 年龄衰减）；无证据取 1；阈值 0.1（SITL）/真机 ≤0.02 |
| 运动 | 停止包络可含预测格；水平 ≤0.2 m/s；刹车距离 ≤0.2 m；探一步即停 |
| 实现 | `PredictionSnapshot` 后台预计算；`build_probe_plan` + `authorize_probe_box`；`MotionPlan.prediction_probe` 标记与预测格集合；执行器每拍复核 |
| 矛盾 | 预测格被任一传感器写成 occupied → 刹车、标记、本站点严格；矛盾点被严格证书定向观测判 free 才恢复；连续 2 次关闭本站点预测 |
| 观测 | 高风险预测格进入 `missing`；复用 `targeted_observation_poses` 与 `ObservationStay`；探步计入尝试 |
| 验收 | 回放假 free：SITL ≤1%（n≥10,000），真机 0%；隐藏障碍 SITL；预测不计覆盖率 |
| 默认 | `prediction_probe_enabled=false`；阈值、速度、刹车距离、最小邻域、矛盾次数均为审计参数 |

## 架构

```
VoxelGrid（对数几率 / last_evidence / 表面法向）
        │  后台 worker，按地图 revision，站点 10 m 窗口
        ▼
PredictionSnapshot（局部概率窗口：p 上界、年龄、连通标记）
        │
        ├── 规划器：build_probe_plan（严格失败/预测优先时）
        │        └── 预测格集合 + 计划标记
        ▼
任务层：首段/探索腿交接（严格证据与探步证据分开）
        ▼
MotionRuntime / MotionExecutor
        ├── 采纳：accept_prepared（探步标记）
        └── 每拍：authorize_probe_box 复核；预测格变 occupied → 刹车 + 矛盾事件
        ▼
任务层：本站点严格、定向观测恢复、连续 2 次矛盾关闭预测
```

## 概率与几何外推

- 对每个未知格，取半径 R 内最近的已观测表面片，按局部平面/切向延拓；距离、入射角、观测年龄越大，p 上界越高并封顶。
- 有自由射线穿过的方向降低 p；没有射线/表面证据、只靠连通性接上的格取 p=1。
- 置信上界用观测次数的 Beta 上界近似；年龄按配置时间常数（先取 30 s）衰减。
- 已观测 occupied 直接否决；预测永不覆盖 occupied。

## 参数（审计项）

| 参数 | 默认 | 说明 |
| --- | --- | --- |
| `prediction_probe_enabled` | false | 总开关，仅 IDLE 可改 |
| `prediction_probe_max_deg` 等阈值 | 0.1 / 0.02 | SITL / 真机上限，真机默认关闭 |
| `prediction_probe_speed_mps` | 0.2 | 水平速度上限 |
| `prediction_probe_stop_margin_m` | 0.2 | 刹车距离上限 |
| `prediction_probe_min_observed_cells` | 1000 | 5 m 邻域最小观测 free 格 |
| `prediction_probe_window_m` | 10.0 | 局部预测窗口 |
| `prediction_probe_max_contradictions` | 2 | 每站点连续矛盾关闭预测 |
| `prediction_probe_evidence_age_s` | 30.0 | 观测年龄衰减常数 |

## 流程变化

1. **首段**：先按原 `Approach` 生成严格候选；若严格候选不可证，则生成探步候选（带 `PredictionSnapshot` revision、预测格集合、阈值），交接证据区分类型；矛盾后回退严格候选。
2. **探索腿**：`prepare_explore` 的局部段优先尝试严格计划；失败则尝试探步计划；执行器每拍复核预测集合。
3. **矛盾**：执行器刹车并发出矛盾事件；任务层标记该格、本站点切严格、把矛盾点加入定向观测的 `missing`；观测必须严格证书，成功后恢复预测。
4. **观测预算**：探步计入 `ObservationStay` 尝试；连续无进展按现有站点期限退出。
5. **覆盖率**：仍由 `InspectionSession` 的已观测表面统计；预测不计数。

## 实施顺序

1. 本文档与 ADR-0005；
2. `PredictionSnapshot` 导出与后台几何外推 + 离线回放假 free 工具（不接飞行）；
3. `build_probe_plan`、`authorize_probe_box`、`MotionPlan.prediction_probe`、执行器每拍复核与矛盾停机（默认关）；
4. 高风险预测格接入定向观测与严格恢复；
5. 回放假 free 达标 + 隐藏障碍 SITL 通过后，才允许 SITL 开启；真机另立安全案。

## 验收

- 回放：现有 `log/issue46/*` + 厂区网格真值，统计授权预测格中的 observed-occupied 比例、每飞行小时矛盾次数、覆盖率增益、无效探步比例；
- SITL：至少一次隐藏障碍场景，验证矛盾即停、本站点严格、定向观测恢复、连续 2 次关闭；
- 覆盖率：按 `InspectionSession` 的厂区表面口径，预测不计入。

## 风险与未决

- 0.1 阈值 + 停止包络任意部分 + 预测优先是弱屏障；真机必须 0% 假 free 并重写安全案。
- 快照导出与后台外推的计算/带宽预算未定；规划延迟已 8–13 s，必须预计算查表。
- 执行器每拍复核与不确定性锁存、同步交接竞态的交互需要专门回归。
- 首段探步证据与现有 `Approach` 的 evidence 校验需要新分支；当前首段预检仍有间歇性 UNKNOWN，应先修通探索链路再接预测。
- 年龄衰减常数、Beta 上界的先验参数需用回放校准。
