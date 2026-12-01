# Issue #46 预测探步验证记录

> **2026-12-01 计划修订**：ADR-0005 与设计文档已改为“首段快速通道（严格证据）→ 几何/证据统一 → 接管/续飞统一 → 传感器第二阶段 → 阈值 A/B”。本记录中的飞行证据只针对**预测探步机制**（第二阶段能力）；首段快速通道尚未实现，当前代码仍以严格准入为主。预测探步保持默认关闭。

对应决策：[ADR-0005](../adr/0005-prediction-probe.md)；设计：[预测探步设计](../design/issue46-prediction-probe.md)。当前状态：**机制已实现、验证进行中；默认关闭，仅 SITL 实验**。

## 已实现机制

| 机制 | 位置 | 测试 |
| --- | --- | --- |
| 缺格溯源与来源标注 | `motion.cpp` `describe_blockage` | `test_p2_motion` 第 0 步用例 |
| 局部概率快照（距离上界、连通性、成熟度） | `prediction_snapshot.hpp` | `PredictionSnapshot.*` |
| 探步包络授权（观测 occupied 否决） | `authorize_probe_box` | `PredictionProbe.*` |
| 探步计划构建与短前缀 | `build_probe_plan` | `P2Motion.ProbePlanAdmitsConnectedPredictedCells` |
| 执行器复核（计划与停止证书） | `accept_prepared`、`MotionExecutor::update` | 运行时采纳与矛盾停用例 |
| 任务层开关与矛盾处理 | `prediction_probe_enabled`、`prepared_leg_*` | 运行时采纳用例 |
| 运行时矛盾检测 | `probe_plan_contradiction` | `P2Motion.ProbeContradiction…`、`RuntimeStopsOnObservedOccupationOfPredictedCell` |

全部参数默认关闭；严格 `build_motion_plan` / `authorize_box` 路径未修改。

## 测试证据

- `test_prediction_probe`：8/8，含 3 个快照用例、4 个探步授权用例、1 个合成布局假 free 校准用例；
- `test_p2_motion`：80/80，含探步计划、矛盾检测与“仅携带预测证据时运行时才采纳探步计划”的集成用例；
- 全量 `ctest` 仅保留 `test_p1_mission` 的既有失败。

## 飞行证据（SITL）

| 运行 | 结果 |
| --- | --- |
| `probe-sitl15` | 探步计划被生成并被运行时采纳（`loop_adopt_prepared: probe=1`），完成 3 段探索腿，无矛盾事件 |
| `probe-sitl16` | 探步计划被采纳，2 段腿；出现同一 generation 的重复采纳（churn），待修 |
| `probe-sitl7` | 4 段严格腿；探步计划被生成但因 `DISCONNECTED_PROBE_ENVELOPE` 拒绝 |

说明：飞行验证使用了实验性阈值 0.2（默认 0.1），仅用于让探步包络在现有局部 free 证据下可被授权。

## 假 free 校准

- 合成场景：连续墙、竖直管道；授权包络内的真值 occupied 计数为 0，满足“合成布局无假 free”的断言；
- 真实厂区布局 / 回放假 free 尚未完成，ADR 要求的 SITL ≤1%（样本 ≥10,000）与真机 0% 还没有数据。

## 隐藏障碍注入

`validation/sitl/inject_obstacle.py` 在运行中的 Gazebo 世界里注入一个临时静态方块：

```bash
python3 validation/sitl/inject_obstacle.py --world powerplant \
    --pose 0.2 0.9 4.6 --size 0.5 0.5 0.8 --delay-s 240 --duration-s 120
```

运行流程：

1. 用探针实验配置启动 SITL（`prediction_probe_enabled=true`、阈值 0.2）；
2. 进入 EXPLORE 后，在**已采纳探步包络的预测空间内**注入方块；
3. 期望：传感器首次观测该方块 → 运行时 `PREDICTION_CONTRADICTION` → 刹车、本站点严格、定向观测恢复；
4. 验收证据：`prediction_contradiction` 事件、`PREDICTION_CONTRADICTION` 停止原因、随后的严格计划。

注意：注入过早会被严格计划本身避开；注入点应选当前探步方向上的预测 free 区域。

## 未完成项

- 探步计划每拍重复采纳的根因与修复；
- 真实厂区回放假 free 校准（独立布局、≥10,000 样本）；
- 返航段准入（`no certified return`）与探步/严格候选的统一处理。

## 启用门槛

- 仅 SITL、默认关闭；真机启用需 0% 假 free、独立安全案与重新验收；
- 预测永远不计入厂区表面覆盖率；
- 任何默认值变更都属于审计项。
