# Issue #46 首段快速通道与预测探步验证记录

> **2026-12-01 第三次修订**：ADR-0005 与设计文档已按“运动中预测（仅观察选择）→ 严格首段快速通道 → 几何/证据统一 → 接管/续飞统一 → 传感器第二阶段 → A/B/C 对照”重排。本文档中的飞行证据只针对**预测探步机制**；首段快速通道尚未实现，当前代码仍以严格准入为主。预测探步保持默认关闭；“SITL 默认开启”均指计划默认值，实现与验证前不生效。

对应决策：[ADR-0005](../adr/0005-prediction-probe.md)；设计：[设计文档](../design/issue46-prediction-probe.md)。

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

预测相关参数默认关闭；严格 `build_motion_plan` / `authorize_box` 路径未修改。

## 测试证据

- `test_prediction_probe`：8/8；其中 1 个“合成布局”用例实际是**已知空域回归**（查询盒落在预填的实测 free 区，未证明 `predicted_cells > 0`），不能作为假 free 校准；
- `test_p2_motion`：81/81，含探步计划、矛盾检测、运行时采纳与“观测占用预测格即停”的集成用例；
- 全量 `ctest` 仅保留 `test_p1_mission` 的既有失败。

## 飞行证据（按计划编号关联）

| 运行 | 实际阈值 | 预测计划采纳记录 | 有停稳事件的计划编号 | 备注 |
| --- | --- | --- | --- | --- |
| `probe-sitl7` | 0.10 | 探步尝试被拒绝 | 12、44、75、93 | 停稳事件属于严格计划 |
| `probe-sitl15` | 0.20 | 编号 70，重复记录 466 次 | 11、24、54 | 停稳事件属于其他计划；无最终 `report.json` |
| `probe-sitl16` | 0.20 | 编号 58，重复记录 304 次 | 15、34 | 停稳事件属于其他计划；无最终 `report.json` |

结论：15、16 两轮证明预测计划可以被采纳，也都暴露了重复采纳；表中停稳事件属于其他计划，不能据此声称“预测腿飞完”。后续每条腿记录：计划编号、严格/预测、阈值、首次采纳、实际开始、实际停稳、是否跨柱。

## 假 free 校准

- 现有合成用例：连续墙、竖直管道；查询盒落在预填实测 free 区，只能证明“已知空域无假 free”，**不是**预测器在遮挡场景下的校准。
- 待补场景：遮掉部分输入观测（模拟遮挡/未采样），分别统计：
  - 获准预测格中实际被占据的比例（分母 ≥10,000 个授权预测格，报告 0/N）；
  - 获准短段扫掠体与真值障碍相交的比例（报告 0/N）。
- 真实厂区布局 / 回放尚未完成；真机 0% 与新安全案另行规定。

## 隐藏障碍注入

`validation/sitl/inject_obstacle.py` 注入临时静态方块；`validation/sitl/watch_probe_contradiction.py` 在检测到长探步腿后自动注入并等待矛盾。

```bash
python3 validation/sitl/inject_obstacle.py --world powerplant \
    --pose 0.2 0.9 4.6 --size 0.5 0.5 0.8 --delay-s 240 --duration-s 120
```

期望证据：`prediction_contradiction` 事件、`PREDICTION_CONTRADICTION` 停止原因、随后的严格计划；同时覆盖“到切换点仍没看清 → 执行备用分支”的情况。

## 对照与验收（A/B/C）

| 组别 | 内容 | 主要指标 |
| --- | --- | --- |
| A | 当前严格基线 | 到高→首段实际运动时间、首段停稳率、首次拒绝原因 |
| B | 严格快速通道 + 统一几何 + 定向扫描 | 同 A；目标失败格是否被实测、每条完成腿接管次数 |
| C | B + 预测补位/探步 | 同一编号预测腿停稳率、连续 ≥2 条跨柱腿比例、每分钟新增实测 ROI、隐藏障碍制动余量 |

0.10/0.15/0.20 只在 C 内筛选，每组 3 次；模型参数固定后用未参与调参的布局/种子评估。

### 阶段 1 的第一个完成条件

在一个首段确实被未知格挡住的场景中，HP 记录必须串起：扫描运动中预测更新 → 选中能看到该格的动作 → 获得新实测证据 → 同一计划编号的首段实际起步并停稳。

## 未完成项

- 首段快速通道、运动中预测、几何统一与续飞统一（阶段 1–3）；
- 探步计划重复采纳的根因与修复；
- 遮挡场景假 free 校准（≥10,000 样本、0/N 报告）；
- 返航段准入（`no certified return`）；
- 通道几何（按 ≥50% 首段候选仅因离柱受阻的触发条件）。

## 启用门槛

- 首段快速通道与运动中预测（仅观察选择）为 SITL 计划默认；预测补位/探步默认关闭；
- 真机启用需 0% 假 free、独立安全案与重新验收；
- 预测永远不计入厂区表面覆盖率；
- 任何默认值变更都属于审计项。
