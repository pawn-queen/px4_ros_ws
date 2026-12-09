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
| 共享包络/柱体证据 | `motion_box_intersects_cell`、`column_contains_cell`、`authorize_probe_box(domain,…)` | `PredictionProbe.RoundedEnvelopeIgnoresCornerCells`、`ConfirmedColumnAuthorizesProbeCells` |
| 首段候选评分 | `first_leg_candidate.hpp` | `FirstLegCandidate.*` |
| 失败体素扫描动作 | `scan_action.hpp`、`begin_scan_action` | `P2ScanAction.*` |
| 首段快速通道（提前出门 + 短首段） | `update_targeted_initial_scan` 早退/短段、交接统一 0.08 m/s | SITL 飞行记录（下节） |
| 续飞共享证据 | `continuation_evidence.hpp`、`remaining_path_safe` | `ContinuationEvidence.*` |
| 预测候选进入规划器 | `ExplorationConfig::probe_admits`、frontier planner | `test_p2_mission`、`test_p2_motion` |
| 最晚切换点 | `switch_point.hpp`（延迟+制动+净空） | `SwitchPoint.*` |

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

## A/B/C 汇总工具

`validation/analyze_issue46_runs.py <run-dirs...>` 读取每次运行的 `events.jsonl` 与 `mission.log`，输出首段授权/停稳、腿数、预测计划生成/采纳、切换点停止与矛盾计数。当前汇总：

| 运行 | 首段授权 | 覆盖率 | 腿数 | 首段停稳 | 预测生成 | 预测采纳 | 切换点停止 | 矛盾 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| `ab-strict`（A） | — | — | 0 | — | 0 | 0 | 0 | 0 |
| `ab-fast`（B） | 11.3 s | 0.222 | 1 | 61.3 s | 0 | 0 | 0 | 0 |
| `c-probe`（C） | 9.9 s | 0.222 | 3 | 57.1 s | 1 | 1 | 0 | 0 |
| `c-contra2`（C） | 10.9 s | 0.222 | 2 | 61.8 s | 0 | 0 | 0 | 0 |
| `stage1-short4`（B） | 8.3 s | 0.222 | 4 | 15.6 s | 0 | 0 | 0 | 0 |

切换点与矛盾路径的飞行证据仍待补；预测腿的生成/采纳受运行变异影响。实验性阈值 0.3（超出 0.10/0.15/0.20 的 A/B 取值）的一次运行停在初扫期限（`holding stable hover for lidar contour`），未进入 Explore，不能作为有效性证据。`c-watch3` 中 watcher 检测到 19.6 s 的预测腿并在其目标处注入障碍，运行产生 5 段腿、276 次预测计划，但未触发矛盾/切换点停止（注入时序与包络未重合）。

`prepared_leg_probe` 事件现在会记录 `probe_predicted_keys`（探步允许进入的“仅预测”格），watcher 优先在该格中心注入障碍；`c-watch9` 本次无预测计划（严格路径），未触发。

`c-watch10` 中 watcher 对一条 9.8 s 的预测腿（gen=33）在预测格中心注入障碍，随后任务状态显示 `MOTION_BRAKE_COMPLETE: MOTION_ADMISSION_CONTINUATION_BRAKING: UNKNOWN_MOTION_ENVELOPE` 并转入 RETURN_HOME：活动预测腿的续飞/停止复核在注入后制动并中止，未出现 PREDICTION_CONTRADICTION（障碍被观测为 occupied/unknown，而非“已授权预测格被观测为 occupied”的计数事件）。这是目前最接近“探针腿被新证据中止”的飞行证据。

## 阶段 3 飞行记录

| 运行 | 内容 | 结果 |
| --- | --- | --- |
| `stage3-cont` | 续飞共享证据（严格路径回归） | 4 段腿、无故障；无预测腿，严格流程未受影响 |
| `regress-switch` | 切换点接线后的严格回归 | 1 段腿、0 次切换点停止、无故障 |
| `c-group` | 预测开启（阈值 0.2） | 2 段腿、620 次准备探测，但无预测计划；无切换点停止/矛盾 |
| `c-watch5` | 预测开启 + 路径注入 watcher | 1 段腿、无预测计划；返航正常完成 |
| `c-watch6` | 实验阈值 0.3 | 初扫悬停期限，0 段腿；不构成有效性证据 |
| `c-watch7` | 预测开启 + 交接守卫 | 1 段腿、无预测计划；返航正常完成 |

说明：预测续飞、切换点与矛盾路径目前只有单元/集成测试覆盖。C 组中 `c-probe` 首次出现规划器选出的预测候选并被运行时采纳：

```
loop_adopt_prepared: gen=33 ok probe=1 target=[-0.125,0.625,4.875] duration=4.909
```

`c-contra`（初扫期限）与 `c-contra2`（2 段严格腿、无预测计划）未复现预测腿；预测腿与矛盾/切换点的飞行触发仍受运行变异影响。

## 阶段 1 飞行记录

| 运行 | 首段证据 | 到高 → 首段授权 | 到高 → 首段停稳 | 腿数 | 备注 |
| --- | --- | --- | --- | --- | --- |
| `stage1-early` | 规划器首段，严格 | 9.1 s（覆盖率 0.222） | 19.8 s | 1 | 去掉全周覆盖率门槛后的第一次提前放行 |
| `stage1-short2` | 合成短首段 0.5 m | **0.8 s** | 40.9 s | 2 | 合成 handoff 被接受；但 `required_s` 37.5 s，腿本身慢 |
| `stage1-short3` | 规划器首段 | 9.8 s | 18.3 s | 1 | 时长最小化后合成路径未触发 |
| `stage1-short4` | 规划器首段 | 8.3 s | 15.6 s | 4 | 后续停稳 94.2 / 129.6 / 237.8 s；无故障 |

### 阶段 1 A/B（同构建、同配置）

| 组 | `first_leg_fast_path_enabled` | 首段 | 到高 → 授权 | 到高 → 停稳 | 腿数 | 结束原因 |
| --- | --- | --- | --- | --- | --- | --- |
| A `ab-strict` | false | 无 | — | — | 0 | 初扫期限（继续补深度朝向） |
| B `ab-fast` | true | 规划器首段 | 11.3 s（覆盖率 0.222） | 61.3 s | 1 | 站点期限 |

A 组在同一场景下 0 段腿、等待初扫覆盖率直至期限；B 组在 22.2% 覆盖率即放行首段。此即去覆盖率门槛的直接收益。B 组的腿长随候选变化，`stage1-short4` 曾达到 8.3 s 授权 / 15.6 s 停稳、4 段腿。

阶段 1 的 30 s 门槛已反复满足（8.3–9.8 s 授权，15.6–19.8 s 停稳）。全周覆盖率不再是出门门槛（首次放行覆盖率 22.2%），严格三证、执行器准入与停止证书未改。合成短首段（0.5 m）证明可以在 0.8 s 授权，但其时长预算与触发时机仍需优化；开阔场景中规划器首段已足够短。

仍未完成：首段被未知格挡住时的“预测更新 → 动作 → 新证据 → 同编号首段起步停稳”完整链；续飞统一；A/B/C 对照数据。

## 对照与验收（A/B/C）

| 组别 | 内容 | 主要指标 |
| --- | --- | --- |
| A | 当前严格基线 | 到高→首段实际运动时间、首段停稳率、首次拒绝原因 |
| B | 严格快速通道 + 统一几何 + 定向扫描 | 同 A；目标失败格是否被实测、每条完成腿接管次数 |
| C | B + 预测补位/探步 | 同一编号预测腿停稳率、连续 ≥2 条跨柱腿比例、每分钟新增实测 ROI、隐藏障碍制动余量 |

0.10/0.15/0.20 只在 C 内筛选，每组 3 次；模型参数固定后用未参与调参的布局/种子评估。

### 阶段 1 的第一个完成条件

在一个首段确实被未知格挡住的场景中，HP 记录必须串起：扫描运动中预测更新 → 选中能看到该格的动作 → 获得新实测证据 → 同一计划编号的首段实际起步并停稳。

## 返航段：严格退回上一已证停点

按评审决策（选项 B）实现：返航路径不可证时，先严格证明一段短撤退回最近的已证 HOLD 停点（最多 2 次），到达后重试返航；仍然失败才保留 PX4 接管故障。仅使用严格证据。撤退在飞时截止回退不再抢跑（等待撤退完成再重试）。

- 运行 `return-retreat`：2 段腿、站点期限后正常 `return_home`，未出现 `no certified return` 故障；本次撤退未触发（返航直接成功）。

## 失败格重复与换向

按设计“同一格两次挡路就换方向”：任务层统计本站点阻挡过某未知格的次数，达到 2 次时强制 `explore_global_search_` 并重置计划时间，事件 `failed_cell_repeat`。

- 运行 `repeat-policy`：触发 1 次换向、2 段腿、站点期限后进入返回；修复前观察到 `motion_admission_fallback` 在一次运行中重复 2353 次；已改为“每站只处理一次”，返回阶段由正常返回路径接管。`deadline-once` 运行中该事件为 1 次，返航正常完成、无故障。

## 矛盾检查的收紧

`probe_plan_contradiction` 现在把**活动探针计划安全盒内的任何 occupied 格**都计为矛盾（不再只限“授权时在预测快照内”的格）：安全盒在授权时是清白的，之后被观测为 occupied 即构成与新证据的矛盾并触发 `PREDICTION_CONTRADICTION` 停机。

- 这是一次**收紧**：停机条件更早、更强；
- 单元/集成测试 17/17；
- `c-contra3` 本次无预测计划（严格路径），未在飞行中验证该事件；`c-watch10` 的注入场景在收紧后应计为矛盾。

## 矛盾检查诊断

运行时新增 1 Hz `probe_box_check: boxes= checked= found=` 诊断，用于确认活动探针计划的安全盒检查是否真正执行。

- `c-boxdiag`：5 段腿、385 次准备探测，但 `probe_box_check` 与 `loop_adopt_prepared probe=1` **均为 0**——该运行没有任何预测计划被采纳，因此检查未执行；这不能证明检查门控有问题，需在“有预测采纳”的运行中再核对。
- 这解释了飞行中始终没有 `PREDICTION_CONTRADICTION` 的原因；下一步需要定位该检查块的外层门控（采纳上下文/配置重置）并把检查前移到采纳之后立即执行。

## 首段探针回退（扫描期限）

按设计 Q2-C：严格首段在扫描期限内没有找到时，若预测开启，则从停稳悬停尝试一次“预测可证”的短首段（`first_leg_candidates` 取候选，`build_probe_plan` 证明），成功后切换到 Explore 并派发；运行时的探针授权与停止证书照常复核。

- 事件 `probe_first_leg_selected`；
- `probe-first` 运行中扫描正常找到严格首段，回退未触发；5 段腿、返航正常完成。

## ADR 要求与当前状态

| # | 要求 | 状态 |
| --- | --- | --- |
| 1 | 运动中预测（观察选择） | 已接入候选缺证格与定向观测评分，飞行闭环待验证 |
| 2 | 首段并行准备（8×3 候选） | 已实现：扫描期 1 Hz 候选 + 评分 |
| 3 | 严格首段快速通道 | 已实现并有 SITL 证据；通道几何未引入 |
| 4 | 实验预测补位 | 已实现（准备式探步 + 扫描期限首段回退），默认关闭 |
| 5 | 首段扫描（失败体素驱动） | 核证据已进入姿态和视点评分，同格两次姿态动作后换视点的飞行数据待采集 |
| 6 | 交接 0.08 m/s 统一 | 部分：运行时 `motion_settle_speed_mps` 0.08；完整交接指标待汇总 |
| 7 | 几何与证据统一 | 已实现（共享包络/柱体判定） |
| 8 | 滚动短段快照 | 部分：路径中心快照；2M 预算的制动/撤回体素验证待补 |
| 9 | 计划只接管一次 | 已实现（参考串行 + 重复接管守卫） |
| 10 | 续飞统一 + 最晚切换点 | 实现完成；“看到障碍制动”有飞行证据（`c-watch10`）；“到切换点未看清”无飞行证据 |
| 11 | 两类事件分开 | 矛盾检查收紧；`prediction_disabled_station_` 换站复位已实现（`prediction_station_retry`），飞行证据待补 |
| 12 | 失败格与换向 | 部分：同格两次挡路换向已实现；失败格完整字段未落盘 |
| 13 | 跟踪软制动 | 未开始（数据记录前置于续飞统一） |
| 14 | 射线与核占用 | 已编码，HP 构建、回归与 SITL 待验证 |
| 15 | 阈值与 A/B/C | 部分：A/B 同构建对照；C 组 0.2；3 次/组与未参与调参评估未做 |
| 16 | 假 free 门槛 | 已增加实际采纳事件和独立 SDF 统计工具，尚无满足门槛的核模型授权数据 |
| 17 | 默认门槛 | 快速通道默认开；预测/探步默认关；真机未涉及 |

## 首段探针回退的标志修正与 `probe-first7`

- 原因：`initial_scan_probe_used_` 在目标式扫描的严格首段检查时就被置位（早于期限），导致期限回退永远被跳过；已拆分出独立的 `initial_scan_probe_fallback_used_`。
- `probe-first7`（strict gate + 预测 + 新标志）：
  - 预测计划被采纳 **397 次**，`probe_box_check` 运行 **403 次**（17 个安全盒、47,504 格/次，found=0）——矛盾检查确实在飞行中逐拍执行；
  - watcher 对 `gen=22`（14.7 s 预测腿）注入障碍，但未触发矛盾（障碍未落入活动盒/未被观测为 occupied）；
  - 运行仍停在 EXPLORE 的首段预检，期间反复采纳预测计划（397 次采纳、1 段腿），存在“反复接管但未起步”的抖动。

## 声明安全区（实施）

按评审决定实现 AABB 声明安全区（相对起飞锚点，参数 `safe_region_*`，默认关闭）：

- 证据：`MotionSafetyDomain.safe_region`；严格 `authorize_box` 将区域内格视为与柱体同等的“声明可用”；探针授权、续飞证据、预测格判定同步识别；
- 地图：`planning_domain_map()` 将区域内未被 occupied 的格注入 free；运行时会话只读声明，不改发布体素；
- occupied 永远否决：区域内实测 occupied 立即通过安全盒/续飞检查制动；
- 审计：`safe_region_seed: free_added=… occupied_inside=…`；
- 单元测试：声明区域授权、区域外仍 unknown、occupied 否决（`test_p2_motion 85/85`）；
- 飞行 `safe-region2`：`free_added=17538`、`occupied_inside=0`，声明生效；3 段腿仍在 0.26–0.48 m 量级，说明**声明区解决了“步长被 unknown 卡住”，但规划器仍偏好近处观察视点**，实际位移没有显著增加。
- 参考帧修正：安全区锚点从地面 `home_` 改为**实测起飞悬停锚点**；`safe-region3` 中 `anchor=[-0.03,-0.05,4.97]`、区域 z=2.97–6.97、`free_added=24999`、`occupied_inside=0`，腿数由 3 增至 12，但步长仍为 0.38–1.12 m——声明区只解除了 unknown 否决，**选点仍由“可见未知体素最大化的近处视点”主导**。

## ROI/表面进度奖励

按决定实现：

- EXPLORE：进度目标 = ROI 内“unknown 且与 occupied 相邻”的表面体素聚簇中心（`surface_frontier.hpp`）；
- TARGET：自动切换为最近的 `required && !covered` 巡检片；
- 评分增加 `progress_weight · clamp(d_now − d_view, 0, 单段步长)`，默认权重 0.5，参数 `explore_progress_enabled`（默认开）、`explore_progress_weight`；
- 仅影响视点选择，准入/证书不变（非安全放宽）。

飞行 `progress1`（安全区 + 进度奖励）：6 段腿，目标最远到 y=2.38 m，1 Hz 轨迹总长约 5.8 m（此前 `c-watch8` 约 2.5 m、`safe-region3` 为 12 段微步），返航正常完成、无故障。

## 严格探索段不停车接续（2026-12-03）

- HP 隔离工作树为 `~/issue46-rolling.JRah66/px4_ros_ws`。构建 `px4_powerplant_mission_cpp` 和 `px4_powerplant_mission` 通过。运动测试 **88/88**，包括三项不停车接续回归。连续接续回归通过至少两个接缝并前进超过 4 m，覆盖滞后导航采样和终点严格停稳。另两项覆盖后继段新占据时保留已证停车尾段、运行时保持当前任务编号并在 AABB 变更时制动。
- CTest **23/24**。唯一失败的 `test_p1_mission` 中有四个失败用例，同一 HP 上从未修改的 `31e47d56` 构建也复现了相同四个失败用例。

| 同构建对照 | 开启接续 | 关闭接续 | 结果 |
| --- | --- | --- | --- |
| 原 `progress1` 配置 | `progress-roll`，1 次探索停稳 | `progress-stop`，3 次探索停稳 | 两轮均因站点期限返航。开启组的长路线第一腿因未知包络未获准，接续请求 0 次。 |
| 5 m 远视点和窄高度带 | `corridor-roll`，1 次探索停稳 | `corridor-stop`，1 次探索停稳 | 开启组五次保留了后续路线，开头的严格停机包络仍越出声明区边界。接续请求 0 次。 |

`phase-gated-roll` 保持原起飞配置，进入探索后才将最小视点距离调至 5 m。产生一个后继请求，因 `UNKNOWN_MOTION_ENVELOPE` 被拒，原航段继续到停稳。随后增加有界缩短重试，并保留仍为实测空闲的路径更新。

`final-roll` 在进入探索后将最小视点距离调至 4.4 m。共提交 7 次，采纳 2 次。接缝处的导航速度为 **0.351 / 0.632 m/s**，同一时刻前后 0.1 s 的 Gazebo 真值估计为 **0.360 / 0.674 m/s**。两次接续分别在 2.93 / 0.27 仿真秒后被跟踪软制动中断。最长连续净位移 **2.124 m**。日志还显示制动恢复曾回追原局部终点，随后补充了“同一任务编号下禁止回追已替换段”的回归。

同构建关闭组 `final-stop` 使用相同的探索阶段参数调整，最长连续净位移 **1.436 m**。两组任务报告均为 `passed=false`。两组初扫时间不同，单轮结果用于确认接续行为，吞吐量改善仍需重复对照。最后的制动恢复修复已在 HP 构建并通过运动回归，飞行数据来自修复前的同构建 A/B。

长距离 SITL 通过条件为 Gazebo 真值连续前进超过 4 m，至少两个接缝实测速度高于停稳阈值，期间持续 `TRACKING`。用 `validation/analyze_issue46_runs.py` 关联接续事件及 Gazebo 真值，连续距离按同一 `EXPLORE/TRACKING` 区间的实测净位移统计。带速接续已有 SITL 证据，长距离验收待通过。

## 阶段 4 射线核占用（2026-12-03）

- 新增用例覆盖有效回波端点与前缀、无回波、深度断边、雷达水平和倾斜切面、同视角、独立视差、过期及制动时域、实测占据复核、地图与射线配对。另用解析场景构造至少一个需要核模型许可的未知格，检查其确实进入获准体素集合。
- `scan_prediction` 记录射线版本、候选格计数和计算耗时。`scan_action_started` 和 `scan_action_finished` 记录目标格和动作结束时的实测分类。HP 的初扫验收应在同一首段时间线上观测到运动中的更新、目标动作、体素实测和严格起步/停稳，并对照 `mapper_fusion.jsonl` 的处理耗时。
- 运行时实际采纳的探步才写 `probe_prediction_authorized`，记录计划序号、全部预测体素和授权包络。SITL runner 用 `--prediction-probe-calibration` 固定实验配置。用 `python3 validation/sitl/prediction_probe_evidence.py --tuning-run <调参轮目录> <留出轮目录>` 生成实际授权格的假空闲率及包络相交率。体素按布局、分辨率和索引去重，影子结果单列。
- 2026-12-03 本机通过静态差异检查。HP 的 SSH 22 端口连接超时，源码同步、构建、回归和 SITL 均待执行。核模型当前用于观察和影子评估，运行时采纳仍需独立的已证备用分支。因此现有代码不能产生核模型的实际飞行授权样本。

## 未完成项

- 续飞统一（阶段 3）：切换点已实现、尚未接入任务层；接管一次（稳定参考编号 + 已证起始范围）未做；
- 首段被挡动作链；
- 探步计划重复采纳的根因与修复；
- 遮挡场景假 free 校准（≥10,000 样本、0/N 报告）；
- 返航段准入（`no certified return`）；
- 通道几何（按 ≥50% 首段候选仅因离柱受阻的触发条件）；
- 真实厂区回放假 free 与 A/B/C 对照。

## 启用门槛

- 首段快速通道与运动中预测（仅观察选择）为 SITL 计划默认；预测补位/探步默认关闭；
- 真机启用需 0% 假 free、独立安全案与重新验收；
- 预测永远不计入厂区表面覆盖率；
- 任何默认值变更都属于审计项。
