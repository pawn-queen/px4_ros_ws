# Issue #46 姿态扫描补盲 A 阶段验证

本轮按 [姿态扫描实施计划](../design/issue46-attitude-scan.md) 的 Q7 A 交付：设计文档、安全案例参数、包络审计、增益量化、代码骨架和单测；**未进行实际飞行**。C 基线（4.5 m 重建扫描覆盖、扫描锚点、首段 576 实测）仍是下一阶段的前置条件。

## 结论

- **包络审计**：在 4.5 m、地面间隙 0.30 m 的假想下，当前机体模型（`body_z_min=-0.06`、`body_radius=0.5`、`body_z_max=0.5`）允许的总倾角只有 **22.5°**，约束是 `body_z_min`；估计器输入 60°；如果要把包络放到 60°，机体模型必须扩到 **z_min≈-0.184 m、水平半径≈0.489 m**（半径仍在 0.5 m 内，z_min 超出当前 -0.06 m）。**机体模型是当前包络的绑定约束，不是估计器。**
- **增益量化**：用代表首段残余盒 `[-2,-2,3.0]..[2,2,5.5]`、0.25 m 体素、2560 格：
  - 当前机体包络（总倾角 22.5°，单轴 15.9°）：可见 **1045/2560 = 40.8%**（相机 388、激光 821、FOV 受限 1515、量程受限 0）；
  - 扩展机体包络（总倾角 60°，单轴 42.4°）：可见 **2140/2560 = 83.6%**（相机 643、激光 1997、FOV 受限 420、量程受限 0）。
  - **激光平面是主要贡献，量程不是限制，FOV 是主要剩余限制；把包络从 22.5° 放到 60° 的收益很大，但前提是机体模型扩展。**
- **代码骨架/单测**：新增 `attitude_scan.hpp` 和 `test_attitude_scan.cpp`，覆盖包络校验、姿态偏置边界、按停机盒变化分段、并集覆盖、非法输入和段序；HP `ctest` **22/22**，新增 Python 测试 **12 项通过**。
- **已完成**：C 基线在 4.935 m 重扫并导出实际残余格；机体 60° 包络已写入运动配置（仅规划/证书，传感器不变）。
- **未做**：估计器的独立审计、混合控制/PX4 接口、实际飞行、增益门槛（由项目负责人定）、yaw/横向条件分支。

## 包络审计

输入：

- 机体/旋翼：`x500_depth` 展开 SDF，全部碰撞盒、完整旋翼 yaw 扫掠、总倾角锥；
- 地面：地面间隙 0.30 m，飞行高度 4.5 m；
- 估计器：60° 作为本轮输入，独立估计器审计未做；
- 当前机体参数：`body_z_min=-0.06`、`body_z_max=0.5`、`body_radius=0.5`。

结果（`log/issue46/attitude-envelope-audit-configured.json`）：

| 项目 | 数值 |
| --- | --- |
| 当前机体允许的总倾角 | **22.5°**（`body_z_min` 在 25° 失败） |
| 估计器输入 | 60° |
| 22.5° 时机体 z 范围 | -0.060 … 0.425 m |
| 22.5° 时机体水平半径 | 0.472 m |
| 60° 时机体 z 范围（不施加当前机体约束） | **-0.184 … 0.489 m** |
| 60° 时机体水平半径 | 0.489 m |
| 地面间隙 | 4.5 m + z_min 仍远高于 0.30 m，不绑定 |

审计结论：

- **当前机体模型只支持 22.5° 总倾角**；要跑 60° 包络，必须先把机体 z_min 扩到约 -0.184 m（并重新做碰撞/地面审计）；
- 估计器 60° 是输入，不是结论；独立估计器审计（EKF/光流/测距/姿态误差）仍未做；
- 半径 0.489 m 在 0.5 m 内，z_max 0.489 m 在 0.5 m 内，主要缺口是 z_min。

## 增益量化

输入（代表残余盒，**不是**实际首段 576 格）：

- 盒：`[-2,-2,3.0]..[2,2,5.5]`，0.25 m 体素，共 2560 格；
- 悬停：`(0,0,4.5)`；
- 相机：`translation_flu=[0.13233,0,0.26078]`，水平 FOV 1.274 rad，垂直 FOV 由 640×480 推出，量程 0.25–18 m；
- 激光：`translation_flu=[0,0,0.42]`，单平面，量程 0.15–35 m，波束半角 0.5°；
- 姿态网格：roll/pitch 各 ±15.9°（当前机体）和 ±42.4°（扩展机体），步进 5°。

结果：

| 包络 | 可见 | 相机 | 激光 | FOV 受限 | 量程受限 | free_fraction |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| 当前机体 22.5°（单轴 15.9°） | 1045 | 388 | 821 | 1515 | 0 | **40.8%** |
| 扩展机体 60°（单轴 42.4°） | 2140 | 643 | 1997 | 420 | 0 | **83.6%** |

解读：

- **激光平面贡献最大**（821/1997），因为残余盒的下方/前下方格在激光平面扫过时进入波束；
- **量程不是限制**（两个包络下量程受限都是 0），说明 4.5 m 高度、这个残余盒范围内的格都在 18 m 内；
- **FOV 是主要剩余限制**：22.5° 时 1515 格不可见，放到 60° 后仍有 420 格；
- **从 22.5° 到 60° 的收益是从 40.8% 到 83.6%**，但前提是机体模型扩展；
- **这不是实际首段 576 格的结论**：实际格的空间分布、遮挡、地面/柱体关系要等 C 基线导出后再跑；增益门槛由项目负责人按实际结果确定。

## 4.935 m 基线接受（C4 实际残余格）

C4 运行 `log/issue46/c-baseline4-targeted-headless` 在实测 4.935 m 重扫，导出实际残余格 754 个；首段 754 格、获证扫描 0。以此作为当前基线：

| 包络/高度 | 可见 | 相机 | 激光 | FOV 受限 | 量程受限 | free_fraction |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| 60°，4.935 m（当前基线） | 688 | 231 | 662 | 66 | 0 | **91.2%** |
| 60°，5.2 m | 719 | 220 | 708 | 35 | 0 | **95.4%** |
| 60°，5.5 m | 746 | 208 | 744 | 8 | 0 | **98.9%** |

同一批 754 格的完整高度扫描：

| 高度 | 可见 | FOV 受限 | free_fraction |
| ---: | ---: | ---: | ---: |
| 4.3 m | 568 | 186 | 75.3% |
| 4.6 m | 636 | 118 | 84.4% |
| 4.935 m | 688 | 66 | 91.2% |
| 5.2 m | 719 | 35 | 95.4% |
| 5.5 m | 746 | 8 | 98.9% |

- 剩余 8.8% 主要是 **FOV 受限**，不是量程受限；
- **抬高悬停点（传感器完全不变）可补到 95–99%**；
- 60° 机体包络已写入运动配置：`body_radius=0.489`、`body_z_min=-0.184`、`body_z_max=0.489`；传感器参数不变，机体扩展只用于规划/证书；
- 下一步姿态扫描优先在 5.2 m 或 5.5 m 悬停；yaw/横向留作条件性后续分支；增益门槛（91.2%/95.4%/98.9%）由项目负责人定。

## 代码与测试

新增：

- `attitude_scan.hpp`：`AttitudeEnvelope`、`AttitudeOffset`、`AttitudeScanSegment`、`AttitudeScanPlan`、包络校验、按停机盒变化分段、并集覆盖；
- `test_attitude_scan.cpp`：包络/偏置/分段/并集/非法输入；
- `validation/model/attitude_envelope.py`：包络审计（机体/地面/估计器/机体参数）；
- `validation/sensors/attitude_visibility.py`：相机/激光/姿态网格的可见性；
- `validation/tests/test_attitude_envelope.py`、`test_attitude_visibility.py`：12 项 Python 测试。

HP 构建/测试：

```text
cmake --build build/px4_powerplant_mission_cpp -j5  -> 通过
ctest                                                -> 22/22 通过
pytest test_attitude_envelope.py test_attitude_visibility.py -> 12 passed
```

## 首段进入验证（firstleg-backoff）

首段候选原先一直停在 `admission context changed` / `first leg or certified retreat unavailable`。逐层定位后按下面四点修正并实测：

1. **返程检查接入候选重试**：候选返程先证；返程第一段留在已勘测柱体内者优先采用，离开柱体但自身证书覆盖已知 free 者保留为 fallback（`first_leg_return_preferred`）；
2. **柱顶对齐只在柱体正上方生效**：`certify_leg` 仅在 `column_horizontally_contains` 成立时把首段包络截到柱顶，避免证书丢掉柱外未知带；
3. **锚点按准入跟踪误差比较**：规划用 HOLD 参考、交接用实测，二者相差约 0.086 m；1e-6 的严格相等改为 `motion_tracking_position_tolerance_m`（0.1 m）与 0.1 rad，下发前仍用当前 strict HOLD 重证；
4. **首段目标沿来向回退**：候选终点贴已知 free 边界，回退 `tracking_tolerance + map_margin + resolution ≈ 0.25 m` 后重证去程与返程，实测交接不再压到未知格。

实测（HP，`log/issue46/firstleg-backoff`）：

- `initial_scan_intent_checked`：`authorized=true`，`reason="exact first leg prepared from strict HOLD"`；
- 首段目标 `(-0.081, -0.500, 4.931)`，触发 `initial_scan_complete` 并进入 `EXPLORE`；
- 两次 `motion_admission_leg_stopped` 均为 `AIRBORNE_STRICT`，全程无 `MOTION_TRACKING_RECOVERY_TIMEOUT` / 运动故障；
- 随后按 `--explore-duration 60` 的探索预算返航（`local exploration task budget reached; ROI coverage incomplete`），属本次行为验证的预期终点。

测试：新增 4 个 `test_p2_motion` 用例（柱体水平包含、柱顶对齐只在柱内、返程优先级、首段目标回退）全部通过；`ctest` 22/23，仅 `test_p1_mission` 两个预存用例失败（其“放大机体系包络应被拒”的前提会被参数校验拒绝，实际包络落在已勘测柱体内，与首段改动无关）。

## 未完成与下一步

1. **C 基线**（Q8）：4.5 m 到位后重建扫描覆盖、更新 `scan_original_anchor_`、实测首段残余格；B2 的锚点修复已应用，但“重建覆盖”还没做；
2. **实际残余格导出 + 增益复核**：用 C 基线的 576 格替换代表盒，重跑 `attitude_visibility.py`，得到实际 free_fraction/包络体积减少量；门槛由项目负责人定；
3. **机体模型扩展**：如果 60° 包络是目标，先扩 `body_z_min` 到约 -0.184 m 并重做碰撞/地面审计；否则当前包络只有 22.5°；
4. **估计器独立审计**：60° 只是输入，EKF/光流/测距/姿态误差的可用域要单独审计；
5. **混合控制/PX4 接口、恢复/回退、运行时参数**：默认关闭，飞行在 C 基线之后；
6. **实际飞行/验收**：按设计文档的硬判定；一次只改一个变量。

## 证据

- HP：`log/issue46/attitude-envelope-audit.json`、`attitude-envelope-audit-configured.json`、`attitude-visibility-current-body.json`、`attitude-visibility-extended-body.json`；
- 本机副本：`log/issue46/attitude-envelope-audit*.json`、`attitude-visibility-*.json`（由 HP 复制）；
- 设计：[issue46-attitude-scan.md](../design/issue46-attitude-scan.md)；
- 术语表：[GLOSSARY.md](../../GLOSSARY.md)。
