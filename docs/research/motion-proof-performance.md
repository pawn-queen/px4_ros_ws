# 运动证明与碰撞检查性能：文献与思路调研

调研日期：2026-12-04（Asia/Shanghai）。  
范围：`certified_time()` / `airborne_route_time()` / `validate_plan_boxes()` / `authorize_box()` 这条安全证明链的性能问题，以及未知空间下的安全规划与碰撞检查加速。  
性质：外部文献与工程思路的整理，不代表这些方法已经在本项目中实现或验证；本文不给出改造优先级、预期收益或验收指标。

## 0. 问题背景（只描述现象与源码位置）

当前一次规划的安全证明可以展开为：

```
候选数
× (去程 + 返程)
× 每条腿的安全盒数（motion_intervals_per_leg）
× 盒内体素数
+ retain_blockage() 的额外证明
+ targeted_observation_poses 的逐个证明
+ 带 missing 时对整个盒的完整扫描
```

对应代码：

- `mission_planning.cpp`：`submit_plan()` 把 `PlanningMap`/状态提交给 planner worker；worker 内的 `certified_time()` 调用 `airborne_route_time()`。
- `motion.cpp`：`validate_plan_boxes()` 对每个 `MotionSafetyBox` 调用 `authorize_box()`；`authorize_box()` 逐体素检查 `free/occupied/declared/column`，带 `missing` 时记录 unknown 后继续扫描整个盒，以便发现 occupied 否决。
- `frontier_planner.cpp`：`plan_frontier_detailed()` / `views()` 生成候选视点。
- `prediction_snapshot.cpp`：射线核预测与全窗口 BFS 也会叠加在同一规划周期内。

这类问题的文献归属不是“路径搜索”，而是 **collision checking / safety certification 的计算组织**：如何用层次结构、距离场、延迟评估、停止证书和增量缓存，避免“每个候选都完整证明每个体素”。

## 1. Broad-phase / narrow-phase 与层次化占据

### 1.1 连续碰撞检测综述（broad-phase / narrow-phase）

- 来源：[A Survey of Continuous Collision Detection](https://ieeexplore.ieee.org/abstract/document/9422060)

**方法要点**

- 将碰撞检测分为两个阶段：
  - **broad-phase**：用空间分解（grid、octree、BVH）或 sweep-and-prune，快速找出“可能相交”的对象对；
  - **narrow-phase**：只对可能相交的对象做精确的几何/体素检测。
- 连续碰撞检测（CCD）进一步考虑运动过程，返回首次接触时间、穿透深度等信息，而不是只检查离散采样点。
- 综述覆盖了空间分解、扫描剪枝、智能排序等 broad-phase 技术，以及 narrow-phase 的精确算法。

**与当前问题的关系**

- `authorize_box()` 目前是“对盒内所有体素做 narrow-phase”，没有 broad-phase 的粗筛。
- 如果先对安全盒做粗粒度判断（例如按 brick/octree 节点判断“整块已知/未知/占据”），只有可能含 occupied/unknown 的局部才需要逐体素检查，扫描量会从“盒体积”降到“相交的粗块 + 边界体素”。
- CCD 的“首次接触/扫掠体”思路也可以替代“离散安全盒逐点检查”：安全盒本身就是一种保守的扫掠体近似，但可以进一步用连续检测减少盒的数量和体积。

### 1.2 OctoMap：八叉树层次化占据

- 来源：[OctoMap: An efficient probabilistic 3D mapping framework based on octrees](https://doi.org/10.1007/s10514-012-9321-0)

**方法要点**

- 用八叉树表示 3D 占据；每个节点可以是 free / occupied / unknown，未展开的节点代表整块同质空间。
- 支持射线插入、概率更新、邻居查询、体素/节点遍历。
- 查询“某个体积内是否有 occupied/unknown”时，可以在粗节点层面提前返回，不必下降到每个体素。

**与当前问题的关系**

- 当前地图是 `KeyMap`/哈希体素集合；`authorize_box()` 直接遍历每个 `Key`。
- 八叉树的层次化“整块同质”语义，正好对应“盒内是否可能存在 unknown/occupied”的粗筛：
  - 如果盒覆盖的八叉树节点全是 free/declared，则无需逐体素；
  - 如果某个粗节点含 unknown/occupied，再下降到叶节点。
- 这也解释了为什么“盒体积越大，逐体素检查越贵”：层次结构可以把成本与“边界复杂度”而不是“体积”关联起来。

### 1.3 Voxel hashing：空间哈希

- 来源：[Real-time 3D reconstruction at scale using voxel hashing](https://dl.acm.org/doi/10.1145/2508363.2508374)  
  备选页面：[GBIB 条目](http://gbib.siggraph.org/index.php?detail=Neissner:2013:R3R)

**方法要点**

- 用空间哈希表存储稀疏体素块（voxel block），只在表面附近分配块；空区域不存储。
- 支持 O(1) 平均复杂度的块查找、增量更新和大规模场景。
- 适合“稀疏占据 + 大量空区域”的场景。

**与当前问题的关系**

- 当前 `KeyMap` 是稀疏哈希，查询单个 key 很快；问题在于“遍历整个盒的所有 key”，包括大量本来不存在的空 key。
- 可以引入 **brick/block 级摘要**：每个 brick 记录 `has_occupied/has_unknown/has_declared/free_count`；先查 brick，再只对命中的 brick 做体素遍历。
- 这与 voxel hashing 的“块级稀疏存储”是同一类数据结构思想，不要求改用完整重建系统。

## 2. 距离场（ESDF/TSDF）

### 2.1 Voxblox：增量 ESDF

- 来源：[Voxblox: Incremental 3D Euclidean Signed Distance Fields for on-board MAV planning](https://doi.org/10.1109/IROS.2017.8202315)

**方法要点**

- 从 TSDF 增量构建 ESDF；每个体素存到最近表面的欧氏距离和梯度。
- 支持在线更新、局部重算；规划器可以直接查询“离障碍多远”，用距离/梯度做碰撞代价和可行性判断。

**与当前问题的关系**

- `authorize_box()` 需要知道“盒内是否有 occupied/unknown”；ESDF 可以提供“到最近 occupied 的距离”。
- 如果候选路径/包络到 occupied 的距离大于安全裕度，可以在不逐体素扫描的情况下接受“远离障碍”的部分；只有距离不足的局部才细查。
- 对 unknown 也可以维护“到最近 unknown 的距离”，用于保守判断“是否接近未知边界”。

### 2.2 FIESTA：快速增量欧氏距离场

- 来源：[FIESTA: Fast Incremental Euclidean Distance Fields for Online Motion Planning of Aerial Robots](https://arxiv.org/abs/1903.02144)

**方法要点**

- 针对 ESDF 增量更新瓶颈，提出增量式距离场构建，减少重复计算。
- 面向在线规划，强调更新速度与查询效率。

**与当前问题的关系**

- 当前地图有 `map_revision`/`map_epoch`；每次规划都重新做大量体素/盒检查，缺少“只更新变化区域”的增量结构。
- 增量距离场/增量占据摘要可以把“地图更新后重新证明”的成本限制在变化区域，而不是全图重算。

### 2.3 Voxfield：几何一致的 TSDF/ESDF

- 来源：[Voxfield: Non-Projective Signed Distance Fields for Online Planning and 3D Reconstruction](https://www.research-collection.ethz.ch/bitstream/handle/20.500.11850/605997/Voxfield_IROS2022.pdf)

**方法要点**

- 讨论非投影/投影 signed distance 的几何关系，强调距离场在几何上的一致性。
- 目标是在线规划/重建中提供更可靠的距离查询。

**与当前问题的关系**

- 若引入距离场做快速否决，距离的“保守性”很关键：低估障碍距离会导致错误接受；高估会过度保守。
- Voxfield 对距离定义/误差的讨论，适合用来约束“距离场能否用于安全否决”的边界条件。

### 2.4 EGO-Planner：ESDF-free 梯度规划

- 来源：[EGO-Planner: An ESDF-free Gradient-based Local Planner for Quadrotors](https://arxiv.org/abs/2008.08835)

**方法要点**

- 指出 ESDF 在梯度优化中大量冗余：轨迹只覆盖很小的空间。
- 用“碰撞项直接比较障碍点/轨迹”替代全局 ESDF，减少距离场维护成本。
- 属于“按需查询”而非“全图距离场”的路线。

**与当前问题的关系**

- 与“全图 ESDF”相比，EGO-Planner 的思路更接近“只对候选/包络附近做局部碰撞查询”。
- 对本项目，这意味着不一定需要完整 ESDF：可以先做局部/按需的 occupied/unknown 查询，减少全局维护成本。

## 3. Lazy / Anytime 候选评估

### 3.1 Lazy PRM

- 来源：[Path planning using Lazy PRM](https://doi.org/10.1109/ROBOT.2000.844107)

**方法要点**

- 先构建概率路线图（PRM）的节点/边，但**不立即做碰撞检查**；
- 查询时只验证当前最短路上的边；碰撞则删除该边并重查；
- 把昂贵的碰撞检查延迟到“确实需要”的候选上。

**与当前问题的关系**

- 当前 `certified_time()` 对每个候选立即做完整证明，即使该候选最终不会被选中。
- Lazy 思路对应：
  - 先生成候选并做廉价排序；
  - 只对最有可能被采纳的候选做 `airborne_route_time + validate_plan_boxes`；
  - 失败则回退到下一个候选，而不是一次性证明所有候选。
- 这与“候选 × 去程/返程 × 安全盒”的组合爆炸直接相关。

### 3.2 BIT*：Batch Informed Trees

- 来源：[BIT* (OMPL 文档)](https://docs.ros.org/en/jazzy/p/ompl/generated/classompl_1_1geometric_1_1BITstar.html)  
  早期材料：[BIT* RSS 2014 poster](http://asrl.utias.utoronto.ca/~tdb/bib/gammell_rss14_poster.pdf)

**方法要点**

- 结合图搜索与采样：分批采样，构建隐式随机几何图；
- 用启发式（informed set）优先搜索“可能更优”的区域；
- anytime：先快速得到可行解，再逐步优化；
- 边/候选的碰撞检查按搜索顺序惰性展开。

**与当前问题的关系**

- 当前规划是“先枚举候选，再逐个完整证明”；BIT* 是“按潜在解质量排序，逐步展开，找到可行即停”。
- 对首段/返程这种“只需要一个可行安全候选”的场景，anytime + 启发式排序比“全候选证明”更合适。
- 它也说明：候选生成、排序、碰撞检查应该是一个**按需展开**的循环，而不是三个独立的全量阶段。

## 4. Safe corridor / 轨迹优化

### 4.1 Fast-Planner

- 来源：[Robust and Efficient Quadrotor Trajectory Generation for Fast Autonomous Flight](https://ui.adsabs.harvard.edu/abs/2019arXiv190701531Z/abstract)

**方法要点**

- 前端：动力学路径搜索，得到安全、动力学可行的初始轨迹；
- 后端：B-spline 优化，利用凸包性质处理动态约束；
- 使用距离场梯度提升平滑性和净空；
- 迭代时间调整，保证动力学可行且不过度保守。

**与当前问题的关系**

- 当前安全盒是“逐段离散包络 + 逐体素证明”；Fast-Planner 的思路是“先在自由空间中找到可行轨迹/走廊，再用距离场优化净空”。
- 对已观测/声明区域，可以把“逐体素证明”转化为“走廊/凸包约束 + 距离检查”，减少盒内扫描。
- 对 unknown 区域仍需保守处理（见 FASTER/PMP）。

### 4.2 EGO-Planner

- 来源：[EGO-Planner: An ESDF-free Gradient-based Local Planner for Quadrotors](https://arxiv.org/abs/2008.08835)

**方法要点**

- 用碰撞项直接比较障碍点与轨迹，避免维护全局 ESDF；
- 梯度优化局部轨迹，强调实时性；
- 对局部空间做按需碰撞评估。

**与当前问题的关系**

- 再次说明“全局距离场/全局体素扫描”不一定必要；可以只对候选轨迹附近的局部空间做碰撞查询。
- 对 `authorize_box()` 的启示是：先确定“候选轨迹/包络附近真正需要检查的局部”，而不是无条件遍历整个盒。

## 5. Stop-based / partial planning / reachability

### 5.1 FASTER：未知环境中的快速安全轨迹

- 来源：[FASTER: Fast and Safe Trajectory Planner for Navigation in Unknown Environments](https://ieeexplore.ieee.org/abstract/document/9592663)

**方法要点**

- 在未知环境中，不要求“整条未来轨迹都已证明 free”，而是保证存在**安全停止条件**；
- 用轨迹优化 + 停止条件处理未知空间，避免因大量 unknown 导致过度保守/低速；
- 随新观测更新，重新规划。

**与当前问题的关系**

- 当前 `authorize_box()` 试图证明整段停止/撤回包络；FASTER 的思路是“证明到下一个安全停止点”，把未知留到后续观测。
- 这与“UNKNOWN_MOTION_ENVELOPE 大量拒绝”直接相关：不是所有 unknown 都必须一次性证明，可以把证明范围缩到“当前段 + 安全停止”。

### 5.2 FaSTrack / DeepReach：跟踪误差下的可达集安全

- 来源：[Parameterized Fast and Safe Tracking (FaSTrack) using DeepReach](https://ar5iv.labs.arxiv.org/html/2404.07431)

**方法要点**

- 将规划器与跟踪器分离：离线计算跟踪误差的可达集/价值函数；
- 规划器使用“膨胀障碍/安全裕度”保证真实系统在跟踪误差下仍安全；
- 用 Hamilton-Jacobi reachability 或学习近似降低在线计算。

**与当前问题的关系**

- 当前已有 tracking certificate（位置容差 + 2σ）、停止包络、反应预算；这些是“在线膨胀”的近似。
- FaSTrack 的启示：跟踪误差的安全裕度可以**离线预计算/参数化**，而不是每个候选都重新做保守膨胀和逐体素证明。
- 这可以把“安全证书”从“每次规划重算”变成“预计算边界 + 在线查表/查集”。

### 5.3 Partial Motion Planning（PMP）

- 来源：[Partial Motion Planning Framework for Reactive Planning Within Dynamic Environments](https://hal.science/inria-00182043v1)

**方法要点**

- 实时约束下，规划器只计算“到当前时间预算为止”的部分轨迹；
- 返回当前最优的部分运动，并保证存在安全停止；
- 下次迭代继续规划，而不是一次算完整条路径。

**与当前问题的关系**

- 当前一次规划要覆盖完整候选路线（去程+返程），时间预算大；PMP 允许“先算一段、保证能停、下一周期继续”。
- 对首段/返程，PMP 与 FASTER 的 stop condition 是同一类思路：**部分证明 + 安全停止**，而不是全量证明。

### 5.4 Inevitable Collision States（ICS）

- 来源：[Lane-based safety assessment of road scenes using Inevitable Collision States](https://ieeexplore.ieee.org/document/6232145)

**方法要点**

- ICS：无论采取什么未来动作，都不可避免会碰撞的状态；
- 用 ICS 判断“当前/候选状态是否已经注定不安全”，从而提前拒绝，而不是继续搜索；
- 可用于安全评估和部分轨迹筛选。

**与当前问题的关系**

- 当前 `authorize_box()` 的 unknown 检查是一种“保守 ICS 近似”：包络内有 unknown 就拒绝。
- ICS 的启示：可以更早地判定“这个候选已经不可能安全”，避免对整盒做完整扫描；也可以把“安全停止点”作为 ICS 边界。

## 6. 连续碰撞检测与扫掠体

- 来源：[A Survey of Continuous Collision Detection](https://ieeexplore.ieee.org/abstract/document/9422060)

**方法要点**

- 连续碰撞检测关注运动过程中的首次接触，而不是离散时刻；
- broad-phase 用空间分解/sweep-and-prune 找到可能接触的对象对；
- narrow-phase 计算精确接触/穿透。

**与当前问题的关系**

- 安全盒本质上是“离散化的扫掠体近似”；盒数量 × 盒体积是当前成本来源。
- 连续检测/扫掠体可以：
  - 减少安全盒数量（用连续时间区间代替多个离散盒）；
  - 用 broad-phase 只检查可能接触的局部；
  - 对停止/撤回包络做解析扫掠，而不是逐体素枚举。

## 7. 增量、缓存与并行

### 7.1 增量地图/距离场

- FIESTA（[arXiv](https://arxiv.org/abs/1903.02144)）和 Voxblox（[DOI](https://doi.org/10.1109/IROS.2017.8202315)）都强调增量更新：地图变化后只重算受影响区域。
- 当前 `map_revision`/`map_epoch` 已经提供了缓存键；可以把 `authorize_box()` 的结果、unknown key 集合、候选证明结果按 revision 缓存。

### 7.2 空间哈希/块级缓存

- Voxel hashing（[ACM](https://dl.acm.org/doi/10.1145/2508363.2508374)）的块级稀疏结构适合缓存“粗块是否含 unknown/occupied”。
- 对重复出现的包络/候选（首段重试、返程重试），块级缓存可以避免重复全盒扫描。

### 7.3 批处理/并行

- CCD 综述中的 broad-phase 排序/剪枝、GPU/并行碰撞检查，适合在候选数量大时批量处理。
- 对本项目，注意保持确定性排序：并行只用于“候选粗筛/局部检查”，最终采纳顺序仍需稳定。

## 8. 相关：受限视场与预测（背景文献）

这些不是运动证明性能的直接文献，但和“为什么 unknown 会大量出现、为什么要主动观测/预测”相关，列出供对照。

- Bircher et al., *Receding Horizon "Next-best-view" Planner for 3D Exploration*, ICRA 2016 — [DOI](https://doi.org/10.1109/ICRA.2016.7487288)
- Witting et al., *History-Aware Autonomous Exploration in Confined Environments Using MAVs*, IROS 2018 — 受限 FOV 深度传感器的 NBV — [IEEE](https://ieeexplore.ieee.org/abstract/document/8594502)
- *Efficient Autonomous UAV Exploration Framework With Limited FOV Sensors*, IEEE IoT 2024 — [IEEE](https://ieeexplore.ieee.org/document/10693573)
- Vutetakis & Xiao, *Active perception network for non-myopic online exploration and visual surface coverage*, IJRR 2025 — [DOI](https://doi.org/10.1177/02783649241264577)
- Ma & Karaman, *Sparse-to-Dense: Depth Prediction from Sparse Depth Samples and a Single Image*, ICRA 2018 — [arXiv](https://arxiv.org/abs/1709.07492) / [DOI](https://doi.org/10.1109/ICRA.2018.8460184)
- Qiu et al., *DeepLiDAR: Deep Surface Normal Guided Depth Prediction for Outdoor Scene from Sparse LiDAR Data and Single Color Image*, CVPR 2019 — [arXiv](https://arxiv.org/abs/1812.00488)
- *SASDC: Semantic-Assisted Self-Supervised Depth Completion with Stereo Camera and Single-Line LiDAR* — [IEEE](https://ieeexplore.ieee.org/abstract/document/11634027)

## 9. 概念性归纳（不构成改造顺序或收益承诺）

这些文献的共同点不是“某个更快的循环”，而是**把安全证明从“全量、逐体素、每候选”改成“分层、按需、可停止、可缓存”**：

- **分层**：broad-phase/brick/octree 先排除同质区域，narrow-phase 只查边界；
- **按需**：Lazy PRM/BIT* 先排序候选，只对最可能被采纳的候选做完整证明；
- **可停止**：FASTER/PMP/ICS 证明到安全停止点，而不是证明整条未来包络；
- **可缓存**：FIESTA/Voxblox/voxel hashing 的增量结构，把地图 revision 作为缓存边界；
- **连续化**：CCD/扫掠体减少离散安全盒的数量和体积；
- **距离化**：ESDF/距离场把“逐体素是否 free”转化为“到最近障碍/未知的距离”。

当前实现中的 `authorize_box()` 是典型的“全量 narrow-phase”；`missing` 分支的整盒扫描则是“为了 occupied 否决而放弃 unknown 提前返回”。文献中的做法都指向：**把 unknown 收集与 occupied 否决拆成两个可独立加速的查询，并用粗粒度结构先缩小范围**。

## 参考链接汇总

| 主题 | 文献/页面 | 链接 |
|---|---|---|
| CCD / broad-phase / narrow-phase | A Survey of Continuous Collision Detection | https://ieeexplore.ieee.org/abstract/document/9422060 |
| 层次化占据 | OctoMap | https://doi.org/10.1007/s10514-012-9321-0 |
| 空间哈希体素 | Voxel hashing | https://dl.acm.org/doi/10.1145/2508363.2508374 |
| 增量 ESDF | Voxblox | https://doi.org/10.1109/IROS.2017.8202315 |
| 快速增量 ESDF | FIESTA | https://arxiv.org/abs/1903.02144 |
| 几何一致距离场 | Voxfield | https://www.research-collection.ethz.ch/bitstream/handle/20.500.11850/605997/Voxfield_IROS2022.pdf |
| ESDF-free 局部规划 | EGO-Planner | https://arxiv.org/abs/2008.08835 |
| 快速轨迹生成 | Fast-Planner | https://ui.adsabs.harvard.edu/abs/2019arXiv190701531Z/abstract |
| Lazy 碰撞检查 | Lazy PRM | https://doi.org/10.1109/ROBOT.2000.844107 |
| Anytime 最优规划 | BIT* | https://docs.ros.org/en/jazzy/p/ompl/generated/classompl_1_1geometric_1_1BITstar.html |
| 未知空间安全轨迹 | FASTER | https://ieeexplore.ieee.org/abstract/document/9592663 |
| 跟踪误差可达集 | FaSTrack / DeepReach | https://ar5iv.labs.arxiv.org/html/2404.07431 |
| 部分运动规划 | Partial Motion Planning | https://hal.science/inria-00182043v1 |
| 必然碰撞状态 | ICS safety assessment | https://ieeexplore.ieee.org/document/6232145 |
| NBV / 受限 FOV | Bircher et al. 2016 | https://doi.org/10.1109/ICRA.2016.7487288 |
| 受限 FOV 探索 | Witting et al. 2018 | https://ieeexplore.ieee.org/abstract/document/8594502 |
| 受限 FOV 探索框架 | Efficient UAV Exploration (2024) | https://ieeexplore.ieee.org/document/10693573 |
| 主动感知网络 | APN (IJRR 2025) | https://doi.org/10.1177/02783649241264577 |
| 稀疏深度补全 | Sparse-to-Dense | https://arxiv.org/abs/1709.07492 |
| LiDAR-图像深度补全 | DeepLiDAR | https://arxiv.org/abs/1812.00488 |
| 单线 LiDAR 深度补全 | SASDC | https://ieeexplore.ieee.org/abstract/document/11634027 |
