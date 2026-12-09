# 首段 UNKNOWN_MOTION_ENVELOPE 与安全离场：文献调研

调研日期：2026-12-04（Asia/Shanghai）。  
范围：首段离场（initial departure）在未知空间中被 `UNKNOWN_MOTION_ENVELOPE` 拒绝的问题，以及“安全集/备份控制/回退轨迹/安全停止/可证安全”方向的外部文献。  
性质：文献与问题背景整理，不给出改造顺序、预期收益或验收方案；本文不声称这些方法已经在本项目中实现。

## 1. 问题背景

### 1.1 首段在代码中的位置

首段不是普通巡航腿。相关调用链位于 `src/px4_powerplant_mission_cpp/src/mission_planning.cpp` 的规划 worker：

1. `plan_frontier_detailed()` 生成候选视点/路线；
2. 对每个候选构造首段离场点：

```cpp
departure = first_leg_departure_goal(start, approach.goal, backoff, resolution)
```

`backoff` 通常由跟踪位置容差、地图 margin 和一个体素分辨率组成，使离场点保持在已知 free 边界以内。

3. 对每个候选同时证明去程和返程：

```cpp
outbound = certified_time({start, *departure}, ...);
home_path = plan_known_free_path(map, *departure, home, ...);
back = certified_time(home_path, ...);
```

4. 两段都必须有安全证书：
   - 去程失败 → `outbound certificate unavailable`；
   - 返程失败 → `return certificate unavailable`；
   - 返程离开已勘测柱体 → `return leaves surveyed column`；
   - 预算不足 → `outbound and return over remaining budget`；
   - 离场点太短无法后撤 → `first leg too short to back off`。

5. `certified_time()` → `airborne_route_time()` → `validate_plan_boxes()` → `authorize_box()`。`authorize_box()` 对每个 `MotionSafetyBox` 的体素检查 `observed free / swept column / declared safe region / ground support`；任一格都不满足时返回 `UNKNOWN_MOTION_ENVELOPE`。

### 1.2 首段为什么特殊

- 首段从严格 HOLD 的悬停点出发，起点是起飞柱体这一唯一已证安全集；
- 首段必须同时证明“能出去”和“能回来”，不是只证明向前的一段；
- 离场点被刻意压在 known-free 边界内，停止包络/撤回尾部很容易越过边界进入 unknown；
- 返程路径通常比去程长，安全盒更多，更容易穿过 unknown；
- 初扫覆盖率有限（实际运行中常见约 0.22），柱体外仍有大量 unknown；
- 单线雷达 + 窄视场相机存在遮挡/背面/上下盲区；
- 没有声明安全区时，柱体外没有额外的“声明 free”证据。

因此，首段的拒绝不是“找不到几何路径”，而是“从唯一安全集离场且必须能返回”这一安全定义下，去程/返程/停止包络中的 unknown 使双证书无法成立。

### 1.3 计数语义

运行日志中的首段 `UNKNOWN_MOTION_ENVELOPE` 计数（例如 9365 次去程、8528 次返程）是 `admission_rejections` 一类计数在多个候选/多次证明上的累计值：

- 不是 9365 个不同计划；
- 一个候选可以同时贡献去程、返程、首段、撤回、预算等多个失败计数；
- 初扫的定向观测位姿、局部前缀、`retain_blockage()` 额外证明都会增加候选数量；
- 去程和返程计数不同，反映两段的安全盒数量、路径长度和 unknown 分布不同。

### 1.4 与文献的对应关系（非结论）

首段问题可以拆成四个可分别检索的子问题：

1. **离场安全**：从唯一安全集出发，何时允许离开、必须保留什么备份；
2. **双轨迹/回退**：去程与返程/应急轨迹如何同时认证；
3. **未知空间的安全停止/部分规划**：是否必须证明完整未知包络，还是证明到安全停止点；
4. **候选/碰撞检查性能**：首段候选多、证明重，如何减少重复证明。

下面按统一结构整理对应文献。

## 2. 安全离场与起飞到降落

### 2.1 High Performance and Safe Flight of Full-Scale Helicopters from Takeoff to Landing with an Ensemble of Planners

- 作者/出处：Brian MacAllister, Sankalp Arora, Daniel Althoff, Sebastian Scherer；Journal of Field Robotics, 2020。
- 链接：https://doi.org/10.1002/rob.21906
- 问题设定：全尺寸直升机的安全飞行需要覆盖从起飞、巡航到降落的完整过程；单一规划器难以同时满足不同阶段的动力学、障碍和安全约束。
- 方法要点：将问题分解为多个受限子问题，由不同规划器模块级联/组合；每个模块负责一个阶段或一类约束，最终形成从起飞到降落的安全轨迹。
- 与首段 UNKNOWN 的对应：论文把起飞/离场视为独立阶段，而不是普通巡航的一段；这与本项目首段需要严格 HOLD、柱体约束和可返回证书的情况一致。其“分阶段、组合规划器”的结构可用于理解首段为什么要单独建模。
- 适用边界/备注：面向全尺寸直升机，动力学和安全约束与本项目多旋翼不同；论文不直接处理“unknown 体素 + 停止包络”的逐体素证书问题。

### 2.2 Space and time joint optimization for vertical takeoff and landing aircraft in dense obstacles and interference environments

- 作者/出处：Liben Yang, Yu Li, Jianwen Tian, Dong Wang；Systems Science & Control Engineering, 2024。
- 链接：https://doi.org/10.1080/21642583.2024.2347894
- 问题设定：垂直起降飞行器在密集障碍和干扰环境中的起飞/降落，需要同时处理空间约束与时间约束。
- 方法要点：对起降阶段做空间-时间联合优化，在障碍密集、近地/近障碍条件下生成可行轨迹。
- 与首段 UNKNOWN 的对应：首段发生在近地/柱体边界附近，停止包络、地面支撑和障碍约束更强；论文说明起降阶段需要专门处理，而不是套用巡航规划。
- 适用边界/备注：优化方法假设环境/障碍模型可表达；本项目首段的核心是未知体素证据，不是连续优化本身。

### 2.3 Urban low-altitude UAV path planning by fusing an enhanced A* algorithm with an adaptive artificial potential field method

- 作者/出处：Scientific Reports, 2026。
- 链接：https://www.nature.com/articles/s41598-026-45160-6
- 问题设定：城市低空多旋翼的完整任务包含起飞、巡航和降落，存在密集障碍和复杂动态环境。
- 方法要点：将任务分为多阶段，用子目标推进；采用双半径安全模型、三维运动学约束和增强 A* + 自适应势场。
- 与首段 UNKNOWN 的对应：多阶段子目标 + 安全半径的思路，对应首段“离场点后撤 + 停止包络”的建模方式；可作为“首段单独设置安全约束”的旁证。
- 适用边界/备注：属于工程化路径规划，不提供严格的安全证书；对 unknown 的处理不如 stop-based/可达集方法严格。

## 3. 安全集与备份控制器

### 3.1 A Scalable Safety Critical Control Framework for Nonlinear Systems

- 作者/出处：IEEE 2020（安全关键控制框架）。
- 链接：https://ieeexplore.ieee.org/document/9199824
- 问题设定：为非线性系统提供可扩展的安全保证，避免在线计算巨大的控制不变集。
- 方法要点：使用备份控制律（backup control law）将系统引导到前向不变的安全集；只要备份律能稳定/保持在安全集内，就可以用集合不变性条件做安全认证；通过闭环传播备份轨迹来评估安全性。
- 与首段 UNKNOWN 的对应：首段的返程证书本质上是一个离散的备份控制律：从离场点回到 home/柱体。论文给出了更一般的表述——“只有存在能回到安全集的备份控制器时，才允许离开安全集”。对应到本项目，起飞柱体是安全集，`home_path + back certificate` 是备份路径；缺少备份证书时不应离场。
- 适用边界/备注：连续控制/集合不变性设定；本项目的“备份”是离散路径 + 运动证书，不是连续控制律，但安全集/备份的结构可以类比。

### 3.2 A Scalable Controlled Set Invariance Framework with Practical Safety Guarantees

- 作者/出处：Thomas Gurriet, Mark Mote, Andrew Singletary, Eric Feron, Aaron D. Ames；CDC 2019。
- 链接：https://doi.org/10.1109/CDC40024.2019.9030159
- 问题设定：传统安全认证需要计算大规模控制不变集，计算量限制实际应用。
- 方法要点：用 barrier function 形式替代大规模集合计算；通过“找控制器 + 验证集合不变性”而不是显式计算巨大安全集；目标是让认证在实际系统上可计算。
- 与首段 UNKNOWN 的对应：首段的柱体/声明区可以视为已知安全集；论文把“安全集 + 备份控制器”作为认证对象，而不是对每个候选轨迹做全量体素证明。其结构对应“首段认证从逐盒扫描提升为安全集/备份证书”的理论方向。
- 适用边界/备注：需要系统动力学模型；本项目的安全认证还涉及体素地图、unknown 和离散安全盒。

### 3.3 Generalizations of Backup Control Barrier Functions

- 作者/出处：arXiv 2603.18450（bCBF 扩展）。
- 链接：https://ar5iv.labs.arxiv.org/html/2603.18450
- 问题设定：输入受限非线性系统的安全保证；标准 bCBF 使用同一备份控制器做集合扩展和认证，可能过于保守。
- 方法要点：用预验证的备份控制器把轨迹传播到前向不变备份集；讨论展开与自适应；通过闭环传播构造/扩展安全集。
- 与首段 UNKNOWN 的对应：首段在严格 HOLD 下出发，速度/输入受限；bCBF 的“输入受限 + 备份控制 + 备份集”与首段“柱体安全集 + 返程路径”结构接近。其核心是用备份轨迹闭环认证，而不是对未知空间做全量静态证明。
- 适用边界/备注：连续时间控制；本项目的备份是路径级证书，需要离散化适配。

## 4. 应急/回退轨迹

### 4.1 Occlusion-Aware Contingency Safety-Critical Planning for Autonomous Driving

- 作者/出处：arXiv 2502.06359。
- 链接：https://arxiv.org/abs/2502.06359
- 问题设定：动态、遮挡环境中的安全驾驶，需要在实时约束下处理未知/遮挡区域。
- 方法要点：同时优化名义轨迹和回退轨迹；用可达集评估遮挡区域风险；用时空 barrier 约束限制碰撞；滚动时域更新。
- 与首段 UNKNOWN 的对应：首段的“去程 + 返程”就是名义 + 回退双轨迹；论文强调回退轨迹必须与名义轨迹一起被认证，这正是 `outbound + back` 双证书的结构；遮挡感知/可达集评估对应 unknown 边界和停止包络的保守处理。
- 适用边界/备注：面向自动驾驶/动态障碍；本项目是静态体素地图 + 多旋翼运动证书，但“双轨迹认证”的结构一致。

### 4.2 In-Flight Contingency Management / Safe Landing Zone 相关专利

- 出处：US11315432（UAV contingency landing / safe landing zones）。
- 链接：https://patentimages.storage.googleapis.com/00/d0/0d/ebf77c45d63bfd/US11315432.pdf
- 问题设定：无人机在应急场景下需要选择安全着陆区（SLZ），并比较不同应急方案的风险。
- 方法要点：对候选着陆区计算风险值；同时计算“立即着陆”的风险；选择风险更低的方案；强调 contingency 决策。
- 与首段 UNKNOWN 的对应：首段返程证书失败时，需要决定继续找路、回退还是原地降落；专利的“比较回退方案风险”对应本项目 return/land/hold 的决策问题；它把回退方案作为一等公民，而不是首段失败后的临时补救。
- 适用边界/备注：专利层面，缺少公开的严格安全性证明；适合作为应急决策结构的参考。

## 5. 未知空间中的安全停止与部分规划

### 5.1 FASTER: Fast and Safe Trajectory Planner for Navigation in Unknown Environments

- 作者/出处：IEEE 2021。
- 链接：https://ieeexplore.ieee.org/abstract/document/9592663
- 问题设定：高速飞行器在未知环境中需要在获得新观测时快速反应，同时保证安全。
- 方法要点：不要求整条未来轨迹都已证明 free；通过安全停止条件（stop condition）保证未知空间中的安全；随新观测更新重新规划。
- 与首段 UNKNOWN 的对应：首段当前试图证明“去程 + 返程 + 停止/撤回”的完整包络；FASTER 的思路是“证明到下一个安全停止点”，把未知留给后续观测。这直接对应首段 UNKNOWN 的根源——不必一次性证明所有 unknown，只需保证能安全停/回。
- 适用边界/备注：面向高速动态飞行；本项目首段速度低，但“stop condition + 局部证明”的结构适用。

### 5.2 Partial Motion Planning Framework for Reactive Planning Within Dynamic Environments

- 作者/出处：HAL/inria-00182043（2005/2007）。
- 链接：https://hal.science/inria-00182043v1
- 问题设定：动态环境下实时约束强，规划器只有有限时间计算运动。
- 方法要点：只计算“到当前时间预算为止”的部分轨迹；返回当前最优的部分运动，并保证存在安全停止；下一周期继续规划。
- 与首段 UNKNOWN 的对应：首段可以被视为“部分离场 + 安全停止/返回”，而不是完整去程+返程；论文说明部分证明 + 安全停止在实时约束下是合理的。对应本项目可把首段证明范围缩小到“当前段 + 可停/可回点”。
- 适用边界/备注：动态环境设定；本项目是静态未知地图，但“部分规划 + 安全停止”的思想一致。

### 5.3 Inevitable Collision States (ICS)

- 作者/出处：IEEE 6232145（Lane-based safety assessment using ICS）。
- 链接：https://ieeexplore.ieee.org/document/6232145
- 问题设定：判断一个状态是否无论采取什么未来动作都不可避免碰撞。
- 方法要点：定义 ICS 并用于部分轨迹的安全评估；提前拒绝已经注定不安全的状态，而不是继续搜索。
- 与首段 UNKNOWN 的对应：首段的 unknown 检查可以看作一种保守的 ICS 近似：包络内有 unknown 就拒绝。ICS 的启示是先判定“是否存在安全逃逸/停止”，而不是对每个体素做完整证明；对首段，如果不存在可返回/可停止的逃逸，就应直接拒绝，而不是继续枚举候选。
- 适用边界/备注：ICS 通常需要未来运动模型/可达集；本项目可用停止/返程证书作为离散近似。

### 5.4 SANDO: Safe Autonomous Trajectory Planning for Dynamic Unknown Environments

- 作者/出处：Kota Kondo, Jesus Tordesillas, Jonathan P. How；arXiv 2604.07599（IEEE T-RO 相关工作）。
- 链接：https://arxiv.org/abs/2604.07599  
  背景报道：https://news.mit.edu/2022/autonomous-uncertainty-charting-course-0519
- 问题设定：未知、有动态障碍的环境中，规划器需要给出碰撞避免的数学保证，而不仅是“低碰撞概率”。
- 方法要点：构造时间敏感安全走廊（time-sensitive safety corridor）；只需要障碍物速度上界；通过滚动重规划保持安全；在未知空间中持续生成可证安全的轨迹。
- 与首段 UNKNOWN 的对应：首段是“未知环境 + 有限观测 + 安全保证”的典型场景；SANDO 的时间敏感安全走廊/速度上界可以类比首段的停止包络/撤回轨迹；其“用安全走廊/速度边界替代全量体素证明”的思想与首段 UNKNOWN 问题相关。
- 适用边界/备注：面向动态障碍；本项目是静态 unknown 体素，但“安全走廊 + 速度/停止边界”的结构可借鉴。

## 6. 跟踪误差与不确定性

### 6.1 Parameterized Fast and Safe Tracking (FaSTrack) using DeepReach

- 作者/出处：arXiv 2404.07431。
- 链接：https://ar5iv.labs.arxiv.org/html/2404.07431
- 问题设定：规划器与跟踪器分离时，真实跟踪误差可能使规划轨迹不安全。
- 方法要点：离线计算跟踪误差的可达集/价值函数；规划器使用膨胀障碍/安全裕度；用 DeepReach 参数化降低在线计算。
- 与首段 UNKNOWN 的对应：首段有 tracking certificate（位置容差 + 2σ）和安全盒膨胀；FaSTrack 说明这些裕度可以离线预计算/参数化，而不是每个候选在线重算；首段低速/起飞阶段跟踪误差占比更大，预计算安全集尤其相关。
- 适用边界/备注：需要动力学模型和离线可达集计算；本项目已有在线跟踪证书，但尚未离线预计算。

### 6.2 Chance-Constrained MPPI under State and Dynamic Object Prediction Uncertainty

- 作者/出处：arXiv 2605.28330。
- 链接：https://arxiv.org/abs/2605.28330
- 问题设定：定位/预测不确定性下的碰撞风险约束。
- 方法要点：显式建模定位不确定性（Unscented Transform）和动态障碍预测不确定性；用机会约束限制碰撞概率；强调不确定性校准。
- 与首段 UNKNOWN 的对应：首段处于起飞/低速、定位不确定性相对较大的阶段；论文提示首段证书应显式考虑定位不确定性，而不是只用固定 margin；不确定性膨胀会改变 unknown/occupied 的判定边界。
- 适用边界/备注：动态环境/MPPI 控制；本项目是静态地图 + 安全盒，但不确定性建模思路可类比。

## 7. 候选评估与碰撞检查性能

### 7.1 Path planning using Lazy PRM

- 作者/出处：Robert Bohlin, Lydia E. Kavraki；ICRA 2000。
- 链接：https://doi.org/10.1109/ROBOT.2000.844107
- 问题设定：PRM 的碰撞检查昂贵，构建完整无碰路线图成本高。
- 方法要点：先构建节点/边但不立即做碰撞检查；查询时只验证当前最短路上的边；碰撞则删除该边并重查。
- 与首段 UNKNOWN 的对应：首段对每个候选立即做完整去程/返程证书，即使候选最终不会被采纳；Lazy PRM 对应“先排序候选，只对最可能被采纳的候选做完整证明”。
- 适用边界/备注：概率路线图设定；本项目是确定性候选 + 安全盒证书，但惰性评估思想适用。

### 7.2 BIT*: Batch Informed Trees

- 作者/出处：Jonathan D. Gammell et al.；OMPL 文档/RSS 2014。
- 链接：https://docs.ros.org/en/jazzy/p/ompl/generated/classompl_1_1geometric_1_1BITstar.html
- 问题设定：采样规划中，边/候选的碰撞检查代价高，需要 anytime 最优。
- 方法要点：分批采样，构建隐式随机几何图；用启发式优先搜索可能更优区域；边检查按搜索顺序惰性展开；先快速得到可行解再优化。
- 与首段 UNKNOWN 的对应：首段需要“一个可行安全离场”，而不是证明所有候选；BIT* 的“按潜在解质量排序、逐步展开、找到可行即停”对应首段的候选评估方式。
- 适用边界/备注：采样/最优规划设定；本项目是前沿候选 + 安全证书，但 anytime/惰性思想可类比。

### 7.3 OctoMap / Continuous Collision Detection 综述

- OctoMap：https://doi.org/10.1007/s10514-012-9321-0
- CCD 综述：https://ieeexplore.ieee.org/abstract/document/9422060
- 问题设定：大规模 3D 占据/碰撞检查中，逐体素/逐对象检查成本高。
- 方法要点：
  - OctoMap：八叉树层次化占据，粗节点可表示整块 free/occupied/unknown；
  - CCD 综述：broad-phase（空间分解、sweep-and-prune）先找可能相交对象，narrow-phase 再做精确检查。
- 与首段 UNKNOWN 的对应：`authorize_box()` 目前是“全盒 narrow-phase”；层次化 broad-phase 可以把“盒内是否有 unknown/occupied”变成粗块查询，减少逐体素扫描；带 `missing` 时整盒扫描找 occupied 否决，也适合拆成 unknown 收集与 occupied broad-phase 两个查询。
- 适用边界/备注：数据结构/碰撞检测层面；不改变安全语义，只改变检查组织。

## 8. 减少 unknown：主动感知与受限视场

### 8.1 Receding Horizon “Next-best-view” Planner for 3D Exploration

- 作者/出处：Andreas Bircher, Mina Kamel, Kostas Alexis, et al.；ICRA 2016。
- 链接：https://doi.org/10.1109/ICRA.2016.7487288
- 问题设定：3D 探索中，下一个最佳视点决定未知空间的观测效率。
- 方法要点：滚动时域 NBV；采样候选视点，用信息增益/路径代价选点；持续探索未知空间。
- 与首段 UNKNOWN 的对应：首段 unknown 的根源之一是初扫覆盖不足；NBV 对应“用下一个视点把关键 unknown 变成 observed free”，减少首段证书中的 unknown。
- 适用边界/备注：通常假设较完整的 3D 感知；本项目是单线雷达/窄视场相机，需要适配可见性模型。

### 8.2 History-Aware Autonomous Exploration in Confined Environments Using MAVs

- 作者/出处：Witting et al.；IROS 2018。
- 链接：https://ieeexplore.ieee.org/abstract/document/8594502
- 问题设定：受限 FOV 深度传感器在狭窄空间中的探索容易重复/遗漏。
- 方法要点：基于 NBV 的 3D 探索，利用历史信息避免重复；针对受限视场设计候选采样。
- 与首段 UNKNOWN 的对应：首段发生在受限视场、柱体边界附近；论文的“受限 FOV + 历史感知 + NBV”对应首段定向扫描/多视角观测，而不是盲目加大倾角。
- 适用边界/备注：深度传感器设定；本项目还有单线雷达和相机，需要多传感器可见性建模。

### 8.3 Efficient Autonomous UAV Exploration Framework With Limited FOV Sensors

- 作者/出处：IEEE IoT Journal 2024。
- 链接：https://ieeexplore.ieee.org/document/10693573
- 问题设定：受限 FOV 传感器下的自主探索效率。
- 方法要点：受限 FOV 的 frontier/viewpoint 生成、全局覆盖和主动感知轨迹。
- 与首段 UNKNOWN 的对应：首段候选/观测受视场限制；该框架的 viewpoint 生成与覆盖策略对应“先看关键 unknown，再离场”。
- 适用边界/备注：探索框架层面；不直接处理安全证书/停止包络。

### 8.4 Active perception network for non-myopic online exploration and visual surface coverage

- 作者/出处：Vutetakis & Xiao；IJRR 2025。
- 链接：https://doi.org/10.1177/02783649241264577
- 问题设定：在线探索与视觉表面覆盖需要非短视的视点规划。
- 方法要点：层次化感知路网，同时优化探索和表面覆盖；主动感知。
- 与首段 UNKNOWN 的对应：首段不只需要“看见 unknown”，还要为后续巡检保留表面覆盖；论文的“探索 + 覆盖联合”对应首段观测目标的多目标性。
- 适用边界/备注：视觉表面覆盖设定；本项目首段以安全离场为主，覆盖是次级目标。

## 9. 文献索引

| 方向 | 文献 | 链接 |
|---|---|---|
| 起飞到降落组合规划 | MacAllister et al. 2020 | https://doi.org/10.1002/rob.21906 |
| 密集障碍起降优化 | Yang et al. 2024 | https://doi.org/10.1080/21642583.2024.2347894 |
| 多阶段低空路径 | A*-APF, Sci Rep 2026 | https://www.nature.com/articles/s41598-026-45160-6 |
| 安全集/备份控制 | Scalable Safety Critical Control | https://ieeexplore.ieee.org/document/9199824 |
| 控制集不变性 | Gurriet et al., CDC 2019 | https://doi.org/10.1109/CDC40024.2019.9030159 |
| 备份 CBF | bCBF generalizations | https://ar5iv.labs.arxiv.org/html/2603.18450 |
| 应急/回退双轨迹 | Occlusion-Aware Contingency Planning | https://arxiv.org/abs/2502.06359 |
| 应急着陆区 | US11315432 | https://patentimages.storage.googleapis.com/00/d0/0d/ebf77c45d63bfd/US11315432.pdf |
| 未知空间安全停止 | FASTER | https://ieeexplore.ieee.org/abstract/document/9592663 |
| 部分运动规划 | PMP | https://hal.science/inria-00182043v1 |
| 必然碰撞状态 | ICS | https://ieeexplore.ieee.org/document/6232145 |
| 未知动态环境可证安全 | SANDO | https://arxiv.org/abs/2604.07599 |
| 跟踪误差可达集 | FaSTrack/DeepReach | https://ar5iv.labs.arxiv.org/html/2404.07431 |
| 不确定性机会约束 | Chance-Constrained MPPI | https://arxiv.org/abs/2605.28330 |
| 惰性碰撞检查 | Lazy PRM | https://doi.org/10.1109/ROBOT.2000.844107 |
| Anytime 规划 | BIT* | https://docs.ros.org/en/jazzy/p/ompl/generated/classompl_1_1geometric_1_1BITstar.html |
| 层次化占据 | OctoMap | https://doi.org/10.1007/s10514-012-9321-0 |
| 连续碰撞检测 | CCD survey | https://ieeexplore.ieee.org/abstract/document/9422060 |
| NBV 探索 | Bircher et al. 2016 | https://doi.org/10.1109/ICRA.2016.7487288 |
| 受限 FOV 探索 | Witting et al. 2018 | https://ieeexplore.ieee.org/abstract/document/8594502 |
| 受限 FOV 探索框架 | Efficient UAV Exploration 2024 | https://ieeexplore.ieee.org/document/10693573 |
| 主动感知网络 | APN 2025 | https://doi.org/10.1177/02783649241264577 |
