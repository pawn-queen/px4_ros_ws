# 项目术语表

本文件只定义在代码、Issue、测试和文档中反复出现的项目词。新增或改变术语时，先改这里，再改实现和文档。

| 术语 | 定义 | 不应当作 |
|---|---|---|
| **runtime** | 飞行或仿真时真正执行任务行为的代码、配置和节点；当前由 `px4_powerplant_mission_cpp` 和 `px4_powerplant_mission` 承担。 | 验证脚本、历史分析、一次性 runbook |
| **validation** | 对 runtime 行为做检查、测量和证据收集的模块；入口在 `validation/`。 | runtime 节点、飞行控制实现 |
| **mission** | 一次从启动、解锁、起飞、探索/巡检到降落的任务周期。 | 单个 ROS 节点、单个算法函数 |
| **mission session** | 一次 mission 的完整运行会话；未来应成为 mission 生命周期的 deep module。当前仍由 `OffboardMissionNode` 承担。 | 规划线程、单个 state 字段 |
| **map snapshot** | mapper 发布的带 epoch/sequence 的四字段体素快照；控制器只接受完整、时间配对的新鲜快照。 | 任意点云、任意 OccupancyGrid |
| **起飞平面** | 在 ENU 地图坐标中标定的地面高度，用于限定体素地图的垂直覆盖下界。 | 飞行器当前高度、目标起飞高度 |
| **占据候选** | 已收到端点回波但跨帧占据证据尚未达到确认门限的体素，可继续积累证据或随时间失效。 | 已确认占据、已知空闲 |
| **frontier** | 已知空闲且相邻未知的体素；对应候选 viewpoint。 | 任意未知体素、任意航点 |
| **viewpoint** | 为观察 frontier 而选择的已知空闲位姿；需要可见性、净空和返航预算。 | 目标本身、拍照点 |
| **ROI_ACCESS / ROI_WORK** | EXPLORE 内“到达任务区域”和“在任务区域工作”的两个子模式。 | 独立任务阶段、PX4 飞行模式 |
| **takeoff domain** | 起飞点周围的竖直安全柱体；由确认区域、净空和地面支持共同约束。 | 普通起飞高度、任意圆柱 |
| **PX4 position takeoff** | 在事先确认的起飞域内，锁定水平位置和偏航，以固定高度目标交由 PX4 完成爬升的起飞方式。 | 巡航轨迹、地图避障或严格停止证书 |
| **宽松起飞检查** | 固定位置起飞期间，对水平漂移、倾角、定位与飞控状态、超高及固定期限的监督。 | 逐帧地图净空或空中严格证书 |
| **起飞到达判定** | 新鲜的离地证据、到高误差与停稳速度同时满足，并持续完成规定悬停时间。 | 发完起飞指令或仅收到离地标志 |
| **悬停交接** | 起飞到达后，以实测悬停状态建立第一个严格 HOLD，确认后才进入初扫。 | 地面证书升级或沿用爬升参考 |
| **mission contract** | Python 与 C++ 之间通过 JSON 字符串传递的字段、版本和必填规则；由 `mission_contract.json`、Python 常量、C++ 常量和契约测试共同维护。 | JSON 字符串本身、ROS 消息类型 |
| **runtime profile** | `config/runtime_profiles.json` 中的一个命名组合，决定本地化配置、运动配置和 use_* 默认值；`profile` 是新入口，`localization_profile` 是兼容入口。 | 单个 YAML 文件、单个 launch 参数 |
| **P0 / P1 / P2** | 2026-10 的历史工作阶段名；当前只用于历史文档和迁移记录，不再作为脚本或新模块名。 | 当前模块名、能力等级 |
| **ADR** | Architecture Decision Record，记录已做出的结构决策和后果。 | 设计草稿、会议记录 |
| **SLAM** | 同时估计机体轨迹与环境地图、并让两者互相约束的能力；本项目特指含关键帧、回环与位姿图优化的形态。 | 任何“有地图有定位”的建图系统 |
| **VIO / VO** | 视觉（可含惯性）自运动估计，输出相对轨迹；本项目用深度相机 + IMU。 | 带绝对定位修正的 SLAM 全称 |
| **关键帧地图** | 用关键帧及其原始观测按位姿图优化结果组成的几何地图，第一阶段以此检验历史表面的修正。 | 供任务规划使用的体素地图 |
| **关键帧** | 被选入后端优化的稀疏位姿节点，而不是每一帧观测。 | 任意一帧图像、任意地图快照 |
| **回环（loop closure）** | 识别重访地点并据此修正历史轨迹与地图的机制。 | 网络/UDP 回环 |
| **重定位** | 追踪丢失后，在当前或历史地图中重新确定位姿。 | 首次定位初始化 |
| **位姿图（PGO）** | 以位姿为节点、相对或绝对观测为边的图优化。 | 局部窗口 BA、占据栅格 |
| **位姿源（pose source）** | 导航位姿当前采用的单一来源：`px4`、`uwb`、`slam` 之一。 | 多源加权融合结果 |
| **位姿仲裁** | 按健康度在多个位姿源之间选择单一来源，并承担切换与 epoch 语义。 | 传感器融合 |
| **约束锚点 / 校验锚点** | UWB 锚点的两种用途：前者进入估计器因子图，后者只做残差监控；同一测量不得同时承担。 | 任意锚点、任意 UWB 输入 |
| **地图纪元（map_epoch）** | 标识当前地图所依据的位姿世代；位姿跳变或重建时递增，旧地图与旧计划随之作废。 | 地图版本号、消息序号 |

| **姿态扫描 / attitude scan** | 在严格 `HOLD` 上用有界 roll/pitch 扫动，补首段停机包络的水平/前下/边缘 free 证据。静态偏置实现保持位置不动；`motion_swing_scan_enabled` 开启时改用**前后摆动扫描**（见该条），位置参考按认证包络移动。不改变停机包络和证书定义。 | 纯姿态模式、无界姿态、放宽停机包络 |
| **姿态偏置 / attitude offset** | 叠加在位置环输出姿态上的有界 roll/pitch 偏置；偏置为零时行为与现有位置控制一致；失稳/超时回退零偏置。 | 独立姿态 setpoint、位置环断开 |
| **姿态扫描包络 / attitude scan envelope** | 由机体/旋翼/地面/估计器审计反推的最大 roll/pitch、角速率/角加速度和位置保持约束。 | 任意角度、仅由飞手判断的包络 |
| **前后摆动扫描 / fore-aft swing scan** | 在严格 `HOLD` 上用有界、光滑的水平位置摆动取倾角：`p(t) = anchor + A·sin²(πt/d)·sin(ωt)·axis`，两端位置/速度/加速度为零，中点加速度 `A(ω²+2π²/d²) = g·tanθ`。倾角是跟踪该参考的加速度副产品，不再是静态姿态偏置；执行器的 HOLD 参考在摆动期间跟随同一条解析参考（`MotionRuntimeInput::swing`），并使用摆动自己的跟踪界（`motion_swing_scan_position_tolerance_m` 默认 1.0 m、`motion_swing_scan_velocity_tolerance_mps` 默认 2.5 m/s）而不是严格悬停证书——PX4 位置控制器滞后约 0.24 s，速度误差 ≈ `g·tanθ·τ`（40° 时 ≈2.0 m/s / 0.7 m）。振幅上限 `motion_swing_scan_max_amplitude_m`（默认 0.75 m，覆盖 40°；周期 2 s、时长 3 s 时 A(40°)≈0.682 m）；请求超出上限或实际扫过体积不能认证的段直接跳过（`swing_scan_rejected`）。摆动期间 `update_motion_input` 以 `permit=false` 推送，扫描拥有运动、不派发腿。`motion_swing_scan_enabled` 默认关闭，`stage4_attitude_scan_check.yaml` 开启（`max_deg` 40）。导航健康倾角门 `initial_scan_max_tilt_rad` 默认提到 0.7（40°）——r16 的 30° 摆动在倾角刚过 20°（该门 0.35 rad）即触发 `MOTION_NAVIGATION_INVALID`，与 UWB 无关。依据：r4 静态 10° 偏置产生 1.73 m/s²，越过 0.1 m / 0.34 m/s 证书。 | 静态姿态偏置、无界摆动、执行器参考仍为静止悬停、摆动期间派发腿、把倾角健康门归因于 UWB |
| **摆动包络 / swing envelope** | 一段摆动只认证**实际扫过体积**（GLOSSARY 前后摆动扫描，r14 安全放宽）：参考区间 `anchor ± A` 加上摆动位置跟踪界（机体实际滞后），经 `motion_nominal_body_box` 膨胀机体半径、地图余量与机体 z 范围，启动前由 `motion_box_is_authorized` 认证；不加峰值速度、反应时间或制动距离，**不再要求从摆动最坏点能安全停住**。执行器每个控制周期对当前参考 vs 实测状态做同样的名义机体盒授权，跟踪误差由摆动专用界（1.0 m / 2.5 m/s）约束发散。非摆动运动的安全检查（含停机盒）不变。 | 逐段重建包络、跳过授权、把包络当运动授权本身、仍要求最坏点可停住、用悬停证书的余量认证摆动 |
| **摆动验收豁免 / swing acceptance exemption** | 仅验证层：`run_acceptance.py` 由 `swing_scan_started` 事件（含时长）构造摆动区间，区间内的跟踪与指令检查改用摆动专用界——跟踪位置/速度界取 `motion_swing_scan_*`，指令加速度上限按单边 45°（总幅度 90°）pitch/roll 扫描取 `g·tan45° ≈ 9.81 m/s²`，指令速度上限取同一 45° 参考的峰值加摆速度跟踪界；区间外仍按严格悬停 profile 判定。运行时不受影响，实际每段摆动仍按自己的扫过体积认证。 | 放宽运行时证书、全局放宽严格 profile、把未认证的运动当摆动 |
| **名义扫过包络 / nominal swept envelope** | EXPLORE 跟踪腿的专用证书（`MotionLimits::nominal_swept_envelope`，`motion_nominal_sweep_margin_m` 默认 0.05 m）：只认证机体实际扫过体积 + 实测跟踪偏差，不加跟踪/σ 准入余量、不加反应/制动停止余量。r26 的三次 `UNKNOWN_MOTION_ENVELOPE` 未知格 100% 在 admission 余量（0.1 m 跟踪 + 2σ），机体扫过与制动尾部都在已知 free 内，故缩小到名义体积即可授权。只对 `Phase::Explore` 的 `Tracking` 腿生效：HOLD 及所有其他阶段仍用完整停止证书（执行器按模式清除该标志）。stage4-r83 起，EXPLORE（初扫之后）的 **outbound 候选排序**也用同一名义包络（`explore_nominal_outbound_ranking_enabled`，默认 false），与 `evidence()` 和执行器口径一致；初扫排序、初扫 departure 的严格短段证书、`certified_time` 本身与返程证明仍保持严格（R84：名义初扫排序会选中水平进展不足、不可 departure 的 frontier）。 | 用于 HOLD/返程/后撤、去掉全部跟踪检查、把名义盒当停止证书、放宽初扫 departure 证书 |
| **证书专用跟踪余量 / certificate-only tracking margin** | `motion_tracking_certificate_margin_m`（默认 0）：只加在跟踪**拒绝门**（`motion_tracking_risk_ratio`、`position/velocity_within_axis_bounds`、逐周期 `MOTION_TRACKING_ERROR_EXCEEDS_CERTIFICATE` 标量检查）上，**不进** `reserve_box`/`add_tracking_bounds` 的包络准入余量。用于吸收 PX4 在短步/折返腿上的减速过冲（R77 pos_err≈0.16 m、R85≈0.174 m），不放大安全包络。 | 用它放宽停机盒/准入包络、把余量当实际跟踪误差允许值 |
| **准入导航年龄窗口 / admission navigation age window** | `motion_admission_navigation_age_s`（默认 0 = 沿用 `min(max_state_age_s, reaction_time_s)`）：只放宽 airborne admission 的导航样本年龄窗口（`airborne_admission_sample_age`），不放大反应/制动停止余量。用于任务线程同步阻塞造成的 receipt_age 短时超窗（R74 rolling 后立即 brake）。 | 放宽 `max_state_age_s` 硬新鲜度、放宽反应/制动包络 |
| **预测连通放宽 / relaxed prediction connectivity** | ADR-0005 §14/§16 的放宽（`prediction_allow_disconnected_free_evidence`，默认 true）：预测格只要有自身的 free 射线证据（`free_evidence > 0`）且障碍概率上界 ≤ 阈值，就不要求 BFS 连到实测 free 即可授权。SITL 失败格位于无自由走廊的未知口袋，严格连通门恒为 `connected=0`、授权数为 0；放宽后假 free 门槛仍按 SITL ≤1%（分母 ≥10⁴）审计。 | 无射线证据的纯预测、occupied 格、跳过上界检查 |
| **姿态扫描跟踪中止 / attitude scan tracking abort** | 姿态扫描期间，20 ms 控制线程按最新导航检查相对 HOLD 参考的位置/速度误差；超过 `motion_attitude_scan_abort_fraction` × 跟踪容差（默认 0.5），或导航过期/无效，即清零姿态偏置、回到位置 setpoint，并锁存到下一次 `start()`，本任务不再发起姿态扫描。依据：静态倾斜 θ 产生约 g·tanθ 的水平加速度。中止或完成后，初扫下一次转动要先等 `motion_stopped()`，悬停驻留从停稳时重新计时。 | 证书超限后的事后检查、可自动恢复的暂停 |
| **姿态扫描开始余量 / attitude scan start margin** | 姿态扫描的开始前置条件：严格 `HOLD` 已停稳（`motion_stopped()`、AirborneStrict），且实测位置/速度相对 HOLD 参考的误差小于中止阈值的 `kAttitudeScanStartMarginFraction`（0.5）倍，即默认 0.025 m 与 0.5 × 速度中止阈值。不满足时记 `attitude_scan_start_deferred`，每 tick 重试；`kAttitudeScanStartWaitS`（3 s）内仍不满足则记 `attitude_scan_start_skipped`，本任务不再发起。转动中到来的结果不进入等待。依据：r5 开始前误差 0.067–0.072 m 已超过 0.05 m 中止阈值，未倾斜就中止。 | 已在阈值上开始、无限等待、放宽中止阈值 |
| **分段证书 / segmented certificate** | 姿态扫描按停机盒变化切段，每段一个停机盒/返航证书，并集覆盖整个扫动；首段用并集，扫描动作逐段证明。 | 只证起终点、整段一个盒子 |
| **增益门槛 / gain gate** | 用射线模型对首段残余格做可见性，按 free_fraction 和包络体积减少量双指标设定的飞行前门槛。 | 预测视点数、看到就算 |
| **C 基线 / C baseline** | 4.5 m 起飞/到位并在该高度重建扫描覆盖、更新锚点、实测首段残余格的对照组；姿态扫描以它为对照。 | 5 m 初扫后仅降高、未重建覆盖 |
| **预测探步 / prediction probe** | 用已观测环境的几何外推给出未知格障碍概率上界，在阈值、连通性、最小观测邻域、限速和矛盾即停约束下，授权一段“探一步”的探索腿；默认关闭。 | 任意未知格可飞、用预测替代观测证据、把预测计入覆盖率 |
| **预测快照 / PredictionSnapshot** | 从已提交地图和同批实测射线构建的局部查询，记录分类版次和射线版次，供规划器估计扫掠体内的未知格。 | 完整地图副本、逐帧点云、新的真值来源 |
| **障碍概率上界 / obstacle probability upper bound** | 对未知格“存在障碍”的保守置信上界（含观测年龄衰减）；无观测证据时取 1。 | 点估计概率、平均置信度、由预测视点数量推断 |
| **预测授权 / prediction authorization** | 仅当上界低于阈值、与已观测 free 连通且满足运动约束时，允许探步包络使用该格。 | 观测 free、已确认柱体、永久放行 |
| **严格回退 / strict fallback** | 预测被实测矛盾或证据不足时退回既有 `build_motion_plan`/`authorize_box` 严格证书，不再使用预测。 | 降低机体/跟踪余量、跳过停止包络 |
| **预测矛盾 / prediction contradiction** | 预测授权格在后续建图中被任一传感器写成 occupied；触发刹车、标记、本站点严格与定向恢复观测。 | 传感器单帧噪声、未知格仍未知、覆盖率下降 |
| **几何外推 / geometric extrapolation** | 由最近已观测表面片按局部平面/切向延拓，结合自由射线与观测年龄给出障碍概率上界的确定性方法。 | 学习模型、体素膨胀、PCA 直接授权 |
| **观测年龄衰减 / evidence age decay** | 观测越旧，障碍概率上界按配置时间常数升高，直到需要重新观测。 | 永久有效的自由证据、固定不变的概率 |
| **首段快速通道 / first-leg fast path** | 去程包络、终点严格停止证书与撤回轨迹都在已确认起飞柱体∪实测空闲内时，直接交接首段；不依赖预测。 | 用预测越过未知空间、删除停止证书 |
| **并行首段准备 / parallel first-leg preparation** | HOVER_SCAN 期间（含转动/倾斜）按节流持续生成首段候选、可停位置与撤回轨迹，不等全量覆盖率与严格 HOLD。 | 停止扫描后再规划、必须停稳才能算 |
| **几何统一 / shared envelope geometry** | 严格与预测共用“体素是否与圆角包络相交、是否被柱体覆盖”的判定，并共用同一体素集合与四类证据。 | 外接盒近似、两套不相交的检查 |
| **已证起始范围 / proved start range** | 计划携带的、其起始状态被证明覆盖的范围；状态越出该范围才需要重算。 | 单个锚点、每次重新证明 |
| **只接管一次 / single takeover** | 同一次悬停参考的同一计划只允许运行时接管一次；重复接管需新的悬停参考编号或越出已证起始范围。 | 每拍重复采纳同一计划 |
| **续飞统一复核 / unified in-flight review** | 续飞与地图更新使用同一短段、同一组获准预测格和同一条撤回轨迹，到最晚切换点再决定延长或制动。 | 续飞重新跑严格检查全部格 |
| **滚动短段快照 / rolling segment snapshot** | 以候选短段扫掠体为中心的局部预测快照；窗口外只查全局地图格，按需补算。 | 站点居中立方体无限加大 |
| **贝叶斯核占用 / Bayesian kernel occupancy** | 由回波端点（占据）与端点前射线（空闲）累计证据量并给出保守上界的预测方法；同视角降权、深度断边截断。 | 单帧阈值、预测格互相背书 |
| **实测射线证据 / measured ray evidence** | 同批地图对应的深度或雷达回波，保留三维原点、端点、空闲段、采样时间和观测来源。 | 预测体素、超量程虚拟射线、二维投影空闲 |
| **失败格 / failed cell** | 导致某次拒绝的未知格及其分数、位置、遮挡方向与最近观察位姿，用于定向观测与换向决策。 | 任意未知格、整段拒绝原因 |
| **声明安全区 / declared safe region** | 操作员在起飞前声明的、已勘察净空的 AABB 区域（ENU 相对起飞锚点）；区域内体素初始为 free，只有被观测为 occupied 才反转；与已确认起飞柱体同属声明证据，可用于严格三证；不计入 ROI 覆盖率。 | 未勘察区域、无边界的外部空间 |
| **通道几何 / corridor geometry** | 当首段只能通过一段已确认的出口通道时，按通道实际宽度/高度建模的起飞区域扩展；默认不启用。 | 任意柱体外空间、无限走廊 |
| **运动中预测 / in-motion prediction** | 有效观测到来后，即使机体在 yaw/pitch/roll，也用新鲜位姿与地图更新失败格预测，仅用于选择下一个观察动作。 | 运动中授权飞行、必须停稳才能预测 |
| **未裁剪候选 / unclipped candidate** | 严格证据裁剪前保留的首段候选，供实验预测补位使用，避免严格裁剪把补位对象全部删掉。 | 严格候选本身、已获准航段 |
| **已证证据链 / proved evidence chain** | 已提交短前缀 → 从切换状态可执行的制动/撤回轨迹 → 从已证停点返航的路径；任务层与执行器共同检查。 | 仅检查去程、仅执行器检查 |
| **A/B/C 对照 / A-B-C comparison** | A 严格基线、B 严格快速通道+统一几何+定向扫描、C 在 B 上开启预测；阈值只在 C 内筛选。 | 只比较阈值、无基线对照 |
| **探步切换点 / probe switch point** | 预测探步中“仍可切换到已证制动或撤回分支”的最晚位置；切换点前未确认可通行就执行分支。 | 普通航点、重规划等待点 |
| **射线间隙 / ray gap** | 同一连续表面两条有效射线之间未被直接观测的角向空隙；按角间距、距离、深度差和视角数估计可通行性。 | 任意未知体、空洞即通道 |
| **遮挡边界 / occlusion boundary** | 由 PCA 法向或圆柱拟合估计的“正面可见、背面无证据”分界；背面不能由正面点云推断为 free。 | 深度图边缘、前景障碍 |
| **视角关键帧 / viewpoint keyframe** | mapper 射线历史中按传感器原点与朝向（深度按 yaw 分箱）保留的一帧实测射线；新视角追加、同视角刷新，使一次 360° 初扫的深度证据不被最近几帧挤掉。 | 最近 N 帧、任意下采样点云 |
| **跨模态独立视角 / cross-sensor independent view** | 同一原点处雷达与深度相机对同一格的证据按两个独立视角计数；依据是两者测量物理与噪声来源不同。 | 同一传感器的重复帧、预测格 |
| **同视角时间累计 / same-view time accumulation** | 同一视角内相隔不少于配置间隔的不同帧，按 `kernel_frame_weight` 追加有上限的伪计数；上限保证重复帧不能替代独立视角。 | 无上限计数、同一帧多条射线 |
| **雷达垂直外推 / lidar vertical extrapolation** | 单线雷达空闲证据按降权扩展到扫描平面上下各至多 `prediction_ray_lidar_vertical_voxels` 层；占据端点核带宽内截断，默认 0（不外推）。 | 把水平切面推到任意高度、替代相机或姿态扫描确认 |
| **安全区先验 / safe-region prior** | 声明安全区内未实测 occupied 的格在核模型中作为实测 free（连通种子与锚点）；实测 occupied 仍否决。使用前须用碰撞真值核验区域不含障碍。 | 区外推断、覆盖率计入 |
| **假 free 标定 / false-free calibration** | 把预测格（key、上界）与 Gazebo 碰撞真值及事后实测 occupied 比对，按阈值报告假 free 比例与 0/N 的离线评分。 | 在线授权条件、覆盖率指标 |
| **规划剖面 / plan profile** | 规划 worker 每个任务返回时附带的诊断：排队时间、总耗时、分阶段耗时（拓扑、前沿选点、Access 重选、选中视点的去返程证据、首段候选、定向观测），`certified_time` 调用次数、缓存命中次数与耗时、剪枝后重选次数，以及本任务内 `authorize_box` 的调用次数和按体素预算计入的体素数（盒体体素总数，提前退出时实际扫描更少）。写入计划事件的 `plan_profile` 字段，只用于定位耗时热点。 | 改变计划接受集合、作为安全证据、跨任务累计 |
| **候选剪枝 / candidate pruning** | 前沿选点在已有计划后跳过不可能胜出的候选，不改变选出的计划：区域排名低于当前计划的候选在算路径前跳过；同区域候选先用“去程只算驻留、返程为 0”的分数上界与当前分数比较（ROI Access 用去程代价下界），不可能胜出就不做时间证明。由 `ExplorationConfig::prune_candidates` 开启；初扫时关闭。非初扫时先剪枝选点，若选中视点的去返程证据复核失败，则恢复选点前的拒绝计数、首段候选与保留阻塞，关闭剪枝重选一次（规划剖面 `unpruned_reselections` 计数），因为那时被拒候选的副作用会被首段候选和定向观测使用。另外，去程证明失败时不再做该候选的返程证明（任何时候都生效，只改变诊断计数）。 | 启发式截断、改变接受集合或排序、跳过安全证明本身 |
| **证明复用 / certified-time memo** | 同一规划任务内，`certified_time` 按（路线点、起始 yaw、目标 yaw、是否朝向路径）精确相等复用 `airborne_route_time` 的结果；其余输入（地图域、悬停状态、限值、输入年龄）在任务内不变。不跨任务、不覆盖保留阻塞用的完整限值证明，取消时不写入。命中次数写入规划剖面的 `certified_time_cache_hits`。 | 跨任务缓存、近似匹配、执行器侧证明 |
| **首段反向备份 / first-leg reverse backup** | 首段起点与 home 都在已确认起飞柱体内时，首段候选的返程证据改为“去程原路反向回到起点，再在柱体内爬升到 home”，用同一严格证书（`certified_time`）证明。反向段重扫去程已认证的格；新增的只有起点之后的制动尾部（**端盖 / end cap**），它必须落在柱体、实测 free 或声明安全区内，occupied 一律否决。形状不适用或证明失败时回退原有 `plan_known_free_path` 返程。计数写入规划剖面的 `reverse_backup_adopted`/`reverse_backup_rejected`，失败原因记为准入拒绝键 `first-leg reverse backup <reason>`。 | 跳过返程证明、只证起终点、柱体外的反向路线 |
| **返航决策悬停 / return decision hold** | 非紧急返航触发后先 strict HOLD `return_decision_hold_s`（默认 3 s，0 关闭），用定位年龄/方差、`motion_health_reason()` 与 MotionTrackingRecovery 同款驻留时间和最少样本确认健康，再决定。问题类触发（准入窗口到期、`NO_LOCAL_CANDIDATE`、`ROI_NOT_REACHABLE`/`ROI_UNKNOWN_REMAINING`）在健康且地图观测版次更新时回 EXPLORE，同一触发每次任务至多恢复一次，否则返航；预算类触发（探索任务预算、ROI 接近预算）悬停后照常返航。低电、储备/飞行预算、PX4 failsafe/解锁/离开 Offboard、执行器 Fault、跟踪恢复失败、无证书返航不悬停；悬停放不进 `remaining_flight() - reserve` 时直接返航。 | 紧急返航延迟、无限等待、跳过储备检查 |
| **不停车接续 / rolling continuation** | 探索过渡段在执行中准备后继短段，以连续位置、速度、加速度和偏航参考接管。执行器使用最新严格证据确认后继段及停车余量。 | 到局部端点后再启动新计划 |
| **返航后撤 / return retreat** | RETURN 中没有已证返航路线时，撤到最近的已证停点（`proven_stops_`，从新到旧）。后撤段用执行器同款准入验证：开启包络准入时走 `prepare_airborne_leg`（robust 限值、**执行器同款规划预算 `planning_state`**、最短段），可缩短到实际证明的终点。候选停点或证明终点距当前位置不超过完成容差（`max(0.15, target_acceptance_m)`，默认 0.45 m）时跳过。被执行器拒绝过的停点记入 `return_retreat_rejected_stops_` 不再重试（r9 两次后撤都花在同一停点上）。每次任务至多 2 次（返航恢复预算），后撤消耗预算但不重置返航全局期限；后撤作为新腿，其准入窗口在停稳时打开。后撤段被执行器拒绝、或停稳后路线已空但不在目标处时释放（`return_retreat_abandoned`）。准入窗口到期时依次尝试：下一次后撤 → 机体完整位于已确认起飞柱体内时原地降落（`return_column_landing`）→ 认证一条进入起飞柱体的**兜底降落腿** → fault 交 PX4 接管；恢复预算耗尽、剩余全局期限不足或健康不恢复时跳过再次后撤，直接进入后两步。依据：r7 后撤段非 robust 验证通过、执行器拒绝，标志未清，悬停 772 s；r8 每走完一小段都重开准入窗口，兜底 441 s 后才接管；r9 裸协方差证明通过、执行器保守预算拒绝，两次都选中同一停点。 | 无界重试、跳过执行器准入、柱体外降落、重复尝试被拒停点 |
| **兜底降落腿 / fallback landing leg** | 返航兜底链在“不在起飞柱体内”时，先认证一条到**已确认起飞柱体内最近点**的腿（`try_column_landing_leg`，与后撤同款 `prepare_airborne_leg` + 执行器规划预算，半径扣机体与地图余量，高度夹在柱体 z 范围），到达后按柱体降落（`return_column_landing`）并 `enter_landing`。每次返航至多一次；腿不能认证才 fault。依据：起飞柱体是唯一连地面都勘测过的区域，柱体外原地降落会撞到地图 z 带以下的结构——r9/r12 在 z≈1.95 m 处撞上厂区结构（各约 1900 次接触），r8 只是落地位置恰好空旷。 | 柱体外直接原地降落、把未覆盖低空当作已认证、无界尝试 |
| **返航全局期限 / return global deadline** | `enter_return` 一次性设置 `return_deadline_ns_ = ns() + return_deadline_s`（默认 240 s，校验为有限且正）的单调期限，刹停、后撤、换腿、重新进入 RETURN 都不重置，只有 `start()` 开新任务时清零。RETURN 中到期且不在 home 时：运动中先停稳（不锁存），停稳后进入兜底——机体完整位于已确认起飞柱体内则原地降落，否则 fault。它给整段返航一个与局部准入窗口无关的总上限，防止多条短腿轮流重开窗口导致无限悬停。 | 被 retreat/刹停重置、站点级期限、被准入窗口替代 |
| **准入窗口 / admission window** | 站点级、以 `admission_stay_.started_ns` 起算的有界观测准入窗口：由 `note_airborne_blockage()` 打开，到期由 `update_admission_deadline()` 触发兜底。只在“新腿/新站”重开——moved leg 在 `finish_airborne_leg` 停稳到目标时关闭旧窗口，之后第一次阻塞打开新窗口；后撤作为新腿，其窗口在停稳时打开；同一条腿中途的刹停、地图失鲜、重规划不重开。兜底锁存只在真正执行兜底时置位：仍在飞行的腿、仅请求刹停的 tick 都不消耗窗口。EXPLORE 到期走 `request_return`，RETURN 到期走返航恢复预算的兜底链。 | 每次刹停/重规划就重开、无界覆盖整段返航、把刹停当新站、停稳请求消耗窗口 |
| **返航恢复预算 / return recovery budget** | RETURN 专用的有界恢复预算，即 `return_retreat_attempts_`（`kReturnRecoveryBudget` = 2，每次任务在 `start()` 清零），仅 `try_return_retreat()` 消耗。后撤消耗预算但不重置返航全局期限。预算耗尽、地图不新鲜（健康未恢复，后撤段只能在当前地图上认证）、或剩余全局期限不足以跑完该段后撤的证明时长加 2 s 余量（`return_retreat_fits_deadline`，改为尝试更近的已证停点）时，跳过再次后撤，进入兜底（柱体降落或 fault）。 | 重置全局期限的手段、EXPLORE 的目标级观测预算、无界重试、在过期地图上花掉最后一次预算 |
| **目标级观测预算 / target-level observation budget** | EXPLORE 把 unknown 定向观测的尝试计数（`admission_stay_.attempts`、`consecutive_without_progress`）绑定到当前目标 `explore_goal_`：换腿只重置窗口（`started_ns`），尝试计数只在目标变化超过分辨率容差时重置（预算目标存 `admission_budget_goal_`）。RETURN 目标恒为 home，保持整腿级重置。 | 换腿就清零的站级计数、与返航恢复预算混用、跨目标累计尝试 |

## 命名规则

- 新增脚本、目录、测试和文档时，优先使用职责名，例如 `run_acceptance.py`、`takeoff_audit.py`，不要新增 `p0_*`/`p2_*` 前缀。
- 历史阶段名可以出现在 `docs/history/` 和 `docs/validation/` 的标题/正文里，但不能出现在新路径中。
- 代码标识、命令、路径和 ROS/协议专有名词保留英文；说明性正文用中文。
