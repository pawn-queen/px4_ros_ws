# Agent 入口

## 先读

1. [项目文档索引](docs/README.md)
2. [术语表](GLOSSARY.md)
3. 与任务相关的 ADR：`docs/adr/`

## 项目地图

| 任务 | 入口 |
|---|---|
| 运行/构建 runtime | [C++ README](src/px4_powerplant_mission_cpp/README.md)、[Python README](src/px4_powerplant_mission/README.md)、[远端构建/测试](docs/agents/workflows/remote-build-test.md) |
| SITL / 验证 | [validation/README](validation/README.md) |
| PX4 / SITL 资产 | `drone-simulation`（本机 `/home/pawn/drone-simulation`，HP `~/drone-simulation`）：`powerplant` world 与 `x500_depth`/`mapping_lidar` |
| 架构与依赖 | [docs/architecture](docs/architecture/README.md) |
| 设计/验证/历史 | `docs/design/`、`docs/validation/`、`docs/history/` |
| 研究 | `docs/research/` |
| CI/分支/发布 | `docs/CONTRIBUTING.md`、`docs/CI_ARCHITECTURE.md`、`docs/BRANCHING.md`、`docs/RELEASE_PROCESS.md` |

## 构建与测试（HP 远端）

本机 WSL 只做源码/文档修改、静态检查、不依赖 ROS 的纯计算测试，以及 git 提交推送；不要在本机运行 `colcon build`、`ctest`、ROS launch、SITL 或 A/B/C 对照。构建、gtest 与 SITL 在 HP 主工作树执行：

- 主机：`duoxuanyi@duoxuanyi-hp-proone-440-23-8-inch-g9-all-in-one-desktop-pc`（SSH 密钥，`BatchMode=yes`；主机名超时可用直连 `100.112.125.52`）。
- 工作树：HP 的 `~/px4_ros_ws`，直接用于构建与运行；HP 不作为提交源，源码以本机工作区和 GitHub 为准。
- 同步：`scp`/`tar` 按文件同步（含未提交改动）；不使用隔离 worktree、rsync manifest 或 SHA-256 全量比对。
- 构建：`cmake --build build/px4_powerplant_mission_cpp -j5` + `cmake --install`，直接运行 gtest 二进制；并行度不超过 8，需要时设置 `RMW_IMPLEMENTATION=rmw_fastrtps_cpp`。
- SITL：`validation/sitl/run_acceptance.py`，一次只跑一个；日志与产物写 `log/issue46/<run>`；结束按 PID 清理。
- 带 `powerplant` 的 PX4 checkout 在 `drone-simulation`：本机 `/home/pawn/drone-simulation`、HP `~/drone-simulation`；`powerplant.sdf` 与 `x500_depth`（含 `mapping_lidar`）在其中，SITL 用 `--px4-root`/`PX4_ROOT` 指向它。
- 具体命令、清理和报告格式见 [远端构建与测试](docs/agents/workflows/remote-build-test.md)。

## 工作规则

- 任务与规格使用 GitHub Issues；操作前读取 [docs/agents/issue-tracker.md](docs/agents/issue-tracker.md)。
- 使用五个默认 triage 标签；分类前读取 [docs/agents/triage-labels.md](docs/agents/triage-labels.md)。
- 采用 single-context 领域布局：根目录 `GLOSSARY.md` 与 `docs/adr/`。
- 新概念先写术语表，再改代码/测试/文档；不要新增 `p0_*`/`p2_*` 路径。
- 修改 runtime/validation 边界时，先读 [ADR-0001](docs/adr/0001-runtime-validation-seam.md)。
