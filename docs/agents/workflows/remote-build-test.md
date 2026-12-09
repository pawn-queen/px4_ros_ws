# 远端构建与测试（HP）

C++ 构建、gtest、ROS 测试与 SITL 在 HP 执行；本机 WSL 只做源码/文档修改、静态检查、不依赖 ROS 的纯计算测试，以及 git 提交推送。不要在本机运行 `colcon build`、`ctest`、launch 或 SITL。

## 主机与工作树

- 主机：`duoxuanyi@duoxuanyi-hp-proone-440-23-8-inch-g9-all-in-one-desktop-pc`（SSH 密钥，`BatchMode=yes`）。
- 主机名解析/连接超时时，可用同一台机器的 Tailscale 直连地址 `100.112.125.52`；首次连接加 `-o StrictHostKeyChecking=accept-new`。
- 工作树：HP 的 `~/px4_ros_ws`，直接用于构建与运行。HP 不作为提交源；源码以本机工作区和 GitHub 为准，主工作树里已有构建产物时不要 `git clean`。
- 本机仓库：`/home/pawn/px4_ros_ws`，分支 `issue46-*`，提交推送到 `pawn-queen/px4_ros_ws`。

## 同步

把本机**含未提交改动**的源码同步到 HP。按文件用 `scp`，或对一组文件用 `tar`：

```bash
cd /home/pawn/px4_ros_ws
scp -q src/px4_powerplant_mission_cpp/src/*.cpp \
  duoxuanyi@duoxuanyi-hp-proone-440-23-8-inch-g9-all-in-one-desktop-pc:px4_ros_ws/src/px4_powerplant_mission_cpp/src/

tar -C src -cf - px4_powerplant_mission_cpp \
| ssh duoxuanyi@duoxuanyi-hp-proone-440-23-8-inch-g9-all-in-one-desktop-pc \
    'tar -C ~/px4_ros_ws/src -xf -'
```

同步后按文件存在性/时间戳确认；不需要隔离 worktree、rsync manifest 或 SHA-256 全量比对。GitHub 负责提交可追踪性，HP 不提交。

## 构建

```bash
ssh duoxuanyi@duoxuanyi-hp-proone-440-23-8-inch-g9-all-in-one-desktop-pc '
  cd ~/px4_ros_ws
  source /opt/ros/jazzy/setup.bash
  source install/setup.bash
  cmake --build build/px4_powerplant_mission_cpp -j5
  cmake --install build/px4_powerplant_mission_cpp
'
```

构建超过约 2 分钟时放到 HP 后台，用日志轮询：

```bash
ssh ... 'cd ~/px4_ros_ws && source /opt/ros/jazzy/setup.bash && source install/setup.bash && \
  setsid nohup bash -c "cmake --build build/px4_powerplant_mission_cpp -j5 > /tmp/build-issue46.log 2>&1; echo DONE >> /tmp/build-issue46.log" < /dev/null > /dev/null 2>&1 & echo started'
ssh ... 'tail -5 /tmp/build-issue46.log'
```

并行度不超过 8；HP 只装 `rmw_fastrtps_cpp`，需要显式指定时用 `RMW_IMPLEMENTATION=rmw_fastrtps_cpp`。

## 测试

直接运行已构建的 gtest 二进制（与本机约定一致，不走 `colcon test`）：

```bash
ssh ... 'cd ~/px4_ros_ws && source /opt/ros/jazzy/setup.bash && source install/setup.bash && \
  ./build/px4_powerplant_mission_cpp/test_p1_mission && \
  ./build/px4_powerplant_mission_cpp/test_prediction_probe && \
  ./build/px4_powerplant_mission_cpp/test_p1_planner && \
  ./build/px4_powerplant_mission_cpp/test_p2_motion && \
  ./build/px4_powerplant_mission_cpp/test_p2_topology && \
  ./build/px4_powerplant_mission_cpp/test_p2_mission'
```

说明：六个 gtest 二进制在 HP 上全绿（14 / 33 / 27 / 102 / 13 / 25）。若改动源码后出现链接错误，先 `find src/px4_powerplant_mission_cpp -name "*.cpp" -o -name "*.hpp" | xargs touch` 再构建，避免 WSL/Windows 挂载的时间戳导致旧对象复用。

## SITL / 验收

在 HP 的 `~/px4_ros_ws` 里执行；一次只跑一个 SITL。默认完整参数固化在
`scripts/sitl/issue46_stage4.sh`（stage4-r83..r95 使用的同一套）：

```bash
ssh ... 'cd ~/px4_ros_ws && bash scripts/sitl/issue46_stage4.sh --run stage4-r96'
# 等价的显式命令（脚本内容）：
#   --scenario powerplant --detection-mode none --sensor-profile native
#   --native-expected-camera-hz 10 --native-expected-lidar-hz 15
#   --config-file src/px4_powerplant_mission/config/sitl_native_acceptance.yaml
#   --motion-profile src/px4_powerplant_mission/config/stage4_probe_loop.yaml
#   --px4-position-takeoff --takeoff-region-radius-m 3.0 --takeoff-region-height-m 6.2
#   --takeoff-hover-s 1.8 --reaction-budget-s 0.5
#   --stop-after mission --explore-duration 600 --timeout 1800 --startup-timeout 900
#   --px4-root $HOME/drone-simulation --output-dir log/issue46/<run>
#   --motion-envelope-admission --render-context egl
```

GUI 演示（Gazebo GUI + RViz；使用 `sitl_native_acceptance_gui.yaml`，仅
`max_vehicle_status_age_s: 5.0`，**不是验收配置**）：

```bash
ssh ... 'export DISPLAY=:0; export XAUTHORITY=$(ls /run/user/1000/.mutter-Xwaylandauth.* | head -1); \
  cd ~/px4_ros_ws && bash scripts/sitl/issue46_stage4.sh --gui --rviz --run stage4-r97-gui'
```

- 参数 profile 放 `src/px4_powerplant_mission/config/` 或 HP 的 `/tmp`；日志与验收产物写 `log/issue46/<run>/`；
- 运行前先确认没有残留节点；结束按 PID 停掉 `run_acceptance`、PX4、Gazebo、bridge、Agent 与任务节点；
- 本机不复制回构建产物和日志。

## powerplant 与 drone-simulation

带 `powerplant` world 与 `x500_depth`（含 360° `mapping_lidar`）的 PX4 checkout 在 `drone-simulation`：

- 本机：`/home/pawn/drone-simulation`；
- HP：`~/drone-simulation`（SITL 的 `--px4-root` 指向它）；
- world：`Tools/simulation/gz/worlds/powerplant.sdf`；模型：`Tools/simulation/gz/models/x500_depth/model.sdf`；
- 换机器时重设 `PX4_ROOT`/`--px4-root` 即可，不需要改仓库内路径。

## 清理与报告

- HP 上按 PID 停止进程（例如 `run_acceptance`、`px4_sitl`、`gz sim`、`MicroXRCEAgent`、mission/localization/mapper/bridge 节点），确认端口释放后再启动下一次；
- 本机如残留编译进程，用 `pkill -9 -x cc1plus`、`pkill -9 -x cmake`；
- 报告写明：HP 主机、实际使用的同步方式、构建命令、gtest 通过/失败数、SITL 运行目录与结论、未执行的场景；
- 源码改动由本机提交并推送到 GitHub，HP 不产生提交。
