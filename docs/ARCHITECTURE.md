# NAV 架构索引

本文件记录当前源码事实；接口概览见 [interface.md](interface.md)，历史设计材料见 [report](report/)，测试与验证要求见 [rules/testing.md](rules/testing.md)，当前未验收项见 [STANDARD_GAPS.md](STANDARD_GAPS.md)。

## 当前启动与配置

`launch/run.launch.py` 启动 `ma_nav` 节点和 RViz（`rviz` 默认 `true`）。launch 的 `planner_params_path` 默认指向包 share 的 `config/planner_sim.yaml`，显式传参可覆盖；该路径经 [src/ma_nav.cpp](../src/ma_nav.cpp) 的必填 ROS 参数传入。入口先读取同一 YAML 的 `logger` 配置，再构造 `GlobalPlanner2d`；其 `planner::Config` 通过 yaml-cpp 读取配置，并构造地图、控制及重规划对象。

`use_sim_time` 是独立的 ROS 节点参数（默认 `false`），不从 planner YAML 读取，也不随 `planner_params_path` 或嵌套路径改变：`true` 时订阅 `/clock`（`rosgraph_msgs/Clock`）并让地图/重规划跟随该时钟，`false` 使用 `steady_clock`；launch 同时把该参数传给 `ma_nav` 与 RViz。YAML 中的嵌套路径（如 `ros2.map_params_path`、`ros2.global_map_path`、`ros2.save_global_map_path`、`ros2.tunnel_regions_path`、`logger.dir`）按进程工作目录解析，不相对 YAML 文件或包 share 目录。

`GlobalPlanner2d` 在 [src/ros2](../src/ros2/) 中承担地图更新、规划/控制回调、状态与通信编排；这不是已完成的薄壳隔离。

## 当前 CMake 结构与直接依赖

箭头为调用/链接方 → 依赖；这里只列一方 `target_link_libraries` 声明，不声称已验证完整传递依赖。各库还直接链接 spdlog、Eigen3、yaml-cpp、PCL、OSQP/OsqpEigen 或 qpOASES 等第三方库，完整声明见各 `CMakeLists.txt`。

```text
ma_nav → ros2 + replan + controller + traj_optimize + path_planning + 3d_occ_map + utils
ros2 → replan + controller + traj_optimize + path_planning + 3d_occ_map + utils
replan → controller + traj_optimize + path_planning + utils
controller → traj_optimize + path_planning + utils
traj_optimize → path_planning + utils
path_planning → 3d_occ_map + utils
3d_occ_map → utils
```

根 `CMakeLists.txt` 提供 `MA_NAV_WITH_ROS2`（默认 `ON`；`OFF` 时跳过 ROS 目标和包导出；只有同时关闭 `BUILD_TESTING` 才不构建离线程序）和 `MA_NAV_ENABLE_LTO`（默认 `ON`），`include(CTest)` 使 `BUILD_TESTING` 默认 `ON` 并加入 `src/test/`。`MA_NAV_WITH_ROS2=OFF` 且未关闭测试时仍会构建 `src/test/` 的离线程序（含 `bench_nav_pipeline`）；`-DBUILD_TESTING=OFF` 才不构建测试/离线工具。`src/test/` 构建离线比较、优化、地图转换、地形回放与核心管线基准程序；CTest 仅注册单项 `nav_pipeline_sanity`（运行 `bench_nav_pipeline --sanity-only`）。选项默认与构建命令见 [TOOLCHAIN.md](TOOLCHAIN.md)，验证状态见 [STANDARD_GAPS.md](STANDARD_GAPS.md)。

## 通信与执行边界

节点 main 创建 `MultiThreadedExecutor`（线程数来自 YAML `ros2.num_threads`，`0` 表示使用 CPU 核心数），并在 1000 Hz `WallRate` 循环中调用 `executor.spin_some()`，不使用 `executor.spin()`。

| 数据/任务 | 当前入口与归属 |
| :--- | :--- |
| 点云、里程计 | `map_callback` / `odom_callback`；可选建图专用位姿 `map_odom_topic_name` 也在地图回调组 |
| 目标 | `target_callback`（单点 `/goal_pose`，`PoseStamped`）与 `waypoints_callback`（多点 `/goal_poses`，`nav_msgs/Path`），control callback group |
| 规划 | planner callback group，33 ms timer |
| 控制 | control callback group，10 ms timer |
| 可视化与地图快照发布 | 100 ms timer，map callback group（与点云/里程计在该组内串行） |
| 隧道点选 | `/clicked_point` 订阅与保存/加载服务未显式绑定上述回调组，使用节点默认回调组 |
| 速度 | GlobalPlanner2d 发布到 YAML 的 `ros2.cmd_vel_name` |
| 折叠闭环与导航反馈 | GlobalPlanner2d 发布 `ros2.fold_cmd_topic_name`（默认 `/ma_nav/fold`）、`/ma_nav/nav_feedback`；在 control callback group 订阅 `ros2.fold_feedback_topic_name`（默认 `/ma_nav/fold_state`，`std_msgs/Bool`）驱动 `control::FoldGuard` 闭环门禁 |
| 地图/隧道保存 | 配置命名的 Trigger 服务，输出路径来自 YAML（相对进程工作目录） |

回调组划分只限制同一 MutuallyExclusive 组内并发，不证明跨组数据安全，也不能保证控制回调不受阻（受 `spin_some()` 轮询、线程调度及共享状态影响）；地图快照、目标/轨迹等共享状态的锁与生命周期按实际成员读写核查。现有 topic、frame、QoS、频率和比赛状态优先级变更均按根规范确认。

## 当前验证能力

静态工具面向本仓库；ROS 入口例外为 `src/ma_nav.cpp` 与 `src/ros2/`。离线核心由 `bench_nav_pipeline` 提供正确性自检、基准与只读对比。本机首次离线 Release 自检及未验收范围见 [STANDARD_GAPS.md](STANDARD_GAPS.md)。
